#!/usr/bin/env python
"""Single owner of the DaNI driver serial port (firmware a828157 or later).

Sends wheel speed setpoints from /cmd_vel ("RM/<w_R>/<w_L>/"), turns on the
50 Hz encoder telemetry ("STREAM/1/") and publishes every ENC line:

  /dani/enc            std_msgs/Float64MultiArray  [t_ms, counts_R, counts_L, pwm_R, pwm_L],
                       exactly as the firmware sends them (MCU time, accumulated counts,
                       PWM duty in [-1, 1])
  /dani/joint_states   sensor_msgs/JointState      names [left, right]; position = wheel angle
                       [rad]; velocity = count difference / MCU dt [rad/s]; effort = PWM duty
                       (NOT a torque: there is no current sensor)
  /dani/cmd_wheels     std_msgs/Float64MultiArray  [w_R, w_L] setpoints sent [rad/s], clamped
  /wheel_velocities    geometry_msgs/Twist         v and w from the encoders, for odometry_publisher

Replaces teleop.py: only one node may open the port. Written for Python 2 and 3
(ROS Melodic or Noetic).
"""
import math
import threading
import time

import rospy
import serial
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

CPR = 400                                   # quadrature counts per motor shaft turn
GEAR = 2                                    # motor shaft -> wheel
RAD_PER_COUNT = 2.0 * math.pi / (CPR * GEAR)
VEL_LIMIT = 6.0                             # firmware clamp [rad/s]


class DaniSerial(object):
    def __init__(self):
        rospy.init_node("dani_serial")
        self.port = rospy.get_param("~port", "/dev/ttyUSB0")
        self.baud = rospy.get_param("~baud", 115200)
        # Same values and meaning as DaNI_odom.cpp: b is the HALF track (to be measured).
        self.r = rospy.get_param("~wheel_radius", 0.05)
        self.b = rospy.get_param("~half_track", 0.19)
        # Seconds without /cmd_vel before sending a stop; 0 disables it (teleop_twist_keyboard
        # publishes only on key presses).
        self.timeout = rospy.get_param("~cmd_timeout", 0.0)

        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = self.port, self.baud, 0.05
        self.lock = threading.Lock()
        self.open_port()

        self.pub_enc = rospy.Publisher("/dani/enc", Float64MultiArray, queue_size=100)
        self.pub_js = rospy.Publisher("/dani/joint_states", JointState, queue_size=100)
        self.pub_cmd = rospy.Publisher("/dani/cmd_wheels", Float64MultiArray, queue_size=20)
        self.pub_vel = rospy.Publisher("/wheel_velocities", Twist, queue_size=20)
        rospy.Subscriber("/cmd_vel", Twist, self.on_cmd)

        self.prev = None                    # (t_ms, counts_R, counts_L)
        self.last_cmd = rospy.get_time()
        self.moving = False
        self.n_bad = 0

        self.write("STREAM/1/")
        rospy.on_shutdown(self.shutdown)
        t = threading.Thread(target=self.reader)
        t.daemon = True
        t.start()
        if self.timeout > 0:
            rospy.Timer(rospy.Duration(0.1), self.watchdog)

    def open_port(self):
        while not self.ser.is_open and not rospy.is_shutdown():
            try:
                self.ser.open()
                rospy.loginfo("Serial port %s open", self.port)
            except Exception as e:
                rospy.logwarn("Error opening %s: %s", self.port, e)
                time.sleep(0.5)

    def write(self, text):
        with self.lock:
            self.ser.write((text + "\r").encode("ascii"))

    def send_wheels(self, w_r, w_l):
        w_r = max(-VEL_LIMIT, min(VEL_LIMIT, w_r))
        w_l = max(-VEL_LIMIT, min(VEL_LIMIT, w_l))
        self.write("RM/{:.4f}/{:.4f}/".format(w_r, w_l))
        self.pub_cmd.publish(Float64MultiArray(data=[w_r, w_l]))
        self.moving = w_r != 0.0 or w_l != 0.0

    def on_cmd(self, msg):
        v, w = msg.linear.x, msg.angular.z
        self.last_cmd = rospy.get_time()
        self.send_wheels((v + w * self.b) / self.r, (v - w * self.b) / self.r)

    def watchdog(self, _event):
        if self.moving and rospy.get_time() - self.last_cmd > self.timeout:
            rospy.logwarn("No /cmd_vel for %.1f s, stopping", self.timeout)
            self.send_wheels(0.0, 0.0)

    def reader(self):
        buf = b""
        while not rospy.is_shutdown():
            try:
                chunk = self.ser.read(256)
            except Exception as e:
                rospy.logwarn("Serial read error: %s", e)
                time.sleep(0.5)
                continue
            if not chunk:
                continue
            buf += chunk.replace(b"\n", b"\r")
            while b"\r" in buf:
                line, buf = buf.split(b"\r", 1)
                if line:
                    self.handle(line.decode("ascii", "replace").strip(), rospy.Time.now())

    def handle(self, line, stamp):
        if not line.startswith("ENC,"):
            return                          # VEL replies and anything else
        parts = line.split(",")
        try:
            t_ms, c_r, c_l = int(parts[1]), int(parts[2]), int(parts[3])
            pwm_r, pwm_l = float(parts[4]), float(parts[5])
        except (IndexError, ValueError):
            self.n_bad += 1
            if self.n_bad % 50 == 1:
                rospy.logwarn("Malformed ENC line (%d so far): %r", self.n_bad, line)
            return
        self.pub_enc.publish(Float64MultiArray(data=[t_ms, c_r, c_l, pwm_r, pwm_l]))

        w_l = w_r = float("nan")
        if self.prev is not None:
            dt = (t_ms - self.prev[0]) / 1000.0
            if dt > 0:
                w_r = (c_r - self.prev[1]) * RAD_PER_COUNT / dt
                w_l = (c_l - self.prev[2]) * RAD_PER_COUNT / dt
        self.prev = (t_ms, c_r, c_l)

        js = JointState()
        js.header.stamp = stamp
        js.name = ["left", "right"]
        js.position = [c_l * RAD_PER_COUNT, c_r * RAD_PER_COUNT]
        js.velocity = [w_l, w_r]
        js.effort = [pwm_l, pwm_r]
        self.pub_js.publish(js)

        if not math.isnan(w_r):
            tw = Twist()
            tw.linear.x = (w_r + w_l) * self.r / 2.0
            tw.angular.z = (w_r - w_l) * self.r / (2.0 * self.b)
            self.pub_vel.publish(tw)

    def shutdown(self):
        try:
            self.write("RM/0/0/")
            self.write("STREAM/0/")
            self.ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    DaniSerial()
    rospy.spin()
