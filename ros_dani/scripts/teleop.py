#!/usr/bin/env python
# license removed for brevity
"""Serial bridge to the DaNI STM32 driver (node "serial" in launch_dani.launch).

/cmd_vel -> "RM/<w_R>/<w_L>/" and wheel velocities -> /wheel_velocities, as before.

With firmware a828157 or later the node also turns on the 50 Hz encoder telemetry
("STREAM/1/") and publishes every ENC line:
  /dani/enc            std_msgs/Float64MultiArray  [t_ms, counts_R, counts_L, pwm_R, pwm_L] as sent
                       by the MCU (MCU time, accumulated counts, PWM duty in [-1, 1])
  /dani/joint_states   sensor_msgs/JointState      names [left, right]; position = wheel angle [rad];
                       velocity = count difference / MCU dt [rad/s]; effort = PWM duty (NOT a
                       torque: there is no current sensor)
  /dani/cmd_wheels     std_msgs/Float64MultiArray  [w_R, w_L] setpoints sent [rad/s], clamped
/wheel_velocities then comes from the encoder counts. With the old firmware no ENC
line arrives and the node falls back to polling "VEL/" at 10 Hz.
Written for Python 2 and 3 (ROS Melodic or Noetic).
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


class WheelVelocityNode(object):
    def __init__(self):
        # Inicializar nodo ROS
        rospy.init_node('wheel_velocity_node', anonymous=True)

        # Constantes del robot. Defaults keep the previous behaviour (r = 0.5, b = 1.0);
        # DaNI_odom.cpp uses r = 0.05 and half track b = 0.19 (to be measured).
        self.r = rospy.get_param("~wheel_radius", 0.5)
        self.b = rospy.get_param("~half_track", 1.0)
        self.stream = rospy.get_param("~stream", True)

        # Configuración del puerto serial
        self.serial_port = serial.Serial()
        self.serial_port.baudrate = rospy.get_param("~baud", 115200)
        self.serial_port.port = rospy.get_param("~port", "/dev/ttyUSB0")
        self.serial_port.timeout = 0.05
        self.lock = threading.Lock()
        self.open_serial_port()

        # Publicadores y suscriptor
        self.pub_real_vel = rospy.Publisher('/wheel_velocities', Twist, queue_size=10)
        self.pub_enc = rospy.Publisher('/dani/enc', Float64MultiArray, queue_size=100)
        self.pub_js = rospy.Publisher('/dani/joint_states', JointState, queue_size=100)
        self.pub_cmd = rospy.Publisher('/dani/cmd_wheels', Float64MultiArray, queue_size=20)
        rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback)

        self.prev = None                    # last ENC sample (t_ms, counts_R, counts_L)
        self.last_enc = 0.0                 # wall time of the last ENC line
        self.n_bad = 0

        if self.stream:
            self.write("STREAM/1/")
        rospy.on_shutdown(self.shutdown)
        reader = threading.Thread(target=self.reader)
        reader.daemon = True
        reader.start()

    def open_serial_port(self):
        # Abre el puerto serial con reintentos.
        while not self.serial_port.is_open and not rospy.is_shutdown():
            try:
                self.serial_port.open()
                rospy.loginfo("Serial port open")
            except Exception as e:
                rospy.logwarn("Error opening serial port: %s", e)
                time.sleep(0.5)

    def write(self, text):
        with self.lock:
            self.serial_port.write((text + "\r").encode("ASCII"))

    def cmd_vel_callback(self, message):
        # Callback para procesar el mensaje de /cmd_vel.
        vel_x = message.linear.x
        ang_z = message.angular.z

        vel_r = vel_x / self.r + ang_z * self.b / self.r
        vel_l = vel_x / self.r - ang_z * self.b / self.r
        vel_r = max(-VEL_LIMIT, min(VEL_LIMIT, vel_r))
        vel_l = max(-VEL_LIMIT, min(VEL_LIMIT, vel_l))

        # Enviar velocidades al puerto serial
        self.write("RM/{:.4f}/{:.4f}/".format(vel_r, vel_l))
        self.pub_cmd.publish(Float64MultiArray(data=[vel_r, vel_l]))

    def poll_velocities(self, event=None):
        # Old firmware fallback: ask for the velocities only while no ENC telemetry arrives.
        if time.time() - self.last_enc > 0.5:
            try:
                self.write("VEL/")
            except Exception as e:
                rospy.logwarn("Error writing to serial: %s", e)

    def publish_twist(self, vel_r, vel_l):
        msg = Twist()
        msg.linear.x = (vel_r + vel_l) * self.r / 2
        msg.angular.z = (vel_r - vel_l) * self.r / (2 * self.b)
        self.pub_real_vel.publish(msg)

    def reader(self):
        buf = b""
        while not rospy.is_shutdown():
            try:
                chunk = self.serial_port.read(256)
            except Exception as e:
                rospy.logwarn("Error reading from serial: %s", e)
                time.sleep(0.5)  # Evitar sobrecarga en caso de error
                continue
            if not chunk:
                continue
            buf += chunk.replace(b"\n", b"\r")
            while b"\r" in buf:
                line, buf = buf.split(b"\r", 1)
                if line:
                    self.handle(line.decode("ASCII", "replace").strip(), rospy.Time.now())

    def handle(self, line, stamp):
        parts = line.split(',')
        try:
            if parts[0] == "VEL" and len(parts) == 3:
                self.publish_twist(float(parts[1]), float(parts[2]))
            elif parts[0] == "ENC" and len(parts) == 6:
                self.handle_enc(int(parts[1]), int(parts[2]), int(parts[3]),
                                float(parts[4]), float(parts[5]), stamp)
            elif parts[0] in ("VEL", "ENC"):
                raise ValueError("wrong field count")
        except ValueError:
            self.n_bad += 1
            if self.n_bad % 50 == 1:
                rospy.logwarn("Malformed line from driver (%d so far): %r", self.n_bad, line)

    def handle_enc(self, t_ms, c_r, c_l, pwm_r, pwm_l, stamp):
        self.last_enc = time.time()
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
            self.publish_twist(w_r, w_l)

    def shutdown(self):
        try:
            self.write("RM/0/0/")
            if self.stream:
                self.write("STREAM/0/")
            self.serial_port.close()
        except Exception:
            pass


if __name__ == '__main__':
    try:
        node = WheelVelocityNode()
        rospy.Timer(rospy.Duration(1.0/10.0), node.poll_velocities)

        rospy.spin()
    except rospy.ROSInterruptException:
        pass
