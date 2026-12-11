#!/usr/bin/env python3
"""Serial bridge to the DaNI STM32F4 Discovery driver (node "serial"), ROS 2 Foxy.
Was scripts/teleop.py in ROS 1; it is not a teleop: keyboard driving is teleop_twist_keyboard (/cmd_vel).

This node is the only owner of the serial port. It does not poll the board: on start it sends
"STREAM/1/" and the firmware (a828157 or later) pushes one ENC line every 10 ticks of its 500 Hz
loop (50 Hz). A reader thread splits the lines and publishes them:

  /dani/enc            std_msgs/Float64MultiArray  [t_ms, counts_R, counts_L, pwm_R, pwm_L] exactly as
                       sent by the MCU (MCU time, accumulated counts, PWM duty in [-1, 1])
  /dani/joint_states   sensor_msgs/JointState      names [left, right]; position = wheel angle [rad];
                       velocity = count difference / MCU dt [rad/s]; effort = PWM duty (NOT a torque)
  /dani/pwm            std_msgs/Float64MultiArray  [pwm_left, pwm_right] duty in [-1, 1]. The driver
                       (Cytron H-bridge) has no current sensor, so this stands in for /motor_amps of
                       the mini rover (channel 1 = left, as there). The current is estimated offline:
                       i ~ (d * V_bat - k_e * w_motor) / R, with V_bat measured by hand and k_e, R
                       from the bench test (ENEL-SINDy docs/PROTOCOLO_DANI.md).
  /wheel_velocities    geometry_msgs/Twist         body velocity from the encoder counts (-> odometry)

and every /cmd_vel is turned into "RM/<w_R>/<w_L>/" (rad/s per wheel, clamped to +-6):

  /dani/cmd_wheels     std_msgs/Float64MultiArray  [w_R, w_L] setpoints actually sent [rad/s]

Each message is stamped with the ROS time of arrival; wheel speeds use the MCU t_ms, so they do
not carry the USB jitter. With the old firmware no ENC line arrives and the node falls back to
polling "VEL/" at 10 Hz. If the port is lost (USB unplugged), it is reopened every second and
STREAM/1/ sent again. While no ENC arrives, STREAM/1/ is sent again every 2 s, and after 5 s
the log says whether the board answers VEL (old firmware) or nothing at all (port, baud, cable).
On exit it sends "RM/0/0/" and "STREAM/0/".

Parameters: port (/dev/ttyUSB0), baud (115200), wheel_radius (0.05 m), half_track (0.19 m),
stream (true), cmd_timeout (0 = off; > 0 sends RM/0/0/ when /cmd_vel stops for that many seconds:
leave it at 0 with teleop_twist_keyboard, which publishes only when a key is pressed).
"""
import math
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, MultiArrayDimension

CPR = 400                                   # quadrature counts per motor shaft turn
GEAR = 2                                    # motor shaft -> wheel
RAD_PER_COUNT = 2.0 * math.pi / (CPR * GEAR)
VEL_LIMIT = 6.0                             # firmware clamp [rad/s]


def labelled(data, label):
    msg = Float64MultiArray(data=[float(v) for v in data])
    msg.layout.dim = [MultiArrayDimension(label=label, size=len(data), stride=len(data))]
    return msg


class DaniSerial(Node):
    def __init__(self):
        super().__init__('serial')
        self.r = self.declare_parameter('wheel_radius', 0.05).value
        self.b = self.declare_parameter('half_track', 0.19).value
        self.stream = self.declare_parameter('stream', True).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.0).value

        # Configuración del puerto serial
        self.serial_port = serial.Serial()
        self.serial_port.baudrate = self.declare_parameter('baud', 115200).value
        self.serial_port.port = self.declare_parameter('port', '/dev/ttyUSB0').value
        self.serial_port.timeout = 0.05
        self.lock = threading.Lock()
        self.running = True
        self.open_serial_port()

        # Publicadores y suscriptor
        self.pub_real_vel = self.create_publisher(Twist, '/wheel_velocities', 10)
        self.pub_enc = self.create_publisher(Float64MultiArray, '/dani/enc', 100)
        self.pub_js = self.create_publisher(JointState, '/dani/joint_states', 100)
        self.pub_pwm = self.create_publisher(Float64MultiArray, '/dani/pwm', 100)
        self.pub_cmd = self.create_publisher(Float64MultiArray, '/dani/cmd_wheels', 20)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        self.prev = None                    # last ENC sample (t_ms, counts_R, counts_L)
        self.last_enc = 0.0                 # wall time of the last ENC line
        self.last_cmd = None                # wall time of the last non-zero /cmd_vel
        self.n_bad = 0
        self.t_start = time.time()
        self.last_stream_req = 0.0          # wall time of the last STREAM/1/ sent
        self.n_vel = 0                      # VEL replies received (old-firmware fallback)
        self.n_enc = 0
        self.warned_no_enc = False

        if self.stream:
            self.request_stream()
        self.create_timer(0.1, self.timer_callback)
        self.reader_thread = threading.Thread(target=self.reader, daemon=True)
        self.reader_thread.start()
        self.get_logger().info('DaNI serial bridge on %s (r = %.3f m, b = %.3f m, stream %s)'
                               % (self.serial_port.port, self.r, self.b, self.stream))

    def open_serial_port(self):
        # Abre el puerto serial con reintentos.
        while not self.serial_port.is_open and rclpy.ok():
            try:
                self.serial_port.open()
                self.get_logger().info('Serial port open')
            except Exception as e:
                self.get_logger().warn('Error opening serial port: %s' % e)
                time.sleep(0.5)

    def reconnect(self):
        # Puerto perdido (cable USB desconectado, placa reiniciada): cerrar y reabrir cada segundo.
        with self.lock:
            try:
                self.serial_port.close()
            except Exception:
                pass
        self.prev = None
        while self.running and rclpy.ok():
            time.sleep(1.0)
            try:
                with self.lock:
                    self.serial_port.open()
            except Exception as e:
                self.get_logger().warn('Waiting for %s: %s' % (self.serial_port.port, e),
                                       throttle_duration_sec=10.0)
                continue
            self.get_logger().info('Serial port %s reopened' % self.serial_port.port)
            if self.stream:
                self.request_stream()
            return

    def request_stream(self):
        self.last_stream_req = time.time()
        self.write('STREAM/1/')

    def write(self, text):
        # Returns False (and logs at most every 5 s) when the port is closed or the write fails.
        with self.lock:
            if not self.serial_port.is_open:
                return False
            try:
                self.serial_port.write((text + '\r').encode('ASCII'))
                return True
            except Exception as e:
                self.get_logger().warn('Error writing to serial: %s' % e, throttle_duration_sec=5.0)
                return False

    def send_wheels(self, vel_r, vel_l):
        vel_r = max(-VEL_LIMIT, min(VEL_LIMIT, vel_r))
        vel_l = max(-VEL_LIMIT, min(VEL_LIMIT, vel_l))
        self.write('RM/{:.4f}/{:.4f}/'.format(vel_r, vel_l))
        self.pub_cmd.publish(labelled([vel_r, vel_l], 'w_right,w_left'))

    def cmd_vel_callback(self, message):
        # Cinemática diferencial: (v, w) -> velocidad angular de cada rueda
        vel_x = message.linear.x
        ang_z = message.angular.z
        vel_r = vel_x / self.r + ang_z * self.b / self.r
        vel_l = vel_x / self.r - ang_z * self.b / self.r
        self.last_cmd = time.time() if (vel_r or vel_l) else None
        self.send_wheels(vel_r, vel_l)

    def timer_callback(self):
        now = time.time()
        # No ENC yet: send STREAM/1/ again every 2 s (the first one can be lost when the port opens;
        # the firmware ignores repeats) and say why /dani/enc, /dani/joint_states and /dani/pwm are
        # silent.
        if self.stream and now - self.last_enc > 2.0 and now - self.last_stream_req > 2.0:
            self.request_stream()
        if self.stream and not self.warned_no_enc and self.n_enc == 0 and now - self.t_start > 5.0:
            self.warned_no_enc = True
            if self.n_vel:
                self.get_logger().warn(
                    'No ENC telemetry after 5 s, but VEL replies arrive: the STM32 runs firmware older than '
                    'a828157 (no STREAM/ENC). /dani/enc, /dani/joint_states and /dani/pwm stay silent; '
                    '/wheel_velocities comes from VEL polling. Flash DaNI-ST-Drivers to get them.')
            else:
                self.get_logger().warn(
                    'Nothing received from the STM32 after 5 s (no ENC, no VEL reply) on %s at %d baud: '
                    'check the port, the baud rate, the cable and that the board is powered.'
                    % (self.serial_port.port, self.serial_port.baudrate))
        # Old firmware fallback: ask for the velocities only while no ENC telemetry arrives.
        if now - self.last_enc > 0.5:
            self.write('VEL/')
        # Optional watchdog
        if self.cmd_timeout > 0 and self.last_cmd is not None and now - self.last_cmd > self.cmd_timeout:
            self.get_logger().warn('No /cmd_vel for %.1f s, stopping the wheels' % self.cmd_timeout)
            self.last_cmd = None
            self.send_wheels(0.0, 0.0)

    def publish_twist(self, vel_r, vel_l):
        msg = Twist()
        msg.linear.x = (vel_r + vel_l) * self.r / 2
        msg.angular.z = (vel_r - vel_l) * self.r / (2 * self.b)
        self.pub_real_vel.publish(msg)

    def reader(self):
        buf = b''
        while self.running and rclpy.ok():
            try:
                chunk = self.serial_port.read(256)
            except Exception as e:
                if not self.running:
                    break  # port closed on shutdown
                self.get_logger().error('Serial port lost (%s), reconnecting' % e)
                self.reconnect()
                buf = b''
                continue
            if not chunk:
                continue
            buf += chunk.replace(b'\n', b'\r')
            while b'\r' in buf:
                line, buf = buf.split(b'\r', 1)
                if line:
                    self.handle_line(line.decode('ASCII', 'replace').strip(), self.get_clock().now().to_msg())

    def handle_line(self, line, stamp):
        parts = line.split(',')
        try:
            if parts[0] == 'VEL' and len(parts) == 3:
                self.n_vel += 1
                self.publish_twist(float(parts[1]), float(parts[2]))
            elif parts[0] == 'ENC' and len(parts) == 6:
                self.handle_enc(int(parts[1]), int(parts[2]), int(parts[3]),
                                float(parts[4]), float(parts[5]), stamp)
            elif parts[0] in ('VEL', 'ENC'):
                raise ValueError('wrong field count')
        except ValueError:
            self.n_bad += 1
            if self.n_bad % 50 == 1:
                self.get_logger().warn('Malformed line from driver (%d so far): %r' % (self.n_bad, line))

    def handle_enc(self, t_ms, c_r, c_l, pwm_r, pwm_l, stamp):
        self.last_enc = time.time()
        self.n_enc += 1
        if self.n_enc == 1:
            self.get_logger().info('ENC telemetry received: publishing /dani/enc, /dani/joint_states, /dani/pwm')
        self.pub_enc.publish(labelled([t_ms, c_r, c_l, pwm_r, pwm_l], 't_ms,counts_R,counts_L,pwm_R,pwm_L'))
        self.pub_pwm.publish(labelled([pwm_l, pwm_r], 'pwm_left,pwm_right'))

        w_l = w_r = float('nan')
        if self.prev is not None:
            dt = (t_ms - self.prev[0]) / 1000.0
            if dt > 0:
                w_r = (c_r - self.prev[1]) * RAD_PER_COUNT / dt
                w_l = (c_l - self.prev[2]) * RAD_PER_COUNT / dt
        self.prev = (t_ms, c_r, c_l)

        js = JointState()
        js.header.stamp = stamp
        js.name = ['left', 'right']
        js.position = [c_l * RAD_PER_COUNT, c_r * RAD_PER_COUNT]
        js.velocity = [w_l, w_r]
        js.effort = [pwm_l, pwm_r]
        self.pub_js.publish(js)
        if not math.isnan(w_r):
            self.publish_twist(w_r, w_l)

    def shutdown(self):
        self.running = False
        try:
            self.write('RM/0/0/')
            if self.stream:
                self.write('STREAM/0/')
            self.serial_port.close()
        except Exception:
            pass


def main():
    rclpy.init()
    node = DaniSerial()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
