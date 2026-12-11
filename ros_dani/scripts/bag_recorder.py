#!/usr/bin/env python3
"""Rosbag recorder for DaNILo with the ENEL-SINDy bag layout (ROS 2 Foxy).

Each run is one rosbag2 folder in MCAP storage, as the mini-rover bags of ENEL-SINDy:

    <bag_dir>/<name>/<name>_0.mcap
    <bag_dir>/<name>/metadata.yaml

named <day><month>_<place>_<manoeuvre>_<parameter>_<side>_<repetition>, e.g.
11dic_lab_recto_15cms_1 or 11dic_lab_arco_u05_v15_izq_2 (ENEL-SINDy docs/EXPERIMENT_PROTOCOL.md,
section 5). If the name given has no date, "<day><month>_<place>_" is put in front; if it has no
repetition, "_1" is appended; an existing name gets the next repetition, so nothing is overwritten.
When a run stops, one row is appended to <bag_dir>/notas_sesion.csv (the session sheet) with the
bag, times, place, surface, manoeuvre, repetition and the median non-zero /cmd_vel; battery voltage
and incidents are left for the operator.

Callbacks (start / stop from anywhere: a terminal, a joystick node, a script):
  topic  /dani/record         std_msgs/String   "<name>" starts a run, "" or "stop" stops it
  srv    /dani/record/start   std_srvs/Trigger  starts a run named with ~run (or "run")
  srv    /dani/record/stop    std_srvs/Trigger  stops the current run
  pub    /dani/record/status  std_msgs/String   "recording <name>" or "idle" (latched)

Examples:
  ros2 run ros_dani record.py recto_15cms        # waits for this node, then publishes once
  ros2 run ros_dani record.py stop
  ros2 topic pub -t 3 /dani/record std_msgs/msg/String "{data: recto_15cms}"   # repeats are ignored
  ros2 service call /dani/record/stop std_srvs/srv/Trigger

The bag itself is written by "ros2 bag record -s mcap", stopped with SIGINT so that metadata.yaml
is written.

Parameters: bag_dir (~/bags), place (lab), surface (""), topics (DaNI list below), extra_topics
([]), storage (mcap), run (name used by the start service and by start_on_launch),
start_on_launch (false), notes_file (notas_sesion.csv), qos_overrides (config/qos_overrides.yaml:
/scan is best effort, which Foxy's recorder does not match on its own).
"""
import csv
import datetime
import os
import re
import signal
import statistics
import subprocess

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

MONTHS = ['ene', 'feb', 'mar', 'abr', 'may', 'jun', 'jul', 'ago', 'sep', 'oct', 'nov', 'dic']
DATE_RE = re.compile(r'^\d{1,2}(%s)_' % '|'.join(MONTHS))
REP_RE = re.compile(r'^(.*)_(\d+)$')

# Topics of a DaNI run. Same /odom, /kiss/odometry and /cmd_vel as the mini rover; the encoder
# and PWM topics replace /encoder_speed and /motor_amps (the DaNI driver has no current sensor).
DEFAULT_TOPICS = [
    '/dani/enc', '/dani/joint_states', '/dani/pwm', '/dani/cmd_wheels',
    '/cmd_vel', '/wheel_velocities', '/odom', '/kiss/odometry',
    '/scan', '/tf', '/tf_static',
]
NOTES_FIELDS = ['bag', 'hora_inicio', 'hora_fin', 'duracion_s', 'lugar', 'superficie', 'maniobra',
                'v_cmd', 'w_cmd', 'repeticion', 'bateria_V_inicio', 'bateria_V_fin', 'incidentes']


def date_prefix(day):
    return '%d%s' % (day.day, MONTHS[day.month - 1])


def clean(name):
    return re.sub(r'[^A-Za-z0-9_\-]+', '_', name.strip()).strip('_')


class BagRecorder(Node):
    def __init__(self):
        super().__init__('bag_recorder')
        self.bag_dir = os.path.expanduser(self.declare_parameter('bag_dir', '~/bags').value)
        self.place = self.declare_parameter('place', 'lab').value
        self.surface = self.declare_parameter('surface', '').value
        self.topics = list(self.declare_parameter('topics', DEFAULT_TOPICS).value)
        self.topics += [t for t in self.declare_parameter('extra_topics', ['']).value if t]
        self.storage = self.declare_parameter('storage', 'mcap').value
        self.run = self.declare_parameter('run', 'run').value
        self.notes_file = self.declare_parameter('notes_file', 'notas_sesion.csv').value
        try:
            default_qos = os.path.join(get_package_share_directory('ros_dani'), 'config', 'qos_overrides.yaml')
        except Exception:
            default_qos = ''
        self.qos_overrides = self.declare_parameter('qos_overrides', default_qos).value
        start_on_launch = self.declare_parameter('start_on_launch', False).value

        self.proc = None
        self.name = None
        self.requested = None
        self.t_start = None
        self.cmds = []

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_status = self.create_publisher(String, '/dani/record/status', latched)
        self.create_subscription(String, '/dani/record', self.record_callback, 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.create_service(Trigger, '/dani/record/start', self.start_service)
        self.create_service(Trigger, '/dani/record/stop', self.stop_service)
        self.create_timer(1.0, self.check_process)
        self.publish_status()
        self.get_logger().info('Bag recorder ready: %s, %d topics, storage %s'
                               % (self.bag_dir, len(self.topics), self.storage))
        if start_on_launch:
            self.start(self.run)

    # ---- callbacks -------------------------------------------------------------------------
    def record_callback(self, msg):
        # Repeated messages are ignored (in Foxy "ros2 topic pub -t 3" is the reliable way to send
        # one from a terminal: "--once" exits before the subscription is matched).
        text = msg.data.strip()
        if text.lower() in ('', 'stop'):
            if self.proc is not None:
                self.stop()
        elif self.proc is None:
            ok, info = self.start(text)
            if not ok:
                self.get_logger().warn(info)
        elif text != self.requested:
            self.get_logger().warn('Already recording %s, stop it first' % self.name)

    def start_service(self, request, response):
        response.success, response.message = self.start(self.run)
        return response

    def stop_service(self, request, response):
        response.success, response.message = self.stop()
        return response

    def cmd_callback(self, msg):
        if self.proc is not None and (msg.linear.x or msg.angular.z):
            self.cmds.append((msg.linear.x, msg.angular.z))

    # ---- naming ----------------------------------------------------------------------------
    def bag_name(self, text):
        name = clean(text)
        if not DATE_RE.match(name):
            parts = [date_prefix(datetime.date.today())]
            if self.place and not name.startswith(self.place + '_'):
                parts.append(clean(self.place))
            name = '_'.join(parts + [name])
        m = REP_RE.match(name)
        base, rep = (m.group(1), int(m.group(2))) if m else (name, 1)
        while os.path.exists(os.path.join(self.bag_dir, '%s_%d' % (base, rep))):
            rep += 1
        return '%s_%d' % (base, rep)

    # ---- recording -------------------------------------------------------------------------
    def start(self, text):
        if self.proc is not None:
            return False, 'Already recording %s' % self.name
        os.makedirs(self.bag_dir, exist_ok=True)
        name = self.bag_name(text)
        cmd = ['ros2', 'bag', 'record', '-s', self.storage, '-o', os.path.join(self.bag_dir, name)]
        if self.qos_overrides:
            cmd += ['--qos-profile-overrides-path', self.qos_overrides]
        cmd += self.topics
        try:
            self.proc = subprocess.Popen(cmd, start_new_session=True)
        except OSError as e:
            return False, 'Could not start ros2 bag: %s' % e
        self.name = name
        self.requested = text
        self.t_start = datetime.datetime.now()
        self.cmds = []
        self.get_logger().info('Recording %s' % os.path.join(self.bag_dir, name))
        self.publish_status()
        return True, name

    def stop(self):
        if self.proc is None:
            return False, 'Not recording'
        proc, name = self.proc, self.name
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                self.get_logger().error('ros2 bag did not stop, sending SIGTERM')
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=5)
        t_end = datetime.datetime.now()
        self.write_notes(name, self.t_start, t_end)
        self.proc = None
        self.name = None
        self.get_logger().info('Stopped %s (%.1f s)' % (name, (t_end - self.t_start).total_seconds()))
        self.publish_status()
        return True, name

    def check_process(self):
        if self.proc is not None and self.proc.poll() is not None:
            self.get_logger().error('ros2 bag exited with code %d while recording %s'
                                    % (self.proc.returncode, self.name))
            self.stop()

    def publish_status(self):
        self.pub_status.publish(String(data='recording %s' % self.name if self.proc else 'idle'))

    def write_notes(self, name, t0, t1):
        path = os.path.join(self.bag_dir, self.notes_file)
        rest = DATE_RE.sub('', name)
        if self.place and rest.startswith(self.place + '_'):
            rest = rest[len(self.place) + 1:]
        m = REP_RE.match(rest)
        manoeuvre, rep = (m.group(1), m.group(2)) if m else (rest, '')
        v = statistics.median(c[0] for c in self.cmds) if self.cmds else ''
        w = statistics.median(c[1] for c in self.cmds) if self.cmds else ''
        row = dict(bag=name, hora_inicio=t0.strftime('%H:%M:%S'), hora_fin=t1.strftime('%H:%M:%S'),
                   duracion_s='%.1f' % (t1 - t0).total_seconds(), lugar=self.place,
                   superficie=self.surface, maniobra=manoeuvre,
                   v_cmd='%.3f' % v if v != '' else '', w_cmd='%.3f' % w if w != '' else '',
                   repeticion=rep, bateria_V_inicio='', bateria_V_fin='', incidentes='')
        new = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=NOTES_FIELDS)
            if new:
                writer.writeheader()
            writer.writerow(row)


def main():
    rclpy.init()
    node = BagRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.proc is not None:
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
