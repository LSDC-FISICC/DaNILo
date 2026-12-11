#!/usr/bin/env python3
"""Start or stop a DaNILo bag from a terminal (or from any script) through bag_recorder.py.

  ros2 run ros_dani record.py recto_15cms     # -> ~/bags/<day><month>_<place>_recto_15cms_<n>/
  ros2 run ros_dani record.py stop

Waits until bag_recorder is subscribed to /dani/record before publishing (in Foxy,
"ros2 topic pub --once" can exit before that and the message is lost), then prints the status.
"""
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(args) != 1:
        print(__doc__)
        return 2
    rclpy.init()
    node = rclpy.create_node('record_cli')
    pub = node.create_publisher(String, '/dani/record', 10)
    status = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/dani/record/status', lambda m: status.append(m.data), latched)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 10.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print('bag_recorder is not running (no subscriber on /dani/record)')
        return 1
    # Wait for the latched status, then publish until the status changes: the recorder ignores
    # repeats, and in Foxy a message sent right after matching can still be lost.
    t0 = time.time()
    while not status and time.time() - t0 < 2.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    before = status[-1] if status else None
    want_stop = args[0].strip().lower() in ('', 'stop')
    done = False
    t0 = time.time()
    while not done and time.time() - t0 < 6.0:
        pub.publish(String(data=args[0]))
        t1 = time.time()
        while time.time() - t1 < 1.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = status[-1] if status else None
            if (want_stop and now == 'idle') or (not want_stop and now and now.startswith('recording')
                                                   and now != before):
                done = True
                break
        if want_stop and before == 'idle':
            done = True
    print(status[-1] if status else 'no status from bag_recorder')
    ok = done
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
