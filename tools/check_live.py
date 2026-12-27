#!/usr/bin/env python3
"""Observe a running simulation without sending motion commands or changing the floor."""
import argparse
from time import monotonic

import rclpy
from autonomous_vacuum_interfaces.action import VacuumTask
from autonomous_vacuum_interfaces.msg import VacuumStatus
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from smart_vacuum_interfaces.srv import SetFloorLevel
from tf2_msgs.msg import TFMessage


def stamp(msg):
    return msg.header.stamp.sec, msg.header.stamp.nanosec


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--no-camera', action='store_true')
    parser.add_argument('--timeout', type=float, default=75)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('vacuum_check')
    floor = node.create_client(SetFloorLevel, '/vacuum/set_floor_level')
    task = ActionClient(node, VacuumTask, '/vacuum/run_task')
    odom_times, tf_times = set(), set()
    seen = set()
    expected = {'/clock', '/odom', '/scan', '/tf', '/vacuum/status',
                '/vacuum/set_floor_level', '/vacuum/run_task'}

    def observe(topic, msg_type, valid):
        def callback(msg):
            if valid(msg):
                seen.add(topic)
        node.create_subscription(msg_type, topic, callback, qos_profile_sensor_data)

    def odom(msg):
        if msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_footprint':
            odom_times.add(stamp(msg))
            return True
        return False

    def tf(msg):
        for transform in msg.transforms:
            if transform.header.frame_id == 'odom' and transform.child_frame_id == 'base_footprint':
                tf_times.add(stamp(transform))
        return bool(tf_times & odom_times)

    observe('/clock', Clock, lambda m: m.clock.sec > 0 or m.clock.nanosec > 0)
    observe('/odom', Odometry, odom)
    observe('/tf', TFMessage, tf)
    observe('/scan', LaserScan,
            lambda m: m.header.frame_id == 'laser_link' and len(m.ranges) == 360)
    observe('/vacuum/status', VacuumStatus, lambda m: 0 <= m.battery_percent <= 100)
    if not args.no_camera:
        expected.update(['/camera/image_raw', '/camera/camera_info'])

        def camera(msg):
            return (msg.header.frame_id == 'camera_optical_link' and
                    (msg.width, msg.height) == (640, 480))

        observe('/camera/image_raw', Image, camera)
        observe('/camera/camera_info', CameraInfo, camera)
    end = monotonic() + args.timeout
    try:
        while rclpy.ok() and monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.25)
            if floor.service_is_ready():
                seen.add('/vacuum/set_floor_level')
            if task.server_is_ready():
                seen.add('/vacuum/run_task')
            if not expected - seen:
                print('HW2 live check passed:', ', '.join(sorted(seen)))
                return
        raise SystemExit('HW2 missing or invalid: ' + ', '.join(sorted(expected - seen)))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
