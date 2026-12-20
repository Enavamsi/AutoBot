#!/usr/bin/env python3
"""Live integration test for my_robot_bringup/nav_bringup.launch.py.

Checks that /odom, /odometry/filtered, /scan, TF (map->odom->base_footprint->base_link->lidar_link),
and both Nav2 lifecycle managers reach active state with no transform timeouts.
"""
import os
import re
import signal
import subprocess
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


def run_once(timeout_s=25.0):
    rclpy.init()
    node = rclpy.create_node('verify_nav_bringup')
    counts = {'odom': 0, 'ekf': 0, 'scan': 0}
    tf_edges = set()
    tf_static_edges = set()

    node.create_subscription(Odometry, '/odom', lambda m: counts.__setitem__('odom', counts['odom'] + 1), 10)
    node.create_subscription(Odometry, '/odometry/filtered', lambda m: counts.__setitem__('ekf', counts['ekf'] + 1), 10)
    node.create_subscription(LaserScan, '/scan', lambda m: counts.__setitem__('scan', counts['scan'] + 1), 10)
    node.create_subscription(
        TFMessage,
        '/tf',
        lambda m: [tf_edges.add((t.header.frame_id, t.child_frame_id)) for t in m.transforms],
        10,
    )
    node.create_subscription(
        TFMessage,
        '/tf_static',
        lambda m: [tf_static_edges.add((t.header.frame_id, t.child_frame_id)) for t in m.transforms],
        QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )

    proc = subprocess.Popen(
        ['ros2', 'launch', 'my_robot_bringup', 'nav_bringup.launch.py'],
        preexec_fn=os.setsid,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    t0 = time.time()
    try:
        while time.time() - t0 < timeout_s:
            rclpy.spin_once(node, timeout_sec=0.1)
            all_edges = tf_edges | tf_static_edges
            if (
                counts['odom'] >= 10
                and counts['ekf'] >= 5
                and counts['scan'] >= 5
                and {('map', 'odom'), ('odom', 'base_footprint'), ('base_footprint', 'base_link'), ('base_link', 'lidar_link')}.issubset(all_edges)
            ):
                # Give Nav2 extra time to finish activating all servers.
                t_extra = time.time()
                while time.time() - t_extra < 6.0:
                    rclpy.spin_once(node, timeout_sec=0.1)
                break
    finally:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        try:
            out, _ = proc.communicate(timeout=6)
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            out, _ = proc.communicate()
        node.destroy_node()
        rclpy.shutdown()

    all_edges = tf_edges | tf_static_edges
    required_edges = {
        ('map', 'odom'),
        ('odom', 'base_footprint'),
        ('base_footprint', 'base_link'),
        ('base_link', 'lidar_link'),
    }
    missing = required_edges - all_edges
    clean = re.sub(r'\x1b\[[0-9;]*m', '', out)
    loc_active = '[lifecycle_manager_localization]: Managed nodes are active' in clean
    nav_active = '[lifecycle_manager_navigation]: Managed nodes are active' in clean
    print(f'counts={counts} missing_tf={missing} loc_active={loc_active} nav_active={nav_active}')
    if missing or counts['odom'] == 0 or counts['ekf'] == 0 or counts['scan'] == 0 or not (loc_active and nav_active):
        print('--- relevant log lines ---')
        for line in clean.splitlines():
            if any(k in line for k in ('ERROR', 'WARN', 'Timed out', 'retry', 'Retrying', 'config OK', 'current scan mode', 'Managed nodes are active')):
                if 'ROS_LOCALHOST_ONLY' not in line and 'localhost_only' not in line:
                    print(line)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(run_once())
