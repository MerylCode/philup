#!/usr/bin/env python3
"""Save the ramp pose during mapping, or initialize AMCL from that pose."""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener, TransformException


class RampNode(Node):
    def __init__(self):
        super().__init__('record_ramp')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def save(self, path):
        print('With SLAM running, position Philup at the ramp in the desired return orientation.')
        input('Press Enter to record the map-frame pose... ')
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                transform = self.buffer.lookup_transform('map', 'base_link', Time())
                t, q = transform.transform.translation, transform.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                pose = {'frame_id': 'map', 'x': t.x, 'y': t.y, 'yaw': yaw}
                if not all(math.isfinite(pose[k]) for k in ('x', 'y', 'yaw')):
                    raise ValueError('Invalid transform')
                path = os.path.expanduser(path)
                os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
                with open(path, 'w') as f:
                    json.dump(pose, f, indent=2)
                    f.write('\n')
                print(f'Saved ramp pose to {path}: {pose}')
                return
            except TransformException:
                pass
        raise RuntimeError('No map -> base_link transform. Check SLAM and TF, then try again.')

    def initialize(self, path):
        with open(os.path.expanduser(path)) as f:
            pose = json.load(f)
        if pose.get('frame_id') != 'map':
            raise ValueError('Ramp pose must be in the map frame')
        x, y, yaw = (float(pose[k]) for k in ('x', 'y', 'yaw'))
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError('Ramp pose must contain finite x, y, yaw')
        print('Place Philup at the saved ramp position and orientation.')
        print('Waiting up to 15 seconds for an /initialpose subscriber...')
        deadline = time.monotonic() + 15.0
        while self.publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.publisher.get_subscription_count() == 0:
            raise RuntimeError('No /initialpose subscriber. Start AMCL and check its lifecycle state.')
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.07
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(msg)
        print(f'Sent AMCL initial pose: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}')
        rclpy.spin_once(self, timeout_sec=0.5)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['save', 'initialize'])
    parser.add_argument('ramp_file', help='Path to ramp pose JSON')
    options = parser.parse_args(args if args is not None else sys.argv[1:])
    rclpy.init()
    node = RampNode()
    try:
        if options.mode == 'save':
            node.save(options.ramp_file)
        else:
            node.initialize(options.ramp_file)
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        node.get_logger().error(str(exc))
        raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
