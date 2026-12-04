#!/usr/bin/env python3
"""Move the ramp servo to its closed position, then exit.

Run: ros2 run philup_clean servo_close
"""
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

CLOSED_ANGLE = 0   # same "closed" value yeehaw.py sends on /ramp_servo


def main():
    rclpy.init()
    node = Node('servo_close')
    pub = node.create_publisher(Int32, '/ramp_servo', 10)

    # wait up to 3 s for whatever drives the servo to be listening
    end = time.time() + 3.0
    while pub.get_subscription_count() == 0 and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        node.get_logger().warn('Nothing is listening on /ramp_servo '
                               '(is bringup running?) - sending anyway')

    for _ in range(5):
        pub.publish(Int32(data=CLOSED_ANGLE))
        rclpy.spin_once(node, timeout_sec=0.1)
    node.get_logger().info(f'Servo closed ({CLOSED_ANGLE})')

    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
