#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String, Int32
import json, math, time, sys
import RPi.GPIO as GPIO
from Rosmaster_Lib import Rosmaster
from philup_clean.yeehaw import Yeehaw

SWITCH_PIN = 17

def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)

def make_pose(node, wp):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x = wp['x']
    p.pose.position.y = wp['y']
    _, _, z, w = yaw_to_quat(wp.get('yaw', 0.0))
    p.pose.orientation.z = z
    p.pose.orientation.w = w
    return p

class WaypointAdapter(Node):
    def __init__(self, waypoints_path):
        super().__init__('waypoint_adapter')
        self._follow = ActionClient(self, FollowWaypoints, 'follow_waypoints')
        self._nav    = ActionClient(self, NavigateToPose,  'navigate_to_pose')
        self._cmd    = self.create_publisher(Twist, '/cmd_vel', 10)
        # eyes: transient local so eyes_node gets the latest pattern even
        # if it starts (or reconnects) after we publish
        eyes_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._eyes   = self.create_publisher(String, 'eyes', eyes_qos)
        # ramp tip servo for the drop-off (same topic yeehaw_node uses)
        self._servo  = self.create_publisher(Int32, '/ramp_servo', 10)
        with open(waypoints_path) as f:
            wps = json.load(f)
        self._dropoff   = wps[-1]
        self._waypoints = wps[:-1]

    def _set_eyes(self, pattern):
        self._eyes.publish(String(data=pattern))
        self.get_logger().info(f'Eyes: {pattern}')

    def _send_and_wait(self, client, goal):
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            return None
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return result_future.result()

    def run(self):
        self.get_logger().info('Waiting for Nav2...')
        self._follow.wait_for_server()
        self._nav.wait_for_server()
        time.sleep(3.0)

        goal = FollowWaypoints.Goal()
        goal.poses = [make_pose(self, wp) for wp in self._waypoints]
        self.get_logger().info(f'Sending {len(goal.poses)} waypoints')
        self._set_eyes('searching')
        self._send_and_wait(self._follow, goal)
        self.get_logger().info('Sweep done')

        self.get_logger().info('Navigating to ramp...')
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = make_pose(self, self._dropoff)
        self._send_and_wait(self._nav, nav_goal)
        self.get_logger().info('At ramp, running dropoff')
        self._set_eyes('ramp')
        self._yeehaw()
        self._set_eyes('party')
        time.sleep(1.0)  # give the last eyes message time to go out

    def _yeehaw(self):
        # Ramp drop-off: uses the Yeehaw class from yeehaw.py (odom-guided
        # climb to the switch, servo tip on /ramp_servo, guided roll-down).
        try:
            Yeehaw(self._cmd, self._servo, self.get_logger(), node=self).run()
        finally:
            self._cmd.publish(Twist())
            GPIO.cleanup()

def main():
    rclpy.init()
    path = sys.argv[1] if len(sys.argv) > 1 else \
        '/home/philup/ros2_ws/src/philup_clean/map/waypoints.json'
    node = WaypointAdapter(path)
    node.run()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
