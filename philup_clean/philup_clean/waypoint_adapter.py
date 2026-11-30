#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from geometry_msgs.msg import PoseStamped, Twist
import json, math, time, sys
import RPi.GPIO as GPIO
from Rosmaster_Lib import Rosmaster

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
        with open(waypoints_path) as f:
            wps = json.load(f)
        self._dropoff   = wps[-1]
        self._waypoints = wps[:-1]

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
        self._send_and_wait(self._follow, goal)
        self.get_logger().info('Sweep done')

        self.get_logger().info('Navigating to ramp...')
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = make_pose(self, self._dropoff)
        self._send_and_wait(self._nav, nav_goal)
        self.get_logger().info('At ramp, running dropoff')
        self._yeehaw()

    def _yeehaw(self):
        GPIO.setmode(GPIO.BCM)
        GPIO.setup(SWITCH_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        car = Rosmaster(car_type=4, com="/dev/ttyUSB0")
        car.set_pwm_servo(1, 0)
        msg = Twist()
        msg.linear.x = 0.25
        while GPIO.input(SWITCH_PIN) == GPIO.HIGH:
            self._cmd.publish(msg)
            time.sleep(0.05)
        self._cmd.publish(Twist())
        time.sleep(1.0)
        car.set_pwm_servo(1, 110)
        time.sleep(2.0)
        car.set_pwm_servo(1, 0)
        time.sleep(2.0)
        self.get_logger().info('YEEHAW')
        msg.linear.x = -0.25
        end = time.time() + 2.5
        while time.time() < end:
            self._cmd.publish(msg)
            time.sleep(0.05)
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
