#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from geometry_msgs.msg import PoseStamped, Twist
import json, math, time, sys
import RPi.GPIO as GPIO
from Rosmaster_Lib import Rosmaster
#import board
#from rainbowio import colorwheel
#import neopixel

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
        self.searching(4)
        goal = FollowWaypoints.Goal()
        goal.poses = [make_pose(self, wp) for wp in self._waypoints]
        self.get_logger().info(f'Sending {len(goal.poses)} waypoints')
        self._send_and_wait(self._follow, goal)
        self.get_logger().info('Sweep done')
        self.ramp()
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
        self.rainbow(0)
        msg.linear.x = -0.25
        end = time.time() + 2.5
        while time.time() < end:
            self._cmd.publish(msg)
            time.sleep(0.05)
        self._cmd.publish(Twist())
        GPIO.cleanup()
        
def rainbow(speed):
    num_pixels = 14
    pixels = neopixel.NeoPixel(board.GP18, num_pixels, auto_write=False)
    pixels.brightness = 0.5

    for j in range(255):
    for i in range(num_pixels):
        pixel_index = (i * 256 // num_pixels) + j
        pixels[i] = colorwheel(pixel_index & 255)
    pixels.show()
    time.sleep(speed)

def searching(delay):
    num_pixels = 14
    pixels = neopixel.NeoPixel(board.GP18, num_pixels, auto_write=False)
    pixels.brightness = 0.5
    cyan = (0, 255, 255)
    
    lefteye = [0, 1, 2, 3, 6]
    righteye = [7, 8, 9, 12, 13]
    pixels.fill((0, 0, 0))
    for i in lefteye:
    	pixels[i] = cyan
    for i in righteye:
    	pixels[i] = cyan
    pixels.show()
    time.sleep(delay)

    pixels.fill((0, 0, 0))
    pixels.show()
    time.sleep(.75)
    
def ramp():
    num_pixels = 14
    pixels = neopixel.NeoPixel(board.GP18, num_pixels, auto_write=False)
    pixels.brightness = 0.5
    green = (0, 255, 10)

    pixels.fill(green)
    pixels.show()
    
def lowbattery(delay):
    num_pixels = 14
    pixels = neopixel.NeoPixel(board.GP18, num_pixels, auto_write=False)
    pixels.brightness = 0.5
    yellow = (255, 120, 0)
    
    righteye = [0, 1, 2, 3, 6]
    lefteye = [7, 8, 9, 12, 13]
    pixels.fill((0, 0, 0))
    for i in righteye:
    	pixels[i] = yellow
    for i in lefteye:
    	pixels[i] = yellow
    pixels.show()
    time.sleep(delay)

    pixels.fill((0, 0, 0))
    pixels.show()
    time.sleep(.75)

def fade_buffer(fade_amount):
    num_pixels = 14
    pixels = neopixel.NeoPixel(board.GP18, num_pixels, auto_write=False)
    pixels.brightness = 0.5
    for i in range(num_pixels):
        r, g, b = pixels[i]
        pixels[i] = (r * fade_amount // 255,
                     g * fade_amount // 255,
                     b * fade_amount // 255)

def lost():
    outer1 = [1, 2, 3, 4, 5, 6]
    outer2 = [8, 9, 10, 11, 12, 13]
    for i in range(6):
        fade_buffer(70)          # lower = shorter tail, higher = longer tail
        pixels[outer1[i]] = red   # use outer1[5 - i] for reverse direction
        pixels[outer2[i]] = red   # use outer2[5 - i] for reverse direction
        pixels.show()
        time.sleep(0.09)
        
def main():
    rclpy.init()
    path = sys.argv[1] if len(sys.argv) > 1 else \
        '/home/philup/ros2_ws/src/philup_clean/map/waypoints.json'
    node = WaypointAdapter(path)
    node.run()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
