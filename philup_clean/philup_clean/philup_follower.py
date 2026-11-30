#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import json
import math
import time
import RPi.GPIO as GPIO
# import board
# import neopixel

# ── EYES ──────────────────────────────────────────────────────────────────────

# LED_PIN   = board.D23
# LED_COUNT = 14
# BRIGHTNESS = 0.2
# OUTER1 = [1, 2, 3, 4, 5, 6]
# OUTER2 = [8, 9, 10, 11, 12, 13]

class Eyes:
    def __init__(self):
        # self.pixels = neopixel.NeoPixel(
        #     LED_PIN, LED_COUNT,
        #     brightness=BRIGHTNESS,
        #     auto_write=False,
        #     pixel_order=neopixel.GRB
        # )
        self._mode = 'off'
        self._base_hue = 0.0
        # self._fade_buf = [(0, 0, 0)] * LED_COUNT

    def set_mode(self, mode: str):
        mode = mode.strip().lower()
        if mode != self._mode:
            self._mode = mode
            self._base_hue = 0.0
            # self._fade_buf = [(0, 0, 0)] * LED_COUNT

    def tick(self):
        dispatch = {
            'search':      self._search,
            'ramp':        self._ramp,
            'low_battery': self._low_battery,
            'lost':        self._lost,
            'party':       self._party,
        }
        dispatch.get(self._mode, self._off)()

    def off(self):
        # self.pixels.fill((0, 0, 0))
        # self.pixels.show()
        pass

    def _search(self):
        # cyan = (0, 255, 255)
        # self.pixels.fill((0, 0, 0))
        # for i in range(4):
        #     self.pixels[i] = cyan
        # self.pixels[6] = cyan
        # for i in range(7, 10):
        #     self.pixels[i] = cyan
        # self.pixels[12] = cyan
        # self.pixels[13] = cyan
        # self.pixels.show()
        pass

    def _ramp(self):
        # self.pixels.fill((0, 255, 10))
        # self.pixels.show()
        pass

    def _low_battery(self):
        # yellow = (255, 120, 0)
        # t = time.monotonic() % 0.9
        # self.pixels.fill((0, 0, 0))
        # if t < 0.5:
        #     for i in range(3):
        #         self.pixels[i] = yellow
        #     self.pixels[5] = yellow
        #     self.pixels[6] = yellow
        #     for i in range(7, 11):
        #         self.pixels[i] = yellow
        #     self.pixels[13] = yellow
        # self.pixels.show()
        pass

    def _lost(self):
        # red = (255, 0, 10)
        # FADE = 120
        # self._fade_buf = [
        #     (int(r * FADE / 255), int(g * FADE / 255), int(b * FADE / 255))
        #     for r, g, b in self._fade_buf
        # ]
        # step = int((time.monotonic() * (1000 / 90)) % 6)
        # self._fade_buf[OUTER1[step]] = red
        # self._fade_buf[OUTER2[step]] = red
        # for i, color in enumerate(self._fade_buf):
        #     self.pixels[i] = color
        # self.pixels.show()
        pass

    def _party(self):
        # import colorsys
        # for i in range(LED_COUNT):
        #     hue = (self._base_hue + i / LED_COUNT) % 1.0
        #     r, g, b = colorsys.hsv_to_rgb(hue, 1.0, 1.0)
        #     self.pixels[i] = (int(r * 255), int(g * 255), int(b * 255))
        # self.pixels.show()
        # self._base_hue = (self._base_hue + 0.005) % 1.0
        pass

    def _off(self):
        # self.pixels.fill((0, 0, 0))
        # self.pixels.show()
        pass


# ── YEEHAW ────────────────────────────────────────────────────────────────────

SWITCH_PIN = 17

class Yeehaw:
    def __init__(self, cmd_pub, logger):
        self._pub = cmd_pub
        self._log = logger
        GPIO.setmode(GPIO.BCM)
        GPIO.setup(SWITCH_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)

    def run(self):
        from Rosmaster_Lib import Rosmaster
        car = Rosmaster(car_type=4, com="/dev/ttyUSB0")
        car.set_pwm_servo(1, 0)

        msg = Twist()
        msg.linear.x = 0.25
        while GPIO.input(SWITCH_PIN) == GPIO.HIGH:
            self._pub.publish(msg)
            time.sleep(0.05)

        self._pub.publish(Twist())
        time.sleep(1.0)
        car.set_pwm_servo(1, 110)
        time.sleep(2.0)
        car.set_pwm_servo(1, 0)
        time.sleep(2.0)
        self._log.info('YEEHAW')

        msg.linear.x = -0.25
        end = time.time() + 2.5
        while time.time() < end:
            self._pub.publish(msg)
            time.sleep(0.05)
        self._pub.publish(Twist())


# ── WAYPOINT FOLLOWER ─────────────────────────────────────────────────────────

class WaypointFollower(Node):
    def __init__(self):
        super().__init__('waypoint_follower')

        self.declare_parameter('waypoints_path', '')
        path = self.get_parameter('waypoints_path').get_parameter_value().string_value

        # ── DRIVE ─────────────────────────────────────────────────────
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.x = self.y = self.yaw = 0.0
        self.threshold = 0.15
        self.linear_speed = 0.1
        self.angular_speed = 0.01
        # ──────────────────────────────────────────────────────────────

        self.yeehaw = Yeehaw(self.cmd_pub, self.get_logger())
        self.eyes = Eyes()

        self.create_timer(0.01, self.tick_callback)

        with open(path, 'r') as f:
            self.waypoints = json.load(f)

        self.index = 0
        self.finished = False
        self.get_logger().info(f'Loaded {len(self.waypoints)} waypoints')

        self.create_timer(0.1, self.follow)

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def tick_callback(self):
        self.eyes.tick()

    def follow(self):
        if self.finished:
            return

        if self.index >= len(self.waypoints):
            self.finished = True
            self.get_logger().info('Done')
            self.cmd_pub.publish(Twist())
            self.eyes.set_mode('party')
            return

        wp = self.waypoints[self.index]
        dx = wp['x'] - self.x
        dy = wp['y'] - self.y
        dist = math.sqrt(dx**2 + dy**2)

        if dist < self.threshold:
            self.handle_action(wp.get('action', 'none'))
            self.index += 1
            return

        target_yaw = math.atan2(dy, dx)
        angle_err = math.atan2(
            math.sin(target_yaw - self.yaw),
            math.cos(target_yaw - self.yaw)
        )

        cmd = Twist()
        if abs(angle_err) > 0.3:
            cmd.angular.z = 2.0 * angle_err
        else:
            cmd.linear.x = self.linear_speed
            cmd.angular.z = 2.0 * angle_err
        self.cmd_pub.publish(cmd)

    def handle_action(self, action):
        if action == 'dropoff':
            self.get_logger().info('Dropoff at ramp')
            self.eyes.set_mode('ramp')
            #self.yeehaw.run()
            self.get_logger().info('Dropoff done')
            self.finished = True
            self.cmd_pub.publish(Twist())
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(WaypointFollower())


if __name__ == '__main__':
    main()
