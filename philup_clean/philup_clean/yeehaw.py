import RPi.GPIO as GPIO
import time
SWITCH_PIN = 17

class Yeehaw:
    def __init__(self, cmd_pub, logger):
        self._pub = cmd_pub
        self._log = logger
        GPIO.setmode(GPIO.BCM)
        GPIO.setup(SWITCH_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)

    def run(self):
        from Rosmaster_Lib import Rosmaster
        from geometry_msgs.msg import Twist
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
