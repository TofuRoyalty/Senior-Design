"""Motor node: listens to /cmd_vel, drives the RoboClaw, and publishes wheel angles on /wheel/encoders."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState

# cart measurements. keep these the same in wheel_odometry.py
WHEEL_RADIUS = 0.10            # meters
WHEEL_SPACING = 0.40           # meters, center of left wheel to center of right wheel
ENCODER_COUNTS_PER_REV = 1000  # encoder counts per full wheel turn (made-up until measured)
MAX_WHEEL_SPEED = 0.35         # meters per second, safety limit for each wheel

# ---- Encoders ----
# False: no encoders. Send raw power (DutyM1M2). Speed is approximate and wheel odometry gets no data.
# True:  encoders installed and RoboClaw speed PID tuned. Send exact speeds (SpeedM1M2) and publish encoder data.
HAS_ENCODERS = False
MOTOR_FULL_POWER_SPEED = 75 * 2 * math.pi / 60  # rad/s at full power (motor rating is 75 RPM). Only used without encoders.

SERIAL_PORT = '/dev/ttyACM0'  # RoboClaw over USB on the Jetson
BAUD = 38400
ROBOCLAW_ADDRESS = 0x80       # RoboClaw factory default (128)
LOOP_HZ = 20
COMMAND_TIMEOUT = 0.5         # seconds. Stop the wheels if /cmd_vel goes quiet this long.


def cmd_vel_to_wheel_speeds(linear, angular):
    """linear = forward m/s, angular = turn rad/s (positive = left). Returns (left, right) wheel speeds in rad/s."""
    # Turning left means the right wheel goes faster than the left wheel.
    left = linear - angular * WHEEL_SPACING / 2
    right = linear + angular * WHEEL_SPACING / 2

    left = max(-MAX_WHEEL_SPEED, min(left, MAX_WHEEL_SPEED))  # clamp to the speed limit
    right = max(-MAX_WHEEL_SPEED, min(right, MAX_WHEEL_SPEED))

    return left / WHEEL_RADIUS, right / WHEEL_RADIUS  # m/s divided by radius = rad/s


def radians_to_counts(radians):
    return radians * ENCODER_COUNTS_PER_REV / (2 * math.pi)


def counts_to_radians(counts):
    return counts * (2 * math.pi) / ENCODER_COUNTS_PER_REV


def speed_to_duty(wheel_speed):
    """Wheel speed in rad/s -> RoboClaw power level. A guess based on the motor rating, not a measurement."""
    duty = int(wheel_speed / MOTOR_FULL_POWER_SPEED * 32767)
    return max(-32767, min(duty, 32767))


class MotorDriver(Node):

    def __init__(self):
        super().__init__('motor_driver')
        self.mock = self.declare_parameter('mock', True).value  # True = fake motors, no hardware needed

        self.left_speed = 0.0       # wanted wheel speed, rad/s
        self.right_speed = 0.0
        self.last_command_time = 0.0
        self.fake_left_angle = 0.0  # only used in mock mode
        self.fake_right_angle = 0.0

        self.roboclaw = None
        if not self.mock:
            from basicmicro import Basicmicro
            self.roboclaw = Basicmicro(SERIAL_PORT, BAUD)
            if not self.roboclaw.Open():
                raise RuntimeError('Could not open RoboClaw on ' + SERIAL_PORT)

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.publisher = self.create_publisher(JointState, '/wheel/encoders', 10)
        self.create_timer(1.0 / LOOP_HZ, self.loop)

    def on_cmd_vel(self, msg):
        """ROS calls this every time someone publishes to /cmd_vel."""
        self.left_speed, self.right_speed = cmd_vel_to_wheel_speeds(msg.linear.x, msg.angular.z)
        self.last_command_time = time.monotonic()

    def loop(self):
        """ROS calls this 20 times a second."""
        if time.monotonic() - self.last_command_time > COMMAND_TIMEOUT:
            self.left_speed = 0.0
            self.right_speed = 0.0

        self.send_to_motors(self.left_speed, self.right_speed)

        angles = self.read_encoders()
        if angles is not None:
            self.publish_encoders(angles[0], angles[1])

    def send_to_motors(self, left, right):
        """left/right are wheel speeds in rad/s."""
        if self.mock:
            # Pretend the wheels turned exactly as asked.
            self.fake_left_angle += left / LOOP_HZ
            self.fake_right_angle += right / LOOP_HZ
            return

        # M1 = left motor, M2 = right motor.
        if HAS_ENCODERS:
            # Exact speed: SpeedM1M2 wants encoder counts per second.
            self.roboclaw.SpeedM1M2(ROBOCLAW_ADDRESS, int(radians_to_counts(left)), int(radians_to_counts(right)))
        else:
            # Raw power: DutyM1M2 wants -32767 (full reverse) to 32767 (full forward).
            self.roboclaw.DutyM1M2(ROBOCLAW_ADDRESS, speed_to_duty(left), speed_to_duty(right))

    def read_encoders(self):
        """Returns (left, right) total wheel angle in radians, or None if the read failed."""
        if self.mock:
            return self.fake_left_angle, self.fake_right_angle
        if not HAS_ENCODERS:
            return None  # nothing to read, so nothing gets published

        ok, left_counts, right_counts = self.roboclaw.GetEncoders(ROBOCLAW_ADDRESS)
        if not ok:
            self.get_logger().warning('Encoder read failed')
            return None

        # The library returns the counts as unsigned 32-bit numbers. Convert them to signed, so going backward gives negative numbers.
        if left_counts >= 2**31:
            left_counts -= 2**32
        if right_counts >= 2**31:
            right_counts -= 2**32

        return counts_to_radians(left_counts), counts_to_radians(right_counts)

    def publish_encoders(self, left_angle, right_angle):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['left_wheel_joint', 'right_wheel_joint']
        msg.position = [left_angle, right_angle]
        self.publisher.publish(msg)

    def stop(self):
        if self.roboclaw is not None:
            self.send_to_motors(0.0, 0.0)
            self.roboclaw.close()


def main():
    rclpy.init()
    node = MotorDriver()
    try:
        rclpy.spin(node)  # runs until Ctrl+C
    finally:
        node.stop()       # always stop the motors on the way out
