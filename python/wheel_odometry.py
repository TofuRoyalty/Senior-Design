"""Odometry node: listens to /wheel/encoders, tracks where the cart is, and publishes it on /wheel/odom."""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

# cart measurements. keep these the same in motor_driver.py
WHEEL_RADIUS = 0.10   # meters
WHEEL_SPACING = 0.40  # meters, center of left wheel to center of right wheel

MAX_STEP = 0.5  # meters. A wheel can't really move this far between two readings, so a bigger jump means an encoder reset or glitch.


def update_pose(x, y, heading, left_distance, right_distance):
    """Move the cart's (x, y, heading) by how far each wheel rolled (meters). Returns the new (x, y, heading)."""
    distance = (left_distance + right_distance) / 2          # how far the cart's center moved
    turn = (right_distance - left_distance) / WHEEL_SPACING  # how much the cart rotated (rad)

    # Assume it moved in the direction halfway between the old and new heading.
    x = x + distance * math.cos(heading + turn / 2)
    y = y + distance * math.sin(heading + turn / 2)
    heading = heading + turn
    heading = math.atan2(math.sin(heading), math.cos(heading))  # keep heading between -pi and pi
    return x, y, heading


class WheelOdometry(Node):

    def __init__(self):
        super().__init__('wheel_odometry')
        self.x = 0.0        # meters, starts at the origin
        self.y = 0.0
        self.heading = 0.0  # radians, 0 = facing +x, positive = turned left
        self.last_left = None
        self.last_right = None
        self.last_time = None

        self.create_subscription(JointState, '/wheel/encoders', self.on_encoders, 10)
        self.publisher = self.create_publisher(Odometry, '/wheel/odom', 10)

    def on_encoders(self, msg):
        """ROS calls this every time motor_driver publishes wheel angles."""
        left_angle = msg.position[0]
        right_angle = msg.position[1]
        now = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

        if self.last_left is None:  # first reading: just remember it
            self.remember(left_angle, right_angle, now)
            return

        left_distance = (left_angle - self.last_left) * WHEEL_RADIUS  # radians * radius = meters rolled
        right_distance = (right_angle - self.last_right) * WHEEL_RADIUS
        dt = now - self.last_time
        self.remember(left_angle, right_angle, now)

        if dt <= 0 or abs(left_distance) > MAX_STEP or abs(right_distance) > MAX_STEP:
            return  # bad reading, skip it and start fresh from this one

        self.x, self.y, self.heading = update_pose(self.x, self.y, self.heading, left_distance, right_distance)

        forward_speed = (left_distance + right_distance) / 2 / dt
        turn_speed = (right_distance - left_distance) / WHEEL_SPACING / dt
        self.publish_odom(msg.header.stamp, forward_speed, turn_speed)

    def remember(self, left_angle, right_angle, now):
        self.last_left = left_angle
        self.last_right = right_angle
        self.last_time = now

    def publish_odom(self, stamp, forward_speed, turn_speed):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        # ROS stores heading as a quaternion. For a flat floor it is just these two numbers.
        msg.pose.pose.orientation.z = math.sin(self.heading / 2)
        msg.pose.pose.orientation.w = math.cos(self.heading / 2)

        msg.twist.twist.linear.x = forward_speed
        msg.twist.twist.angular.z = turn_speed

        self.publisher.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(WheelOdometry())
