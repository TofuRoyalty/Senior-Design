"""IMU node: reads the Adafruit LSM6DSOX and publishes it on /imu/data_raw, 50 times a second."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class ImuDriver(Node):

    def __init__(self):
        super().__init__('imu_driver')
        self.mock = self.declare_parameter('mock', True).value  # True = fake data, no hardware needed

        self.sensor = None
        if not self.mock:
            import board
            from adafruit_lsm6ds.lsm6dsox import LSM6DSOX
            self.sensor = LSM6DSOX(board.I2C())  # default I2C address 0x6A

        self.publisher = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.create_timer(1.0 / 50, self.loop)  # ROS calls loop() 50 times a second

    def loop(self):
        accel, gyro = self.read_imu()
        self.publish_imu(accel, gyro)

    def read_imu(self):
        """Returns (acceleration in m/s^2, rotation speed in rad/s), each an (x, y, z) tuple."""
        if self.mock:
            return (0.0, 0.0, 9.81), (0.0, 0.0, 0.0)  # sitting still and level
        return self.sensor.acceleration, self.sensor.gyro  # Adafruit already uses ROS units

    def publish_imu(self, accel, gyro):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'

        msg.linear_acceleration.x = accel[0]
        msg.linear_acceleration.y = accel[1]
        msg.linear_acceleration.z = accel[2]

        msg.angular_velocity.x = gyro[0]
        msg.angular_velocity.y = gyro[1]
        msg.angular_velocity.z = gyro[2]

        # This IMU can't tell absolute orientation. -1 here is the ROS way of saying "not provided".
        msg.orientation_covariance[0] = -1.0

        self.publisher.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(ImuDriver())  # runs forever, calling loop() on the timer
