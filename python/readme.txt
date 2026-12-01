imu_driver: reads the IMU and publishes it
motor_driver: gets drive commands (/cmd_vel) from the team's navigation code running on the Jetson, and tells the RoboClaw how fast to spin each wheel. The motor driver also reads the wheel encoders and publishes how far each wheel has turned. (set to work without encoders right now)
wheel_odometry: takes those wheel turns and calculates the cart's position (x, y and which way it's facing). (needs encoders, so it does nothing right now)

Setup:
1. Put the 3 .py files in your ROS package's Python folder.
2. Add these lines to console_scripts in setup.py (PACKAGE_NAME = your package's name):
       'imu_driver = PACKAGE_NAME.imu_driver:main',
       'motor_driver = PACKAGE_NAME.motor_driver:main',
       'wheel_odometry = PACKAGE_NAME.wheel_odometry:main',
3. colcon build, then: ros2 run PACKAGE_NAME imu_driver (same for the other two)

They run on fake data by default. For real hardware, add: --ros-args -p mock:=false
