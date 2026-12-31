from myRobot import myRobot
import math
import time

sampling_period = 0.02

# Create robot object
robot = myRobot(sampling_period)

# Initial orientation: 30 degrees
theta_0 = 30.0 * math.pi / 180.0

# Initialize robot
robot.initialize(theta_0)

# Duration for each motion
motion_time = 2.0

# --------------------------------------------------
# Move Forward
# --------------------------------------------------
start_time = time.time()
while (time.time() - start_time) < motion_time:
    robot.get_readings_update()
    robot.move_forward(0.2, robot.orientation)

# --------------------------------------------------
# Move Right
# --------------------------------------------------
start_time = time.time()
while (time.time() - start_time) < motion_time:
    robot.get_readings_update()
    robot.move_right(0.2, robot.orientation)

# --------------------------------------------------
# Move Backward
# --------------------------------------------------
start_time = time.time()
while (time.time() - start_time) < motion_time:
    robot.get_readings_update()
    robot.move_backward(0.2, robot.orientation)

# --------------------------------------------------
# Move Left
# --------------------------------------------------
start_time = time.time()
while (time.time() - start_time) < motion_time:
    robot.get_readings_update()
    robot.move_left(0.2, robot.orientation)

# --------------------------------------------------
# Rotate Counter-Clockwise
# --------------------------------------------------
start_time = time.time()
while (time.time() - start_time) < motion_time:
    robot.get_readings_update()
    robot.rotate_CCW(2.0, robot.orientation)

# --------------------------------------------------
# Rotate Clockwise
# --------------------------------------------------
start_time = time.time()
while (time.time() - start_time) < motion_time:
    robot.get_readings_update()
    robot.rotate_CW(2.0, robot.orientation)

# Stop robot
robot.stop()

print("Demo completed successfully.")

# Close robot connection
robot.close()