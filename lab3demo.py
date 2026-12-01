
import os
import sys
from math import atan2, cos, pi, sin, sqrt
from time import time
import numpy as np
from numpy import array
from numpy.linalg import norm

# Ensure current directory is included in Python path
sys.path.append(os.path.dirname(os.path.abspath(__file__)))


# --------------------------------------------------
# Embedded PID Controller Class
# --------------------------------------------------
class PIDControllers(object):
    def __init__(self, Kp, Ki, Kd, Ts):
        self.Kp = array(Kp)
        self.Ki = array(Ki)
        self.Kd = array(Kd)
        self.Ts = Ts
        self.integral = array([0.0, 0.0, 0.0])
        self.prev_error = array([0.0, 0.0, 0.0])

    def control(self, error):
        """Computes velocity vector pd_dot using PID control on pose error."""
        # Wrap angular error to [-pi, pi]
        error[2] = atan2(sin(error[2]), cos(error[2]))
        
        self.integral += error * self.Ts
        derivative = (error - self.prev_error) / self.Ts
        self.prev_error = error.copy()
        
        return (self.Kp * error) + (self.Ki * self.integral) + (self.Kd * derivative)


# Import custom robot base class
from myRobot import *

# --------------------------------------------------
# Demo 3.2 Parameters
# --------------------------------------------------
T_s = 0.02
T_f = 30.0

# Initial pose p0 = [0.05, -0.1, pi/6]^T
x_0 = 0.05
y_0 = -0.1
theta_0 = pi / 6.0

# Final pose pf = [0.7, 1.0, pi/2]^T
x_f = 0.7
y_f = 1.0
theta_f = pi / 2.0

p_0 = array([x_0, y_0, theta_0]).T
p_f = array([x_f, y_f, theta_f]).T

# Stopping criterion
epsilon = sqrt(2.0 * (0.5 / 100.0)**2 + (1.0 * pi / 180.0)**2)
print("epsilon =", epsilon)

# Demo 3.2 PID Controller gains
Kp = array([5.0, 10.0, 5.0]).T
Ki = array([10.0, 20.0, 10.0]).T
Kd = array([0.01, 0.01, 0.01]).T

pid = PIDControllers(Kp, Ki, Kd, T_s)

# Initialize robot
robot = myRobot(T_s)
robot.initialize(theta_0)

goal_reached = False
current_time = 0.0

p = p_0.copy()
error = p_f - p
error[2] = atan2(sin(error[2]), cos(error[2]))
error_norm = norm(error)

# Open data file
f = open("pose.csv", "w")
start_time = time()

# --------------------------------------------------
# Control Loop with Simple Sensor Fusion
# --------------------------------------------------
while (not goal_reached) and (current_time < T_f):
    robot.get_readings_update()

    # Write pose data to file
    f.write(
        "%10.3e %10.3e %10.3e %10.3e %10.3e\n"
        % (current_time, p[0], p[1], p[2], error_norm)
    )

    # Get current heading angle theta
    theta = p[2]

    # Forward Kinematics
    if hasattr(robot, "get_wheel_angular_velocities"):
        wheel_velocities = robot.get_wheel_angular_velocities()
        p_dot = robot.forward_kinematics(wheel_velocities, theta)
    else:
        p_dot = robot.forward_kinematics(theta)

    # Pose tracking error (accounting for angular wraparound)
    error = p_f - p
    error[2] = atan2(sin(error[2]), cos(error[2]))

    # PID Control law
    pd_dot = pid.control(error)

    # Inverse Kinematics
    w = robot.inverse_kinematics(pd_dot, theta)
    if hasattr(robot, "motor_limit"):
        w = robot.motor_limit(w)

    # Command motors
    robot.set_angular_velocities(w)

    # Odometry update (Eq. 3.4)
    p = p + p_dot * T_s

    # --------------------------------------------------
    # Simple Sensor Fusion Modification:
    # Replace calculated theta with IMU measurement
    # --------------------------------------------------
    if hasattr(robot, "orientation"):
        p[2] = robot.orientation

    # Check stopping criterion
    error = p_f - p
    error[2] = atan2(sin(error[2]), cos(error[2]))
    error_norm = norm(error)
    goal_reached = error_norm <= epsilon

    # Time update
    current_time = time() - start_time

f.close()

# Shutdown
robot.stop()
if hasattr(robot, "close"):
    robot.close()

print("Elapsed time =", time() - start_time)
if goal_reached:
    print("Goal is reached, error norm is", error_norm)
else:
    print("Failed to reach goal, error norm is", error_norm)
