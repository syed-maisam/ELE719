import numpy as np
from numpy import array
from numpy.linalg import norm
from math import pi, atan2
from time import time

from myRobot import myRobot

# --------------------------------------------------
# Simulation parameters
# --------------------------------------------------
T_s = 0.02
T_f = 30.0

# Reference trajectory frequency
f = 2.0 * pi / 30.0

# Initial robot pose
p_0 = array([0.05, -0.1, pi / 6.0])

# PID controller gains
Kp = array([5.0, 10.0, 5.0])
Ki = array([10.0, 20.0, 10.0])
Kd = array([0.1, 0.1, 0.1])

# PID state variables
integral_error = array([0.0, 0.0, 0.0])
previous_error = array([0.0, 0.0, 0.0])

# --------------------------------------------------
# Initialize robot
# --------------------------------------------------
robot = myRobot(T_s)
robot.initialize(p_0[2])

p = p_0.copy()
current_time = 0.0

# --------------------------------------------------
# Reference trajectory function
# --------------------------------------------------
def reference_trajectory(t):
    x_r = 0.5 * np.sin(f * t)
    y_r = 0.5 * np.sin(2.0 * f * t)
    theta_r = atan2(abs(y_r), abs(x_r))
    return array([x_r, y_r, theta_r])

# --------------------------------------------------
# Main Control Loop
# --------------------------------------------------
with open("pose.csv", "w") as file:
    start_time = time()
    p_r_previous = reference_trajectory(0.0)

    while current_time < T_f:
        # Update encoder readings from physical hardware or Webots
        robot.get_readings_update()

        # 1. Calculate reference pose & velocity
        p_r = reference_trajectory(current_time)
        pd_r = (p_r - p_r_previous) / T_s
        pd_r[2] = (((p_r[2] - p_r_previous[2] + pi) % (2.0 * pi)) - pi) / T_s
        p_r_previous = p_r.copy()

        # 2. Forward kinematics
        theta = p[2]
        wheel_velocities = robot.get_wheel_angular_velocities()
        r = robot._wheel_radius
        L = robot._L

        M = (r / 3.0) * array([
            [2.0 * np.sin(theta), 2.0 * np.cos(theta + pi / 6.0), -2.0 * np.sin(theta + pi / 3.0)],
            [-2.0 * np.cos(theta), 2.0 * np.cos(theta - pi / 3.0), 2.0 * np.cos(theta + pi / 3.0)],
            [-1.0 / L, -1.0 / L, -1.0 / L]
        ])

        p_dot = np.dot(M, wheel_velocities)

        # 3. Tracking error calculation
        error = p_r - p
        error[2] = ((error[2] + pi) % (2.0 * pi)) - pi

        # 4. PID control law
        integral_error += error * T_s
        derivative_error = (error - previous_error) / T_s

        pd_dot = (
            pd_r
            + Kp * error
            + Ki * integral_error
            + Kd * derivative_error
        )
        previous_error = error.copy()

        # 5. Inverse kinematics & motor actuation
        w = robot.inverse_kinematics(pd_dot, theta)
        w = robot.motor_limit(w, 5.0 * pi)
        robot.set_angular_velocities(w)

        # 6. Odometry update
        p += p_dot * T_s
        p[2] = ((p[2] + pi) % (2.0 * pi)) - pi

        error_norm = norm(p_r - p)

        # 7. Log results
        file.write(
            "%10.3e %10.3e %10.3e %10.3e %10.3e %10.3e %10.3e %10.3e\n"
            % (current_time, p[0], p[1], p[2], error_norm, p_r[0], p_r[1], p_r[2])
        )

        # Increment simulation discrete time step
        current_time += T_s

print("Elapsed time =", time() - start_time)
print("Final estimated pose =", p)
print("Final reference pose =", reference_trajectory(T_f))
print("Final tracking error =", error_norm)

robot.stop()
robot.close()
