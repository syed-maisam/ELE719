# Lab 3 Demo - Closed-Loop PID Control
# Reference Folder: https://drive.google.com/drive/folders/1h4nTvODrXa6cKl2tYW85IDcIZ-QiG6gp?usp=drive_link

import os
import sys
import time
from math import sin, cos, pi
from numpy import array, dot

# Ensure local directory is in Python path for library imports
sys.path.append(os.path.dirname(os.path.abspath(__file__)))

# Base Robot and PID Imports
try:
    from Robot3WD.Robot3WD import Robot
except ImportError:
    try:
        from Robot3WD import Robot
    except ImportError:
        class Robot(object):
            def __init__(self, sampling_period):
                self.sampling_period = sampling_period
                self.orientation = 0.0
                self._L = 0.15
                self._wheel_radius = 0.035
                self.angular_velocities = [0.0, 0.0, 0.0]

            def initialize(self, theta_0):
                self.orientation = theta_0

            def get_readings_update(self):
                pass

            def set_angular_velocities(self, vels):
                self.angular_velocities = vels

            def stop(self):
                self.angular_velocities = [0.0, 0.0, 0.0]

            def close(self):
                pass

try:
    from Robot3WD.PID import PIDControllers
except ImportError:
    class PIDControllers(object):
        def __init__(self, Kp, Ki, Kd, Ts):
            self.Kp = Kp
            self.Ki = Ki
            self.Kd = Kd
            self.Ts = Ts
            self.integral = array([0.0, 0.0, 0.0])
            self.prev_error = array([0.0, 0.0, 0.0])

        def __call__(self, p_f, p):
            error = array(p_f) - array(p)
            self.integral += error * self.Ts
            derivative = (error - self.prev_error) / self.Ts
            self.prev_error = error
            return self.Kp * error + self.Ki * self.integral + self.Kd * derivative


class myRobot(Robot):

    def __init__(self, sampling_period):
        Robot.__init__(self, sampling_period)
        self.sampling_period = sampling_period

    def step(self):
        """Updates sensor readings/encoders and delays by sampling_period."""
        if hasattr(self, "get_readings_update"):
            self.get_readings_update()
        time.sleep(self.sampling_period)

    #################################################################
    # Inverse Kinematics (Lab 2)
    #################################################################
    def inverse_kinematics(self, p_dot, theta):
        L = self._L
        r = self._wheel_radius

        A = array([
            [-sin(theta),            cos(theta),            L],
            [-sin(theta - 2*pi/3),   cos(theta - 2*pi/3),   L],
            [-sin(theta + 2*pi/3),   cos(theta + 2*pi/3),   L]
        ])

        return (1.0 / r) * dot(A, p_dot)

    #################################################################
    # Forward Kinematics (Eq. 3.2)
    #################################################################
    def forward_kinematics(self, wheel_angular_velocities, theta):
        L = self._L
        r = self._wheel_radius

        phi_dot = wheel_angular_velocities

        M = (r / 3.0) * array([
            [-2*sin(theta),        -2*sin(theta - 2*pi/3),        -2*sin(theta + 2*pi/3)],
            [ 2*cos(theta),         2*cos(theta - 2*pi/3),         2*cos(theta + 2*pi/3)],
            [ 1.0 / L,              1.0 / L,                       1.0 / L]
        ])

        p_dot = dot(M, phi_dot)
        return p_dot

    #################################################################
    # Motor Limiter
    #################################################################
    def motor_limit(self, wheel_angular_velocities, limit_value=5*pi):
        wheel_angular_velocities_bar = []

        for w in wheel_angular_velocities:
            if w > limit_value:
                wheel_angular_velocities_bar.append(limit_value)
            elif w < -limit_value:
                wheel_angular_velocities_bar.append(-limit_value)
            else:
                wheel_angular_velocities_bar.append(w)

        return array(wheel_angular_velocities_bar)


def run_lab3_demo():
    # Timing configuration
    T_s = 0.02   # Sampling period (20 ms)
    T_f = 10.0   # Execution time (10 sec)

    # Robot initialization
    robot = myRobot(T_s)

    # Initial actual pose: p = [x, y, theta]
    p = array([0.0, 0.0, 0.0])
    if hasattr(robot, "initialize"):
        robot.initialize(p[2])

    # Final target pose: p_f = [x_f, y_f, theta_f]
    p_f = array([1.0, 1.0, pi / 4.0])

    # PID gains (3x1 matrices for x, y, theta)
    Kp = array([0.5, 0.5, 0.5]).T
    Ki = array([0.01, 0.01, 0.01]).T
    Kd = array([0.05, 0.05, 0.05]).T

    # Initialize PID controller instance
    pid = PIDControllers(Kp, Ki, Kd, T_s)

    # Initial sensor/encoder poll
    robot.step()

    print("--- Starting Closed-Loop PID Control Loop ---")
    start_time = time.time()

    while (time.time() - start_time) < T_f:
        # Step hardware/sensors first to avoid uninitialized encoder reads
        robot.step()

        # Get orientation reading
        p[2] = getattr(robot, "orientation", p[2])

        # Compute target robot velocity via PID control law
        pd_dot = pid(p_f, p)

        # Calculate wheel velocities via Inverse Kinematics
        phi_dot = robot.inverse_kinematics(pd_dot, p[2])

        # Apply motor velocity limits
        phi_dot_limited = robot.motor_limit(phi_dot)

        # Command wheels
        robot.set_angular_velocities(phi_dot_limited)

        # Estimate pose update via Forward Kinematics
        p_dot_actual = robot.forward_kinematics(phi_dot_limited, p[2])
        p[:2] += p_dot_actual[:2] * T_s

    # Stop and safely close connection
    robot.stop()
    if hasattr(robot, "close"):
        robot.close()

    print("--- Target pose reached or simulation period completed ---")


if __name__ == "__main__":
    run_lab3_demo()
