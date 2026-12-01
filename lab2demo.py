import os
import sys
from math import cos, exp, pi, sin, sqrt
from numpy import array, dot

# Add current directory to Python path
sys.path.append(os.path.dirname(os.path.abspath(__file__)))

# Handle varying import structures gracefully
try:
    from Robot3WD import Robot
except ModuleNotFoundError:
    try:
        from Robot3WD.Robot3WD import Robot
    except ModuleNotFoundError:
        # Fallback if Robot base class is in a local module named 'robot'
        from robot import Robot


class myRobot(Robot):

    def __init__(self, sampling_period):
        Robot.__init__(self, sampling_period)

    def inverse_kinematics(self, p_dot, theta):
        """Calculates wheel angular velocities from robot velocity vector p_dot

        and current orientation theta.
        """
        L = self._L
        wheel_radius = self._wheel_radius

        # Define M(theta)^(-1) matrix as per Equation 2.1 / 2.2
        M_inv = (
            1.0
            / wheel_radius
            * array([
                [
                    sin(theta),
                    -cos(theta),
                    -L,
                ],
                [
                    cos(pi / 6.0 + theta),
                    sin(pi / 6.0 + theta),
                    -L,
                ],
                [
                    -cos(pi / 6.0 - theta),
                    sin(pi / 6.0 - theta),
                    -L,
                ],
            ])
        )

        # Calculate wheel angular velocities phi_dot = M_inv * p_dot
        wheel_angular_velocities = dot(M_inv, p_dot)

        return wheel_angular_velocities

    # --- Motion Methods ---

    def move_forward(self, v, theta):
        """Move forward (positive y0 direction) with velocity v."""
        p_dot = [0.0, v, 0.0]
        w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(w)

    def move_backward(self, v, theta):
        """Move backward (negative y0 direction) with velocity v."""
        p_dot = [0.0, -v, 0.0]
        w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(w)

    def move_left(self, v, theta):
        """Move left (negative x0 direction) with velocity v."""
        p_dot = [-v, 0.0, 0.0]
        w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(w)

    def move_right(self, v, theta):
        """Move right (positive x0 direction) with velocity v."""
        p_dot = [v, 0.0, 0.0]
        w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(w)

    def rotate_CCW(self, w_speed, theta):
        """Rotate counter-clockwise (positive theta_dot) with angular velocity w_speed."""
        p_dot = [0.0, 0.0, w_speed]
        w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(w)

    def rotate_CW(self, w_speed, theta):
        """Rotate clockwise (negative theta_dot) with angular velocity w_speed."""
        p_dot = [0.0, 0.0, -w_speed]
        w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(w)

