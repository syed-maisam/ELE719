from math import pi, sin, cos, sqrt, exp
from numpy import array, dot
try:
    from Robot3WD.Robot3WD import Robot   # real robot (BeagleBone): Robot3WD is a package
except ImportError:
    from Robot3WD import Robot            # Webots simulator on the VM: Robot3WD is a single file


class myRobot(Robot):
    def __init__(self, sampling_period):
        Robot.__init__(self, sampling_period)

    # ------------------------------------------------------------------
    # Inverse kinematics, Eq. (2.1):
    #   phi_dot = M(theta)^-1 * p_dot
    # p_dot = [x_dot, y_dot, theta_dot] (w.r.t. base frame F0)
    # returns [phi1_dot, phi2_dot, phi3_dot] = [right, left, back] in rad/s
    # ------------------------------------------------------------------
    def inverse_kinematics(self, p_dot, theta):
        L = self._L
        wheel_radius = self._wheel_radius

        M_inv = (1.0 / wheel_radius) * array([
            [ sin(theta),            -cos(theta),            -L],
            [ cos(pi / 6.0 + theta),  sin(pi / 6.0 + theta),  -L],
            [-cos(pi / 6.0 - theta),  sin(pi / 6.0 - theta),  -L]])

        wheel_angular_velocities = dot(M_inv, array(p_dot))
        return wheel_angular_velocities

    # ------------------------------------------------------------------
    # Simple motions (w.r.t. base frame F0, front of robot = +y0)
    # ------------------------------------------------------------------
    def move_forward(self, v, theta):
        p_dot = [0.0, v, 0.0]          # +y0 direction
        w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(w)

    def move_backward(self, v, theta):
        p_dot = [0.0, -v, 0.0]         # -y0 direction
        w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(w)

    def move_left(self, v, theta):
        p_dot = [-v, 0.0, 0.0]         # -x0 direction
        w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(w)

    def move_right(self, v, theta):
        p_dot = [v, 0.0, 0.0]          # +x0 direction
        w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(w)

    def rotate_CCW(self, w, theta):
        p_dot = [0.0, 0.0, w]          # positive theta_dot = counter-clockwise
        wheel_w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(wheel_w)

    def rotate_CW(self, w, theta):
        p_dot = [0.0, 0.0, -w]         # negative theta_dot = clockwise
        wheel_w = self.inverse_kinematics(p_dot, theta)
        self.set_angular_velocities(wheel_w)

