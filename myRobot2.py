class myRobot(Robot):
    def __init__(self, sampling_period):
        Robot.__init__(self, sampling_period)

    def get_wheel_angular_velocities(self):
        """
        Returns the measured angular velocities of the three wheels [w1, w2, w3].
        Adjust the internal call based on your Robot3WD package API.
        """
        # Option A: If your base class uses get_wheel_speeds()
        if hasattr(self, 'get_wheel_speeds'):
            return self.get_wheel_speeds()
            
        # Option B: If speeds are stored as an internal attribute
        elif hasattr(self, '_wheel_velocities'):
            return array(self._wheel_velocities)
            
        # Option C: If derived from encoder steps (e.g., self.encoder_delta / T_s)
        elif hasattr(self, 'get_encoder_velocities'):
            return self.get_encoder_velocities()
            
        raise NotImplementedError("Check your base Robot3WD class to see how encoder velocities are exposed.")
