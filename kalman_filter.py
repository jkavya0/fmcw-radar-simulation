"""Kalman filter that follows the range and velocity of one target."""

import numpy as np


class KalmanFilter:
    def __init__(self, first_measurement, dt, range_std, velocity_std, accel_std):
        self.x = np.array(first_measurement, dtype=float)   # range and velocity

        # Uncertainty of the radar measurement
        self.R = np.diag([range_std**2, velocity_std**2])
        # Uncertainty of the current estimate, at the start as large as the measurement's
        self.P = self.R.copy()

        # Between two frames the target moves on with its current velocity.
        self.F = np.array([[1, dt],
                           [0, 1]])
        # The target can also accelerate a little, which the model does not know.
        effect = np.array([dt**2 / 2, dt])
        self.Q = np.outer(effect, effect) * accel_std**2

    def predict(self):
        """Estimates where the target is in the next frame."""
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, measurement):
        """Corrects the prediction with the new measurement."""
        # The gain is close to 1 when the prediction is uncertain and close to 0
        # when the measurement is uncertain.
        K = self.P @ np.linalg.inv(self.P + self.R)
        self.x = self.x + K @ (measurement - self.x)
        self.P = (np.eye(2) - K) @ self.P
