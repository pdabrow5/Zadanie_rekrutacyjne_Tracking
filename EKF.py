import numpy as np
from math import atan2

# Simple class implementing an Extended Kalman Filter for the given problem
#You'll find more details about eqations in @TODO - add documentation of my algorithm
class ExtendedKalmanFilter:
    def __init__(self, initial_state, initial_covariance, process_noise_cov):
        self.x = initial_state  # State vector
        self.P = initial_covariance  # State covariance matrix
        self.Q = process_noise_cov  # Process noise covariance matrix
    
    def predict(self, dt):
        self.x[0] += dt * self.x[2] * np.cos(self.x[4])                     # x position
        self.x[1] += dt * self.x[2] * np.sin(self.x[4])                     # y position
        self.x[2] += dt * self.x[3]                                         # velocity
        # self.x[3] += 0  Assuming constant acceleration, as we don't have any input here
        self.x[4] += dt * self.x[5]                                         # heading angle
        # self.x[5] += 0  Assuming constant angular velocity, no input here too
        
        F = np.eye(len(self.x))
        F[0,2] = dt * np.cos(self.x[4])
        F[0,4] = -dt * self.x[2] * np.sin(self.x[4])
        F[1,2] = dt * np.sin(self.x[4])
        F[1,4] = dt * self.x[2] * np.cos(self.x[4])
        F[2,3] = dt
        F[4,5] = dt

        self.P = F @ self.P @ F.T + self.Q

    def update(self, z, R):
        h = np.array([self.x[0], self.x[1]])
        H = np.zeros((2, len(self.x)))
        H[0,0] = 1
        H[1,1] = 1

        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ (z - h)
        self.P = self.P - K @ H @ self.P
    
    def get_state(self):
        return self.x

    def get_covariance(self):
        return self.P