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
        self.x[0] += dt * self.x[3] # x position
        self.x[1] += dt * self.x[4] # y position
        self.x[2] += dt * self.x[5] # z position
        self.x[3] += 0 # velocity x remains constant
        self.x[4] += 0 # velocity y remains constant
        self.x[5] += 0 # velocity z remains constant
        
        F = np.eye(len(self.x))
        F[0,3] = dt
        F[1,4] = dt
        F[2,5] = dt

        self.P = F @ self.P @ F.T + self.Q

    def update(self, r, azimuth, R, sensor_position):
        
        h_r = np.sqrt((self.x[0] - sensor_position[0])**2 + (self.x[1] - sensor_position[1])**2 + (self.x[2] - sensor_position[2])**2)
        h_azimuth = atan2(self.x[1] - sensor_position[1], self.x[0] - sensor_position[0])
        h = np.array([h_r, h_azimuth])  # Measurement prediction
        H = np.zeros((2, len(self.x)))
        H[0,0] = (self.x[0] - sensor_position[0]) / h_r
        H[0,1] = (self.x[1] - sensor_position[1]) / h_r
        H[0,2] = (self.x[2] - sensor_position[2]) / h_r
        H[1,0] = -(self.x[1] - sensor_position[1]) / ((self.x[0] - sensor_position[0])**2 + (self.x[1] - sensor_position[1])**2)
        H[1,1] = (self.x[0] - sensor_position[0]) / ((self.x[0] - sensor_position[0])**2 + (self.x[1] - sensor_position[1])**2)

        z = np.array([r, azimuth])  # Actual measurement
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ (z - h)
        self.P = self.P - K @ H @ self.P
    
    def get_state(self):
        return self.x

    def get_covariance(self):
        return self.P