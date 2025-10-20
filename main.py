import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from math import atan2

# My implementation of Extended Kalman Filter
from EKF import ExtendedKalmanFilter


# Helper constants
PI = np.pi
KPH_TO_MPS = 1000.0 / 3600.0  # Conversion factor from kilometers per hour to meters per second
DEG_TO_RAD = PI / 180.0        # Conversion factor from degrees to radians
RAD_TO_DEG = 180.0 / PI        # Conversion factor from radians to degrees

# Global configuration settings

# Simulation parameters
START_TIME = 0.0    #[S]
TOTAL_TIME = 100.0  #[S]
TIME_STEP = 0.010   #[S]
TOTAL_STEPS = int((TOTAL_TIME - START_TIME) / TIME_STEP)

# Linear motion
FIRST_PHASE_END = 30.0  #[S]
FIRST_PHASE_VELOCITY = 30.0 * KPH_TO_MPS #[M/S]

# Circular motion
SECOND_PHASE_END = 90.0 #[S]
SECOND_PHASE_RADIUS = 500.0  #[M]
SECOND_PHASE_ANGLE_SEED = - FIRST_PHASE_VELOCITY / SECOND_PHASE_RADIUS #[RAD/S]

# Final acceleration phase
THIRD_PHASE_END = TOTAL_TIME  #[S]
THIRD_PHASE_START_VELOCITY = FIRST_PHASE_VELOCITY #[M/S]
THIRD_PHASE_ANGLE_SEED = 0.0 #[RAD/S]
THIRD_PHASE_END_VELOCITY = 100.0 * KPH_TO_MPS #[M/S]
THIRD_PHASE_ACCELERATION = (THIRD_PHASE_END_VELOCITY - THIRD_PHASE_START_VELOCITY) / (THIRD_PHASE_END - SECOND_PHASE_END) #[M/S^2]

# Object initial conditions
OBJECT_POSITION_X = 500.0  #[M]
OBJECT_POSITION_Y = 300.0  #[M]
OBJECT_HEADING_ANGLE = atan2(OBJECT_POSITION_Y, OBJECT_POSITION_X) + (180.0 - 120.0) * DEG_TO_RAD #[RAD]

# Radar parameters
RADAR_POSITION_X = 0.0  #[M]
RADAR_POSITION_Y = 0.0  #[M]
DISTANCE_NOISE_STDDEV = 2.0  #[M]
ANGLE_NOISE_STDDEV = 3.0 * DEG_TO_RAD  #[RAD]
MEASUREMENT_INTERVAL = 0.060  #[S]


# EKF settings
INIT_N = 2 #First N measurements will be used in initialisation

# State covariance - tuning parameters
SC_0_0 = 0.00001 #Position X
SC_1_1 = 0.00001 #Position Y
SC_2_2 = 0.0002 #Velocity
SC_3_3 = 0.0002 #Acceleration
SC_4_4 = 0.01 #Heading angle
SC_5_5 = 0.002 #Angular velocity

# Process noise covariance - tuning parameters
PNC_0_0 = 0.01 #Position X
PNC_1_1 = 0.01 #Position Y
PNC_2_2 = 0.0002 #Velocity
PNC_3_3 = 0.001 #Acceleration
PNC_4_4 = 0.000000001 #Heading angle
PNC_5_5 = 0.00000002 #Angular velocity


class MovingObject:
    def __init__(self, pos_x, pos_y, velocity, acceleration, heading_angle, angular_velocity):
        self.pos_x = pos_x
        self.pos_y = pos_y
        self.velocity = velocity
        self.acceleration = acceleration
        self.heading_angle = heading_angle
        self.angular_velocity = angular_velocity

    def update(self, time):
        # Due to numerical integration, small errors will accumulate over time
        # Error can be observed especially during circular motion,
        # trajectory will not be a perfect circle, however I decided to keep it simple for this task
        self.pos_x += self.velocity * np.cos(self.heading_angle) * time
        self.pos_y += self.velocity * np.sin(self.heading_angle) * time
        self.velocity += self.acceleration * time
        self.heading_angle += self.angular_velocity * time

    def set_velocity(self, velocity):
        self.velocity = velocity

    def set_acceleration(self, acceleration):
        self.acceleration = acceleration

    def set_angular_velocity(self, angular_velocity):
        self.angular_velocity = angular_velocity

    def get_position(self):
        return self.pos_x, self.pos_y
    
    def get_velocity(self):
        return self.velocity

    def get_acceleration(self):
        return self.acceleration

    def get_heading(self):
        return self.heading_angle

    def get_angular_velocity(self):
        return self.angular_velocity

class Radar:
    def __init__(self, pos_x, pos_y, distance_noise_stddev, angle_noise_stddev):
        self.pos_x = pos_x
        self.pos_y = pos_y
        self.distance_noise_stddev = distance_noise_stddev
        self.angle_noise_stddev = angle_noise_stddev

    def measure(self, moving_object):
        obj_x, obj_y = moving_object.get_position()
        delta_x = obj_x - self.pos_x
        delta_y = obj_y - self.pos_y
        distance = np.sqrt(delta_x**2 + delta_y**2)
        angle = atan2(delta_y, delta_x)

        # Add noise
        noisy_distance = distance + np.random.normal(0, self.distance_noise_stddev)
        noisy_angle = angle + np.random.normal(0, self.angle_noise_stddev)

        return noisy_distance, noisy_angle
    
def Simulation():
    curr_step = 0
    moving_object = MovingObject(OBJECT_POSITION_X,
                                OBJECT_POSITION_Y,
                                FIRST_PHASE_VELOCITY, 
                                0.0,
                                OBJECT_HEADING_ANGLE,
                                0.0)
    radar = Radar(RADAR_POSITION_X,
                  RADAR_POSITION_Y,
                  DISTANCE_NOISE_STDDEV,
                  ANGLE_NOISE_STDDEV)
    object_positions = np.zeros((TOTAL_STEPS, 7))
    radar_measurements = np.zeros((int(TOTAL_TIME / MEASUREMENT_INTERVAL) + 1, 3))
    radar_converted_measurements = np.zeros((int(TOTAL_TIME / MEASUREMENT_INTERVAL) + 1, 3))

    while (curr_step < TOTAL_STEPS):
        curr_time = START_TIME + curr_step * TIME_STEP
        object_positions[curr_step] = [curr_time,
                                       moving_object.get_position()[0],
                                       moving_object.get_position()[1],
                                       moving_object.get_velocity(),
                                       moving_object.get_acceleration(),
                                       moving_object.get_heading(),
                                       moving_object.get_angular_velocity()]
        if (curr_time <= FIRST_PHASE_END):
            # First phase: linear motion
            moving_object.set_velocity(FIRST_PHASE_VELOCITY)
            moving_object.set_acceleration(0.0)
            moving_object.set_angular_velocity(0.0)
        elif (curr_time <= SECOND_PHASE_END):
            # Second phase: circular motion
            moving_object.set_velocity(FIRST_PHASE_VELOCITY)
            moving_object.set_acceleration(0.0)
            moving_object.set_angular_velocity(SECOND_PHASE_ANGLE_SEED)
        elif (curr_time <= THIRD_PHASE_END):
            # Third phase: acceleration
            moving_object.set_acceleration(THIRD_PHASE_ACCELERATION)
            moving_object.set_angular_velocity(THIRD_PHASE_ANGLE_SEED)
        
        # Update object position
        moving_object.update(TIME_STEP)

        # Measure with radar at intervals
        if (curr_step % int((MEASUREMENT_INTERVAL / TIME_STEP)) == 0):
            radar_measurement_index = int(curr_step / int((MEASUREMENT_INTERVAL / TIME_STEP)))
            distance, angle = radar.measure(moving_object)
            radar_measurements[radar_measurement_index] = [curr_time,distance, angle]
            radar_converted_measurements[radar_measurement_index] = [
                curr_time,
                distance * np.cos(angle),
                distance * np.sin(angle)
            ]
        curr_step += 1
    return object_positions, radar_measurements, radar_converted_measurements
    
if (__name__ == "__main__"):

    # Run simulation and overwrite data in CSV files
    # object_positions, radar_measurements, radar_converted_measurements = Simulation()
    # np.savetxt("SimData/object_positions.csv", object_positions, delimiter=",")
    # np.savetxt("SimData/radar_measurements.csv", radar_measurements, delimiter=",")
    # np.savetxt("SimData/radar_converted_measurements.csv", radar_converted_measurements, delimiter=",")

    object_positions = np.genfromtxt("SimData/object_positions.csv", delimiter=",")
    radar_measurements = np.genfromtxt("SimData/radar_measurements.csv", delimiter=",")
    radar_converted_measurements = np.genfromtxt("SimData/radar_converted_measurements.csv", delimiter=",")

    # EKF initialisation based on INIT_N first measurements
    x = np.average(radar_converted_measurements[0:INIT_N, 1])
    y = np.average(radar_converted_measurements[0:INIT_N, 2])
    vx,c = np.polyfit(radar_converted_measurements[0:INIT_N, 0], radar_converted_measurements[0:INIT_N, 1], 1)
    vy,c = np.polyfit(radar_converted_measurements[0:INIT_N, 0], radar_converted_measurements[0:INIT_N, 2], 1)
    alpha = atan2(vy, vx) #we wont use vy and vx as they include too much noise
    #assume below initial values are 0 and let EKF estimate them
    v = 0.0
    a = 0.0
    omega = 0.0

    # Create Extended Kalman Filter instance @TODO - initialize using values obtained from simulated measurements, not real data
    initial_state = np.array([x, y, v, a, alpha, omega])
    initial_covariance = np.zeros((6,6))
    initial_covariance[0,0] = SC_0_0
    initial_covariance[1,1] = SC_1_1
    initial_covariance[2,2] = SC_2_2
    initial_covariance[3,3] = SC_3_3
    initial_covariance[4,4] = SC_4_4
    initial_covariance[5,5] = SC_5_5

    process_noise_cov = np.zeros((6,6))
    process_noise_cov[0,0] = PNC_0_0
    process_noise_cov[1,1] = PNC_1_1
    process_noise_cov[2,2] = PNC_2_2
    process_noise_cov[3,3] = PNC_3_3
    process_noise_cov[4,4] = PNC_4_4
    process_noise_cov[5,5] = PNC_5_5

    R = np.array([[DISTANCE_NOISE_STDDEV**2, 0],
                  [0, ANGLE_NOISE_STDDEV**2]])
    ekf = ExtendedKalmanFilter(initial_state, initial_covariance, process_noise_cov)

    estimated_states = np.zeros((radar_measurements.shape[0] - INIT_N, 7))
    estimated_states[0][1:7] = initial_state
    for i in range(1, radar_measurements.shape[0] - INIT_N):
        z = radar_measurements[i + INIT_N,1:]
        ekf.predict(MEASUREMENT_INTERVAL)
        ekf.update(z, R)
        estimated_state = ekf.get_state()
        estimated_states[i][0] = radar_measurements[i + INIT_N][0]
        estimated_states[i][1:7] = estimated_state
    np.savetxt("SimData/estimated_states.csv", estimated_states, delimiter=",")


    # Plot results
    plt.plot(radar_converted_measurements[:,1], radar_converted_measurements[:,2], 'o', label="Radar Measurements", markersize=0.5, color='orange')
    plt.plot(estimated_states[:,1], estimated_states[:, 2], 'o', label="Estimated Position", markersize=1, color='red')
    plt.plot(object_positions[:,1], object_positions[:,2], '--', label="True Position", markersize=0.1, alpha=0.7, color='blue')

    plt.xlim(0, 1000)
    plt.ylim(0, 1200)
    plt.xlabel("X Position [m]")
    plt.ylabel("Y Position [m]")
    plt.title("Object True Position and Radar Measurements")
    plt.legend()
    plt.savefig("BadCase/Plots/tracking_results.png", dpi=600)
    plt.show()