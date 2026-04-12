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
LINEAR_MOTION_END = TOTAL_TIME  #[S]
LINEAR_MOTION_VELOCITY_X = 10.0 / TOTAL_TIME #[M/S]
LINEAR_MOTION_VELOCITY_Y = -10.0 / TOTAL_TIME #[M/S]
LINEAR_MOTION_VELOCITY_Z = 0.0 #[M/S]

# # Circular motion
# TOTAL_TIME = 90.0 #[S]
# SECOND_PHASE_RADIUS = 500.0  #[M]
# SECOND_PHASE_ANGLE_SEED = - FIRST_PHASE_VELOCITY / SECOND_PHASE_RADIUS #[RAD/S]


# Object initial conditions
OBJECT_POSITION_X = 0.0  #[M]
OBJECT_POSITION_Y = 10.0  #[M]
OBJECT_POSITION_Z = 2.0  #[M]

SENSOR_MEASUREMENT_INTERVAL = 0.1  #[S]

# Sensor 1 parameters
SENSOR_1_POSITION_X = 0.0  #[M]
SENSOR_1_POSITION_Y = 0.0  #[M]
SENSOR_1_POSITION_Z = 2.0  #[M]
SENSOR_1_DISTANCE_NOISE_STDDEV = 0.05  #[M]
SENSOR_1_ANGLE_NOISE_STDDEV = 3.0 * DEG_TO_RAD  #[RAD]
SENSOR_1_MEASUREMENT_INTERVAL = SENSOR_MEASUREMENT_INTERVAL

# Sensor 2 parameters
SENSOR_2_POSITION_X = 0.0  #[M]
SENSOR_2_POSITION_Y = 3.0  #[M]
SENSOR_2_POSITION_Z = 2.0  #[M]
SENSOR_2_DISTANCE_NOISE_STDDEV = 0.05  #[M]
SENSOR_2_ANGLE_NOISE_STDDEV = 3.0 * DEG_TO_RAD  #[RAD]
SENSOR_2_MEASUREMENT_INTERVAL = SENSOR_MEASUREMENT_INTERVAL


# EKF settings
INIT_N = 2 #First N measurements will be used in initialisation

# State covariance - tuning parameters
SC_0_0 = 0.00001 #Position X
SC_1_1 = 0.00001 #Position Y
SC_2_2 = 0.001 #Position Z
SC_3_3 = 0.0002 #Velocity X
SC_4_4 = 0.0002 #Velocity Y
SC_5_5 = 0.02 #Velocity Z

# Process noise covariance - tuning parameters
PNC_0_0 = 0.00001 #Position X
PNC_1_1 = 0.00001 #Position Y
PNC_2_2 = 0.00002 #Position Z
PNC_3_3 = 0.0002 #Velocity X
PNC_4_4 = 0.01 #Velocity Y
PNC_5_5 = 0.002 #Velocity Z


class MovingObject:
    def __init__(self, pos_x, pos_y, pos_z, velocity_x, velocity_y, velocity_z):
        self.pos_x = pos_x
        self.pos_y = pos_y
        self.pos_z = pos_z
        self.velocity_x = velocity_x
        self.velocity_y = velocity_y
        self.velocity_z = velocity_z

    def update(self, time):
        # Due to a numerical integration, small errors will accumulate over time
        self.pos_x += self.velocity_x * time
        self.pos_y += self.velocity_y * time
        self.pos_z += self.velocity_z * time
        self.velocity_x += 0.0 # Assuming constant velocity, as we don't have any input here
        self.velocity_y += 0.0 # Assuming constant velocity, as we don't have any
        self.velocity_z += 0.0 # Assuming constant velocity, as we don't have any input here

    def set_velocity(self, velocity_x, velocity_y, velocity_z):
        self.velocity_x = velocity_x
        self.velocity_y = velocity_y
        self.velocity_z = velocity_z


    def get_position(self):
        return self.pos_x, self.pos_y, self.pos_z
    
    def get_velocity(self):
        return self.velocity_x, self.velocity_y, self.velocity_z

class Sensor:
    def __init__(self, pos_x, pos_y, pos_z, distance_noise_stddev, angle_noise_stddev):
        self.pos_x = pos_x
        self.pos_y = pos_y
        self.pos_z = pos_z #Assuming 0
        self.distance_noise_stddev = distance_noise_stddev
        self.angle_noise_stddev = angle_noise_stddev
        self.covariance_matrix = np.array([[distance_noise_stddev**2, 0],
                                       [0, angle_noise_stddev**2]])

    def measure(self, moving_object):
        obj_x, obj_y, obj_z = moving_object.get_position()
        delta_x = obj_x - self.pos_x
        delta_y = obj_y - self.pos_y
        delta_z = obj_z - self.pos_z
        distance = np.sqrt(delta_x**2 + delta_y**2 + delta_z**2)
        angle = atan2(delta_y, delta_x)

        # Add noise
        noisy_distance = distance + np.random.normal(0, self.distance_noise_stddev)
        noisy_angle = angle + np.random.normal(0, self.angle_noise_stddev)

        return noisy_distance, noisy_angle

    def getPosition(self):
        return self.pos_x, self.pos_y, self.pos_z
    
    def getMeasurementCovariance(self):
        return self.covariance_matrix

def Simulation():
    curr_step = 0
    moving_object = MovingObject(OBJECT_POSITION_X,
                                OBJECT_POSITION_Y,
                                OBJECT_POSITION_Z,
                                0,
                                0,
                                0)
    sensor_1 = Sensor(SENSOR_1_POSITION_X,
                    SENSOR_1_POSITION_Y,
                    SENSOR_1_POSITION_Z,
                    SENSOR_1_DISTANCE_NOISE_STDDEV,
                    SENSOR_1_ANGLE_NOISE_STDDEV)
    sensor_2 = Sensor(SENSOR_2_POSITION_X,
                    SENSOR_2_POSITION_Y,
                    SENSOR_2_POSITION_Z,
                    SENSOR_2_DISTANCE_NOISE_STDDEV,
                    SENSOR_2_ANGLE_NOISE_STDDEV)
    object_positions = np.zeros((TOTAL_STEPS, 7))
    SENSOR_1_measurements = np.zeros((int(TOTAL_TIME / SENSOR_1_MEASUREMENT_INTERVAL) + 1, 3))
    SENSOR_2_measurements = np.zeros((int(TOTAL_TIME / SENSOR_2_MEASUREMENT_INTERVAL) + 1, 3))

    while (curr_step < TOTAL_STEPS):
        curr_time = START_TIME + curr_step * TIME_STEP
        object_positions[curr_step] = [curr_time,
                                       moving_object.get_position()[0],
                                       moving_object.get_position()[1],
                                       moving_object.get_position()[2],
                                       moving_object.get_velocity()[0],
                                       moving_object.get_velocity()[1],
                                       moving_object.get_velocity()[2]]
        
        # Currently we have only linear motion, however,
        # whole simulation can be divided into multiple phases with different motion types.
        moving_object.set_velocity(LINEAR_MOTION_VELOCITY_X,
                                   LINEAR_MOTION_VELOCITY_Y,
                                   LINEAR_MOTION_VELOCITY_Z)
        
        # Update object position
        moving_object.update(TIME_STEP)

        # Measure with sensors at intervals
        if (curr_step % int((SENSOR_1_MEASUREMENT_INTERVAL / TIME_STEP)) == 0):
            SENSOR_1_measurement_index = int(curr_step / int((SENSOR_1_MEASUREMENT_INTERVAL / TIME_STEP)))
            distance, angle = sensor_1.measure(moving_object)
            SENSOR_1_measurements[SENSOR_1_measurement_index] = [curr_time,distance, angle]
        if (curr_step % int((SENSOR_2_MEASUREMENT_INTERVAL / TIME_STEP)) == 0):
            SENSOR_2_measurement_index = int(curr_step / int((SENSOR_2_MEASUREMENT_INTERVAL / TIME_STEP)))
            distance, angle = sensor_2.measure(moving_object)
            SENSOR_2_measurements[SENSOR_2_measurement_index] = [curr_time,distance, angle]
        curr_step += 1
    return object_positions, SENSOR_1_measurements, SENSOR_2_measurements

def readFromSimulationCSV():
    object_positions = np.genfromtxt("SimData/TwoRadars/object_positions.csv", delimiter=",")
    SENSOR_1_measurements = np.genfromtxt("SimData/TwoRadars/SENSOR_1_measurements.csv", delimiter=",")
    SENSOR_2_measurements = np.genfromtxt("SimData/TwoRadars/SENSOR_2_measurements.csv", delimiter=",")
    return object_positions, SENSOR_1_measurements, SENSOR_2_measurements

def readFromSingleLineCSV():
    object_position = np.zeros((2, 7))
    object_position[0, 1:7] = np.array([1.2, 1.2, 1.0, 0, 0, 0]) #based on measurement scenario
    object_position[1, 1:7] = np.array([1.2, 1.2, 1.0, 0, 0, 0]) #based on measurement scenario
    SENSOR_1_measurements = np.zeros((500, 3))
    SENSOR_2_measurements = np.zeros((500, 3))
    for i in range(500):
        SENSOR_1_measurements[i][0] = i * SENSOR_1_MEASUREMENT_INTERVAL  
        SENSOR_2_measurements[i][0] = i * SENSOR_2_MEASUREMENT_INTERVAL
    SENSOR_1_measurements[:,1] = np.genfromtxt("SimData/POSITIONING_31_PW/POSITIONING_31_PW/1m/DIST_B1_44_17_37_45.csv", delimiter=",", max_rows=500)
    SENSOR_2_measurements[:,1] = np.genfromtxt("SimData/POSITIONING_31_PW/POSITIONING_31_PW/1m/DIST_B2_44_17_37_45.csv", delimiter=",", max_rows=500)
    SENSOR_1_measurements[:,2] = np.genfromtxt("SimData/POSITIONING_31_PW/POSITIONING_31_PW/1m/AOA_B1_44_17_37_45.csv", delimiter=",", max_rows=500)
    SENSOR_2_measurements[:,2] = np.genfromtxt("SimData/POSITIONING_31_PW/POSITIONING_31_PW/1m/AOA_B2_44_17_37_45.csv", delimiter=",", max_rows=500)

    SENSOR_1_measurements[:,2] *= -1
    SENSOR_1_measurements[:,2] += 45.0
    SENSOR_1_measurements[:,2] *= DEG_TO_RAD

    SENSOR_2_measurements[:,2] *= -1
    SENSOR_2_measurements[:,2] += -45.0
    SENSOR_2_measurements[:,2] *= DEG_TO_RAD
     
    SENSOR_1_measurements[:, 1] -= 0.3 #bias in the input data
    SENSOR_2_measurements[:, 1] -= 0.3 #bias in the input data

    # print("Standard deviation of SENSOR 1 distance measurements: ", np.std(SENSOR_1_measurements[:,1] - np.sqrt((object_position[0] - SENSOR_1_POSITION_X)**2 + (object_position[1] - SENSOR_1_POSITION_Y)**2 + (object_position[2] - SENSOR_1_POSITION_Z)**2)))
    return object_position, SENSOR_1_measurements, SENSOR_2_measurements


if (__name__ == "__main__"):

    # Run simulation and overwrite data in CSV files
    # object_positions, SENSOR_1_measurements, SENSOR_2_measurements = Simulation()
    # np.savetxt("SimData/3D/object_positions.csv", object_positions, delimiter=",")
    # np.savetxt("SimData/3D/SENSOR_1_measurements.csv", SENSOR_1_measurements, delimiter=",")
    # np.savetxt("SimData/3D/SENSOR_2_measurements.csv", SENSOR_2_measurements, delimiter=",")

    object_positions, SENSOR_1_measurements, SENSOR_2_measurements = readFromSingleLineCSV()
    


    sensor_1 = Sensor(SENSOR_1_POSITION_X,
                    SENSOR_1_POSITION_Y,
                    SENSOR_1_POSITION_Z,
                    SENSOR_1_DISTANCE_NOISE_STDDEV,
                    SENSOR_1_ANGLE_NOISE_STDDEV)
    sensor_2 = Sensor(SENSOR_2_POSITION_X,
                    SENSOR_2_POSITION_Y,
                    SENSOR_2_POSITION_Z,
                    SENSOR_2_DISTANCE_NOISE_STDDEV,
                    SENSOR_2_ANGLE_NOISE_STDDEV)

    # # EKF initialisation based on INIT_N first measurements
    # x = np.average(RADAR_1_converted_measurements[0:INIT_N, 1])
    # y = np.average(RADAR_1_converted_measurements[0:INIT_N, 2])
    # vx,c = np.polyfit(RADAR_1_converted_measurements[0:INIT_N, 0], RADAR_1_converted_measurements[0:INIT_N, 1], 1)
    # vy,c = np.polyfit(RADAR_1_converted_measurements[0:INIT_N, 0], RADAR_1_converted_measurements[0:INIT_N, 2], 1)
    # alpha = atan2(vy, vx) #we wont use vy and vx as they include too much noise
    # #assume below initial values are 0 and let EKF estimate them
    # v = 0.0
    # a = 0.0
    # omega = 0.0

    # EKF initialisation based on real position to simnplify tuning process
    x = object_positions[0,1]
    y = object_positions[0,2]
    z = object_positions[0,3]
    vx = object_positions[0,4]
    vy = object_positions[0,5]
    vz = object_positions[0,6]

    # # Create Extended Kalman Filter instance
    initial_state = np.array([x, y, z, vx, vy, vz])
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

    ekf = ExtendedKalmanFilter(initial_state, initial_covariance, process_noise_cov)

    estimated_states = np.zeros((SENSOR_1_measurements.shape[0] - INIT_N, 7))
    estimated_states[0][1:7] = initial_state
    for i in range(1, SENSOR_1_measurements.shape[0] - INIT_N):
        r_1 = SENSOR_1_measurements[i + INIT_N,1]
        alpha_1 = SENSOR_1_measurements[i + INIT_N,2]
        R_1 = sensor_1.getMeasurementCovariance()
        S1_position = sensor_1.getPosition()

        r_2 = SENSOR_2_measurements[i + INIT_N,1]
        alpha_2 = SENSOR_2_measurements[i + INIT_N,2]
        R_2 = sensor_2.getMeasurementCovariance()
        S2_position = sensor_2.getPosition()
        
        ekf.predict(SENSOR_1_MEASUREMENT_INTERVAL)
        ekf.update(r_1, alpha_1, R_1, S1_position)
        ekf.update(r_2, alpha_2, R_2, S2_position)
        estimated_state = ekf.get_state()
        estimated_states[i][0] = SENSOR_1_measurements[i + INIT_N][0]
        estimated_states[i][1:7] = estimated_state
    np.savetxt("SimData/3D/estimated_states.csv", estimated_states, delimiter=",")

    # Plot results

    ax = plt.figure().add_subplot(projection='3d')
    # plt.plot(RADAR_1_POSITION_X, RADAR_1_POSITION_Y, 'o', label="Sensor 1 Position", markersize=10, color='orange')
    # plt.plot(RADAR_2_POSITION_X, RADAR_2_POSITION_Y, 'o', label="Sensor 2 Position", markersize=10, color='green')
    # plt.plot(RADAR_1_converted_measurements[:,1], RADAR_1_converted_measurements[:,2], 'o', label="Radar_1 Measurements", markersize=0.5, color='orange')
    # plt.plot(RADAR_2_converted_measurements[:,1], RADAR_2_converted_measurements[:,2], 'o', label="Radar_2 Measurements", markersize=0.5, color='green')
    ax.plot(estimated_states[:,1], estimated_states[:, 2], estimated_states[:,3], 'o', label="Estimated Position", markersize=1, color='red')
    ax.plot(object_positions[:,1], object_positions[:,2], object_positions[:,3], '--', label="True Position", markersize=0.1, alpha=0.7, color='blue')
    ax.plot(sensor_1.getPosition()[0], sensor_1.getPosition()[1], sensor_1.getPosition()[2], 'o', label="Sensor 1 Position", markersize=10, color='orange')
    ax.plot(sensor_2.getPosition()[0], sensor_2.getPosition()[1], sensor_2.getPosition()[2], 'o', label="Sensor 2 Position", markersize=10, color='green')

    # plt.xlim(-50, 1050)
    # plt.ylim(-50, 1200)
    ax.set_zlim(0, 3)
    ax.set_xlabel("X Position [m]")
    ax.set_ylabel("Y Position [m]")
    ax.set_zlabel("Z Position [m]")
    ax.set_title("Object True Position and Sensor Measurements")
    ax.legend()
    # ax.savefig("Plots/TwoRadars/tracking_results.png", dpi=600)
    plt.show()