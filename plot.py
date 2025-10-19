import matplotlib
import matplotlib.pyplot as plt
import numpy as np

object_positions = np.genfromtxt("SimData/object_positions.csv", delimiter=",")
radar_measurements = np.genfromtxt("SimData/radar_measurements.csv", delimiter=",")
radar_converted_measurements = np.genfromtxt("SimData/radar_converted_measurements.csv", delimiter=",")
estimated_states = np.genfromtxt("SimData/estimated_states.csv", delimiter=",")

# Plot results
plt.plot(radar_converted_measurements[:,1], radar_converted_measurements[:,2], 'o', label="Radar Measurements", markersize=0.5, color='orange')
plt.plot(estimated_states[:,1], estimated_states[:, 2], 'o', label="Estimated Position", markersize=1, color='red')
plt.plot(object_positions[:,1], object_positions[:,2], '--', label="True Position", markersize=0.1, alpha=0.7, color='blue')


# draw circle for second phase to show error in simulated trajectory
# circle = plt.Circle((495.795 + 500.0, 550), SECOND_PHASE_RADIUS, color='r', fill=False, linestyle='--', label="Circular Path")
# plt.gca().add_artist(circle)
plt.xlim(0, 1000)
plt.ylim(0, 1200)
plt.xlabel("X Position [m]")
plt.ylabel("Y Position [m]")
plt.title("Object True Position and Radar Measurements")
plt.legend()
# plt.savefig("Plots/tracking_results.png", dpi=600)
plt.show()
