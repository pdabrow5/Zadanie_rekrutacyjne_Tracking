import matplotlib
import matplotlib.pyplot as plt
import numpy as np

object_positions = np.genfromtxt("SimData/TwoRadars/object_positions.csv", delimiter=",")
radar_measurements = np.genfromtxt("SimData/TwoRadars/RADAR_1_measurements.csv", delimiter=",")
radar_converted_measurements = np.genfromtxt("SimData/TwoRadars/RADAR_1_converted_measurements.csv", delimiter=",")
estimated_states = np.genfromtxt("SimData/TwoRadars/estimated_states.csv", delimiter=",")

# Plot results
plt.plot(object_positions[:,1], object_positions[:,2], label="True Position", linewidth=1.5, color='blue')
plt.plot(radar_converted_measurements[:,1], radar_converted_measurements[:,2], 'o', label="Radar Measurements", markersize=1, color='orange')
plt.plot(estimated_states[:,1], estimated_states[:, 2], 'o', label="Estimated Position", markersize=1, color='red')
# draw circle for second phase to show error in simulated trajectory
# circle = plt.Circle((4.957936154681689231e+02 + 500.0, 5.500479552811154917e+02), 500.0, color='r', fill=False, linestyle='--')
# plt.gca().add_artist(circle)
plt.xlim(0, 1000)
plt.ylim(0, 1200)
plt.xlabel("X Position [m]")
plt.ylabel("Y Position [m]")
plt.title("Object True Position and Estimations")
plt.legend()
# plt.savefig("GoodCase/Plots/tracking_results.png", dpi=600)
plt.show()


fig, axs = plt.subplots(6, 1, figsize=(10, 10))
fig.subplots_adjust(hspace=0)
fig.suptitle("True vs Estimated States over Time")

axs[0].plot(object_positions[:,0], object_positions[:,1], label="True X", linewidth=1.5, color='blue')
axs[0].plot(estimated_states[:,0], estimated_states[:, 1], label="Estimated X", linewidth=1.5, color='red')
axs[0].set_ylabel("X Position [m]")
# axs[0].set_ylim(464.71, 889.14)

axs[1].plot(object_positions[:,0], object_positions[:,2], label="True Y", linewidth=1.5, color='blue')
axs[1].plot(estimated_states[:,0], estimated_states[:, 2], label="Estimated Y", linewidth=1.5, color='red')
axs[1].set_ylabel("Y Position [m]")
# axs[1].set_ylim(247.85, 1113.69)


axs[2].plot(object_positions[:,0], object_positions[:,3], label="True speed", linewidth=1.5, color='blue')
axs[2].plot(estimated_states[:,0], estimated_states[:, 3], label="Estimated speed", linewidth=1.5, color='red')
axs[2].set_ylabel("Speed [m/s]")
# axs[2].set_ylim(-29.8404, 1.4210)

axs[3].plot(object_positions[:,0], object_positions[:,4], label="True acceleration", linewidth=1.5, color='blue')
axs[3].plot(estimated_states[:,0], estimated_states[:, 4], label="Estimated aacceleration", linewidth=1.5, color='red')
axs[3].set_ylabel("Acceleration [m/s²]")
# axs[3].set_ylim(-2.3932, 0.45402)

axs[4].plot(object_positions[:,0], object_positions[:,5], label="True heading", linewidth=1.5, color='blue')
axs[4].plot(estimated_states[:,0], estimated_states[:, 5], label="Estimated heading", linewidth=1.5, color='red')
axs[4].set_ylabel("Heading [rad]")
# axs[4].set_ylim(-2.7336, -0.95764)

axs[5].plot(object_positions[:,0], object_positions[:,6], label="True angle speed", linewidth=1.5, color='blue')
axs[5].plot(estimated_states[:,0], estimated_states[:, 6], label="Estimated angle speed", linewidth=1.5, color='red')
axs[5].set_ylabel("Angular Velocity [rad/s]")
# axs[5].set_ylim(-0.201196, 0.023623)
axs[5].set_xlabel("Time [s]")
for ax in axs:
    ax.grid()

print(axs[0].get_ylim())
print(axs[1].get_ylim())
print(axs[2].get_ylim())
print(axs[3].get_ylim())
print(axs[4].get_ylim())
print(axs[5].get_ylim())
plt.savefig("Plots/TwoRadars/states_compared.png", dpi=600)
plt.show()