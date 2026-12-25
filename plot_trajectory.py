from trajectory import linear_trajectory, cubic_trajectory
import matplotlib.pyplot as plt

fig, ax = plt.subplots(3, 1, figsize=(8,9))

t_l, theta_l, omega_l, alpha_l = linear_trajectory(30, 90, 3, 301)
t_c, theta_c, omega_c, alpha_c = cubic_trajectory(30, 90, 3, 301)

ax[0].plot(t_l, theta_l, color = 'blue', label = "linear")
ax[0].plot(t_c, theta_c, color = 'red', label = "cubic")
ax[0].set_title("Joint Angle")
ax[0].set_xlabel("Time (s)")
ax[0].set_ylabel("Angle (deg)")
ax[0].grid(True)
ax[0].legend()

ax[1].plot(t_l, omega_l, color = 'blue', label = "linear")
ax[1].plot(t_c, omega_c, color = 'red', label = "cubic")
ax[1].set_title("Angular Velocity")
ax[1].set_xlabel("Time (s)")
ax[1].set_ylabel("Velocity (deg/s)")
ax[1].grid(True)
ax[1].legend()

ax[2].plot(t_l, alpha_l, color = 'blue', label = "linear")
ax[2].plot(t_c, alpha_c, color = 'red', label = "cubic")
ax[2].set_title("Angular Acceleration")
ax[2].set_xlabel("Time (s)")
ax[2].set_ylabel("Acceleration (deg/s²)")
ax[2].grid(True)
ax[2].legend()

plt.tight_layout()
plt.savefig(
    "results/trajectory_comparison.png",
    dpi=300,
    bbox_inches='tight'
)
plt.show()