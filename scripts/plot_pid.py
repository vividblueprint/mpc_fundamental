import numpy as np
import matplotlib.pyplot as plt

data = np.loadtxt(
    "/tmp/pid_result.csv",
    delimiter=",",
    skiprows=1,
)

t, p, v, u = data.T

fig, ax = plt.subplots(3, 1, sharex=True)

ax[0].plot(t, p, label="Position")
ax[0].axhline(5, linestyle="--", label="Target")
ax[0].legend()

ax[1].plot(t, v, label="Velocity")
ax[1].legend()

ax[2].plot(t, u, label="Control input")
ax[2].legend()

ax[2].set_xlabel("Time (s)")

for a in ax:
    a.grid(True)

plt.tight_layout()
plt.show()