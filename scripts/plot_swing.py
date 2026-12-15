import numpy as np
import matplotlib.pyplot as plt

data = np.loadtxt(
    "/tmp/swing.csv",
    delimiter=",",
    skiprows=1
)

plt.plot(data[:, 1], data[:, 3])
plt.xlabel("Forward position (m)")
plt.ylabel("Foot clearance (m)")
plt.title("Quadruped swing trajectory")
plt.axis("equal")
plt.grid()
plt.show()