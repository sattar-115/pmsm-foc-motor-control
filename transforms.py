import numpy as np
import matplotlib.pyplot as plt

def clarke_transform(ia, ib, ic):
    # Amplitude-invariant Clarke transform
    i_alpha = ia
    i_beta = (1.0 / np.sqrt(3.0)) * ia + (2.0 / np.sqrt(3.0)) * ib
    return i_alpha, i_beta

# Generate 3-phase balanced sinusoidal currents
theta = np.linspace(0, 2 * np.pi, 500)
ia = np.cos(theta)
ib = np.cos(theta - 2 * np.pi / 3)
ic = np.cos(theta + 2 * np.pi / 3)

# Apply transform
i_alpha, i_beta = clarke_transform(ia, ib, ic)

# Plot the resulting circle
plt.plot(i_alpha, i_beta)
plt.title("Clarke Transform: Alpha-Beta Currents")
plt.xlabel("i_alpha")
plt.ylabel("i_beta")
plt.axis('equal')
plt.grid(True)
plt.show()


def park_transform(i_alpha, i_beta, theta_e):
    sin_th = np.sin(theta_e)
    cos_th = np.cos(theta_e)
    id =  i_alpha * cos_th + i_beta * sin_th
    iq = -i_alpha * sin_th + i_beta * cos_th
    return id, iq

theta_e = np.linspace(0, 4 * np.pi, 500)
ia = np.cos(theta_e)
ib = np.cos(theta_e - 2 * np.pi / 3)
ic = np.cos(theta_e + 2 * np.pi / 3)

i_alpha, i_beta = clarke_transform(ia, ib, ic)
id, iq = park_transform(i_alpha, i_beta, theta_e)

plt.figure()
plt.plot(id, label='id')
plt.plot(iq, label='iq')
plt.legend()
plt.grid(True)
plt.show()


import numpy as np

def clarke(ia, ib, ic):
    
    i_alpha = ia
    i_beta = (1.0 / np.sqrt(3.0)) * (ia + 2.0 * ib)
    return i_alpha, i_beta

def park(i_alpha, i_beta, theta):
    i_d = i_alpha * np.cos(theta) + i_beta * np.sin(theta)
    i_q = -i_alpha * np.sin(theta) + i_beta * np.cos(theta)
    return i_d, i_q

def inv_park(v_d, v_q, theta):
    v_alpha = v_d * np.cos(theta) - v_q * np.sin(theta)
    v_beta  = v_d * np.sin(theta) + v_q * np.cos(theta)
    return v_alpha, v_beta



# Test values
ia, ib, ic = 1.0, -0.5, -0.5
theta = 0.0

# Run transforms
i_alpha, i_beta = clarke(ia, ib, ic)
i_d, i_q = park(i_alpha, i_beta, theta)

# Print what you get
print(f"Alpha, Beta: {i_alpha:.2f}, {i_beta:.2f}")
print(f"d, q: {i_d:.2f}, {i_q:.2f}")