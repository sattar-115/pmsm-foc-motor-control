from transforms import clarke, park, inv_park
from motor_model import motor_dynamics, params

import numpy as np
import matplotlib.pyplot as plt
from transforms import clarke, park, inv_park
from motor_model import motor_dynamics, params

# PI Controller
class PIController:
    def __init__(self, kp, ki, dt):
        self.kp = kp
        self.ki = ki
        self.dt = dt
        self.integral = 0.0

    def update(self, error):
        self.integral += error * self.dt
        return self.kp * error + self.ki * self.integral

# Extract motor parameters from Week 1 params tuple
Rs, Ld, Lq, lambd, p, J = params

# Simulation settings
dt = 1e-5       # 10 us timestep
t_end = 0.05  
t = np.arange(0, t_end, dt)


wc = 2 * np.pi * 1000
pi_d = PIController(kp=wc * Ld, ki=wc * Rs, dt=dt)
pi_q = PIController(kp=wc * Lq, ki=wc * Rs, dt=dt)

# Initial motor state: [i_d, i_q, omega_m] and angle theta_e
state = np.array([0.0, 0.0, 0.0])
theta_e = 0.0

# Arrays to save results
id_log = np.zeros_like(t)
iq_log = np.zeros_like(t)
iq_ref_log = np.zeros_like(t)

# Time-stepping loop
for k in range(len(t)):
    # Step command: id_ref = 0 A, iq_ref = 5 A starting at t = 2 ms
    id_ref = 0.0
    iq_ref = 5.0 if t[k] >= 0.002 else 0.0

    i_d, i_q, omega_m = state

    # 1. Convert current state to 3-phase (simulating phase current sensors)
    i_alpha_m, i_beta_m = inv_park(i_d, i_q, theta_e)
    ia = i_alpha_m
    ib = -0.5 * i_alpha_m + (np.sqrt(3) / 2) * i_beta_m
    ic = -0.5 * i_alpha_m - (np.sqrt(3) / 2) * i_beta_m

    # 2. Clarke & Park transforms
    i_alpha, i_beta = clarke(ia, ib, ic)
    id_meas, iq_meas = park(i_alpha, i_beta, theta_e)

    # 3. PI controllers
    vd = pi_d.update(id_ref - id_meas)
    vq = pi_q.update(iq_ref - iq_meas)

    # 4. Inverse Park
    v_alpha, v_beta = inv_park(vd, vq, theta_e)

    # 5. Step motor model forward using Week 1 motor_dynamics
    derivatives = np.array(motor_dynamics(t[k], state, vd, vq, params))
    state = state + derivatives * dt
    theta_e = theta_e + (p * omega_m) * dt

    # Save for plotting
    id_log[k] = state[0]
    iq_log[k] = state[1]
    iq_ref_log[k] = iq_ref

# Plot step response
plt.figure(figsize=(8, 5))
plt.plot(t * 1000, iq_ref_log, '--', label='iq_ref (A)')
plt.plot(t * 1000, iq_log, label='iq actual (A)')
plt.plot(t * 1000, id_log, label='id actual (A)')
plt.xlabel('Time (ms)')
plt.ylabel('Current (A)')
plt.title('Closed-Loop dq Current Step Response')
plt.legend()
plt.grid(True)
plt.savefig('step_response.png', dpi=150)
plt.show()


omega_e = p * omega_m
vd = pi_d.update(id_ref - id_meas) - omega_e * Lq * iq_meas
vq = pi_q.update(iq_ref - iq_meas) + omega_e * (Ld * id_meas + lambd)

print(f"Final iq: {iq_log[-1]:.3f} A, Final id: {id_log[-1]:.3f} A")