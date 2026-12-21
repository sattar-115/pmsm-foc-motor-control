import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp

motor_params = {'Rs': 0.5, 'Ld': 0.0008, 'Lq': 0.0008, 'lambd': 0.05, 'p': 4, 'J': 0.001}
params = (motor_params['Rs'], motor_params['Ld'], motor_params['Lq'], 
          motor_params['lambd'], motor_params['p'], motor_params['J'])

def motor_dynamics(t, state, vd, vq, params):
    id, iq, omega_m = state
    Rs, Ld, Lq, lambd, p, J = params
    did_dt = (vd - Rs * id + p * omega_m * Lq * iq) / Ld
    diq_dt = (vq - Rs * iq - p * omega_m * (Ld * id + lambd)) / Lq
    Te = 1.5 * p * (lambd * iq + (Ld - Lq) * id * iq)
    domega_m_dt = (Te - 0.01 * omega_m) / J
    return [did_dt, diq_dt, domega_m_dt]

t_span = (0, 0.5)
t_eval = np.linspace(0, 0.5, 1000)
sol = solve_ivp(lambda t, y: motor_dynamics(t, y, 0.0, 12.0, params), t_span, [0, 0, 0], t_eval=t_eval, max_step=1e-4)

plt.plot(sol.t, sol.y[2])
plt.xlabel('Time (s)')
plt.ylabel('Speed (rad/s)')
plt.title('PMSM Open-Loop Speed')
plt.grid(True)
plt.show()