# Week 1: PMSM Motor Model in the dq Reference Frame

## Overview
This project models a Permanent Magnet Synchronous Motor (PMSM) in the rotating $d$-$q$ reference frame and simulates its open-loop response over $0.5\text{ s}$ using Python (`scipy.integrate.solve_ivp`). Fixed $d$-axis and $q$-axis voltages ($v_d = 0.0\text{ V}$, $v_q = 12.0\text{ V}$) are applied from rest to observe the motor's speed response.

---

## Mathematical Model

### 1. dq-Axis Voltage Equations
Transforming the three-phase stator equations into the rotor-synchronized $d$-$q$ frame eliminates time-varying inductances and decouples the flux and torque components:

$$v_d = R_s i_d + L_d \frac{di_d}{dt} - p \omega_m L_q i_q$$

$$v_q = R_s i_q + L_q \frac{di_q}{dt} + p \omega_m \left( L_d i_d + \lambda_m \right)$$

Rearranging for the current derivatives used in `motor_dynamics`:

$$\frac{di_d}{dt} = \frac{1}{L_d} \left( v_d - R_s i_d + p \omega_m L_q i_q \right)$$

$$\frac{di_q}{dt} = \frac{1}{L_q} \left( v_q - R_s i_q - p \omega_m \left( L_d i_d + \lambda_m \right) \right)$$

- $v_d, v_q$: $d$-axis and $q$-axis stator voltages (V)
- $i_d, i_q$: $d$-axis and $q$-axis stator currents (A)
- $R_s$: Stator resistance ($\Omega$)
- $L_d, L_q$: $d$-axis and $q$-axis inductances (H)
- $\lambda_m$: Permanent magnet flux linkage (Wb)
- $p \cdot \omega_m$: Electrical angular velocity (rad/s), where $p$ is pole pairs and $\omega_m$ is mechanical speed (rad/s)

---

### 2. Electromagnetic Torque Equation
The total electromagnetic torque produced by the PMSM is:

$$T_e = \frac{3}{2} p \left[ \lambda_m i_q + \left( L_d - L_q \right) i_d i_q \right]$$

- The first term ($\lambda_m i_q$) is the **alignment (magnet) torque**.
- The second term ($(L_d - L_q) i_d i_q$) is the **reluctance torque** (zero here since $L_d = L_q = 0.0008\text{ H}$ for a surface-mounted PMSM).

---

### 3. Mechanical Equation
The rotor dynamics follow Newton's second law for rotation with viscous friction damping ($B = 0.01\text{ N}\cdot\text{m}\cdot\text{s/rad}$):

$$\frac{d\omega_m}{dt} = \frac{1}{J} \left( T_e - B \omega_m \right)$$

- $J$: Rotor moment of inertia ($\text{kg}\cdot\text{m}^2$)
- $B$: Viscous friction coefficient ($\text{N}\cdot\text{m}\cdot\text{s/rad}$)

---

## Motor Parameters

| Parameter | Symbol | Value | Unit |
| :--- | :---: | :---: | :---: |
| Stator resistance | $R_s$ | 0.5 | $\Omega$ |
| $d$-axis inductance | $L_d$ | 0.0008 | H |
| $q$-axis inductance | $L_q$ | 0.0008 | H |
| Permanent magnet flux linkage | $\lambda_m$ | 0.05 | Wb |
| Number of pole pairs | $p$ | 4 | — |
| Moment of inertia | $J$ | 0.001 | $\text{kg}\cdot\text{m}^2$ |
| Viscous friction | $B$ | 0.01 | $\text{N}\cdot\text{m}\cdot\text{s/rad}$ |

---

## Open-Loop Simulation Results
- **Applied voltages:** $v_d = 0.0\text{ V}$, $v_q = 12.0\text{ V}$
- **Initial state:** $[i_d, i_q, \omega_m] = [0, 0, 0]$
- **Time span:** $0$ to $0.5\text{ s}$ (max solver step `1e-4 s`, 1000 evaluation points)

Applying a constant $q$-axis voltage builds up $i_q$, producing electromagnetic torque that accelerates the rotor from zero until the back-EMF and viscous friction balance the applied voltage at steady-state speed.

![PMSM Open-Loop Speed](speed_plot.png)



---

## How to Run
1. Install dependencies:
   ```bash
   pip install numpy scipy matplotlib

   ```
2. Run the simulation script:
   ```bash
   python motor_model.py
   ```



## Week 2: Coordinate Transforms & Current Control

### Overview
In Week 2, I implemented the core coordinate transformations required for Field-Oriented Control (FOC) and built a closed-loop PI current controller in the rotating *dq* reference frame.

### Files Added
* `transforms.py` – Contains the amplitude-invariant Clarke transform (`clarke`), Park transform (`park`), and inverse Park transform (`inv_park`).
* `simulation.py` – Connects `transforms.py` with the Week 1 `motor_model.py` dynamics inside a time-stepping loop with PI current controllers and feedforward decoupling.
* `step_response.png` – Plot of the closed-loop *dq* current step response.

### Coordinate Transforms
* **Clarke Transform (`clarke`):** Converts 3-phase stationary currents ($i_a, i_b, i_c$) into 2-phase orthogonal stationary currents ($i_\alpha, i_\beta$).
* **Park Transform (`park`):** Rotates ($i_\alpha, i_\beta$) into the rotor's synchronous reference frame ($i_d, i_q$) using the electrical angle $\theta_e$, turning balanced AC waveforms into DC quantities.
* **Inverse Park Transform (`inv_park`):** Converts the controller's voltage commands ($v_d, v_q$) back into the stationary frame ($v_\alpha, v_\beta$).

### PI Current Controller & Decoupling
The *d*-axis and *q*-axis PI gains were tuned using the bandwidth (pole-placement) method with a target current-loop bandwidth of $\omega_c = 2\pi \cdot 1000\text{ rad/s}$:
* $K_{p,d} = \omega_c L_d$, $\quad K_{i,d} = \omega_c R_s$
* $K_{p,q} = \omega_c L_q$, $\quad K_{i,q} = \omega_c R_s$

Feedforward decoupling terms were added to cancel cross-coupling and back-EMF disturbances:
* $v_d = v_{d,\text{PI}} - \omega_e L_q i_q$
* $v_q = v_{q,\text{PI}} + \omega_e (L_d i_d + \lambda_m)$

### Results (`step_response.png`)
With $i_d^* = 0\text{ A}$ and a step command to $i_q^* = 5\text{ A}$ at $t = 2\text{ ms}$:
* $i_q$ responds rapidly (rising to ~4.95 A in under 1 ms with minimal overshoot) and closely tracks the 5 A reference as the motor accelerates.
* $i_d$ remains cleanly regulated at 0 A throughout the transient.

![Closed-Loop dq Current Step Response](step_response.png)
