# Mathematical Model & Derivations: PMSM FOC & SVPWM

## 1. Clarke Transformation (Equal-Amplitude Power Invariant)

$$\begin{bmatrix} i_\alpha \\ i_\beta \\ i_0 \end{bmatrix} = \frac{2}{3} \begin{bmatrix} 1 & -\frac{1}{2} & -\frac{1}{2} \\ 0 & \frac{\sqrt{3}}{2} & -\frac{\sqrt{3}}{2} \\ \frac{1}{2} & \frac{1}{2} & \frac{1}{2} \end{bmatrix} \begin{bmatrix} i_a \\ i_b \\ i_c \end{bmatrix}$$

For a balanced three-phase system ($i_a + i_b + i_c = 0$), $i_0 = 0$.

---

## 2. Park Transformation (Synchronous Rotating Reference Frame)

$$\begin{bmatrix} i_d \\ i_q \end{bmatrix} = \begin{bmatrix} \cos\theta_e & \sin\theta_e \\ -\sin\theta_e & \cos\theta_e \end{bmatrix} \begin{bmatrix} i_\alpha \\ i_\beta \end{bmatrix}$$

---

## 3. PMSM Dynamic Electrical & Mechanical Equations

$$\frac{di_d}{dt} = \frac{v_d - R_s i_d + \omega_e L_q i_q}{L_d}$$
$$\frac{di_q}{dt} = \frac{v_q - R_s i_q - \omega_e L_d i_d - \omega_e \lambda_m}{L_q}$$

Electromagnetic torque generation:
$$\tau_e = \frac{3}{2} p \left[ \lambda_m i_q + (L_d - L_q) i_d i_q \right]$$

Rotor mechanical acceleration:
$$\frac{d\omega_m}{dt} = \frac{\tau_e - \tau_L - B \omega_m}{J}$$

---

## 4. Space Vector Modulation (SVPWM) Inverter Limits

The maximum fundamental phase voltage amplitude without overmodulation in the linear region:

$$V_{max} = \frac{V_{dc}}{\sqrt{3}}$$

The voltage command is constrained to the inscribed circle:
$$v_d^{*2} + v_q^{*2} \le \left(\frac{V_{dc}}{\sqrt{3}}\right)^2$$
