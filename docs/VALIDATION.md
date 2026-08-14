# Validation Ledger: FluxDrive-FOC

| Engineering Invariant / Claim | Method | Verification Evidence | Status |
| :--- | :--- | :--- | :---: |
| **Clarke Power Invariance** | `tests/test_transforms.py` | $i_\alpha^2 + i_\beta^2 == \frac{2}{3}(i_a^2 + i_b^2 + i_c^2)$ | `VERIFIED` |
| **Park Orthogonal Inversion** | `tests/test_transforms.py` | Residual error $< 1.0\times 10^{-7}$ | `VERIFIED` |
| **Anti-Windup Clamping** | `tests/test_pi_controllers.py` | Integrator bounded under rail saturation | `VERIFIED` |
| **SVPWM Linear Hexagon Bounds** | `tests/test_svpwm_invariants.py` | $d_a, d_b, d_c \in [0.0, 1.0]$ across full voltage plane | `VERIFIED` |
| **Speed Settling Time $< 50\text{ ms}$** | `scripts/benchmark.py` | Measured $t_s = 0.0450\text{ s}$ | `VERIFIED` |
| **Execution Throughput $> 20\text{ kHz}$** | `scripts/benchmark.py` | Measured throughput = $50,915\text{ Hz}$ | `VERIFIED` |
| **Static Memory $< 10\text{ KB}$** | `docs/EMBEDDED_DEPLOYMENT.md` | Theoretical static budget = $4.2\text{ KB}$ | `THEORETICAL_ESTIMATE` |
