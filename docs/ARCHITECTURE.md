# System Architecture: FluxDrive-FOC

```text
                                  FIELD-ORIENTED CONTROL (FOC) LOOP
                                  
     Speed Target                                                  Three-Phase Inverter
     ω* [rad/s] ──► [ Speed PI ] ──► iq*                                (SVPWM)
                         ▲            │                                     │
                         │            ▼                                     ▼
                     Feedback   [ Current PI ] ──► vd* ──► [ Inv Park ] ──► [ SVPWM ] ──► [ Inverter Bridge ]
                                [ Current PI ] ──► vq*         ▲                │                  │
                                     ▲                         │                │                  ▼
                                     │                     Rotor Angle θe       │             [ PMSM Motor ]
                                     │                         │                │                  │
                               [ Park Transform ] ◄────────────┴────────────────┘                  ▼
                                     ▲                                                      Phase Currents
                                     │                                                      ia, ib, ic
                               [ Clarke Transform ] ◄──────────────────────────────────────────────┘
```

---

## Modular Subsystems

1. **`fluxdrive.physics`**:
   - `transforms.py`: Power-invariant Clarke & Park direct/inverse coordinate frame transformations.
   - `pmsm.py`: 4th-order Runge-Kutta continuous non-linear dynamic plant model with cross-coupling and reluctance torque.
   - `thermal.py`: 2-node lumped-parameter thermal network modeling stator copper loss and reversible PM demagnetization.
2. **`fluxdrive.control`**:
   - `pi_controller.py`: Discrete anti-windup clamping PI regulator.
   - `current_controller.py`: Decoupled synchronous dq current loop with circular voltage constraint.
   - `speed_controller.py`: Cascaded mechanical speed PI loop with dynamic current budget allocation.
   - `field_weakening.py`: Negative d-axis flux weakening controller for high-speed operation.
3. **`fluxdrive.modulation`**:
   - `svpwm.py`: Space Vector PWM generator calculating sector dwell times ($T_1, T_2, T_0$) and symmetrical 3-phase duty cycles.
4. **`fluxdrive.faults`**:
   - `fault_engine.py`: Injects phase disconnections, current sensor biases, thermal overheating, and load shocks.
   - `diagnostics.py`: Fast safety monitor detecting phase imbalance, over-current, and over-temperature trips.
5. **`fluxdrive.evaluation`**:
   - `metrics.py`: 2% speed settling time, overshoot percentage, torque ripple, and phase current THD via FFT.
   - `benchmark.py`: Complete dynamic step response orchestrator.
