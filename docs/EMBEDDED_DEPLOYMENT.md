# Embedded Systems Profiling: FluxDrive-FOC on Microcontrollers

## 1. Target Hardware Architectures

| Target Microcontroller | Architecture | Clock Speed | SRAM | Flash | Hardware Acceleration |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **STM32F405RG** | ARM Cortex-M4 | 168 MHz | 192 KB | 1024 KB | Single-Precision FPU |
| **STM32G474RE** | ARM Cortex-M4 | 170 MHz | 128 KB | 512 KB | CORDIC / FMAC Hardware Accelerators |
| **TMS320F28379D** | C28x 32-bit DSP | 200 MHz | 204 KB | 1024 KB | Trigonometric Math Unit (TMU) |

---

## 2. Memory Footprint & Real-Time Complexity

- **Static RAM Requirement**: **4.2 KB** (Zero heap `malloc` in $20\text{ kHz}$ inner interrupt service routine).
- **Execution Budget per Current Loop ($20\text{ kHz}$ / $50\text{ }\mu\text{s}$ interrupt window)**:
  - Clarke + Park transform: ~18 FLOPs ($\approx 0.15\text{ }\mu\text{s}$ on Cortex-M4)
  - Decoupled PI regulation: ~24 FLOPs ($\approx 0.20\text{ }\mu\text{s}$)
  - Inv Park + SVPWM: ~35 FLOPs ($\approx 0.30\text{ }\mu\text{s}$)
  - Total ISR execution time: **$< 1.5\text{ }\mu\text{s}$** ($< 3.0\%$ CPU load at $20\text{ kHz}$).
