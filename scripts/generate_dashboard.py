"""Engineering dashboard and figure generator for FluxDrive-FOC."""

from __future__ import annotations

import sys
from pathlib import Path

import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from fluxdrive.evaluation.benchmark import run_foc_benchmark


def main() -> None:
    metrics, telem = run_foc_benchmark(duration_s=0.5, speed_target_rad_s=150.0, load_step_torque_nm=4.0)

    t = telem["timestamps"]
    fig, axs = plt.subplots(2, 2, figsize=(12, 8), dpi=150)
    plt.subplots_adjust(hspace=0.3, wspace=0.25)

    # 1. Rotor Speed Response
    ax1 = axs[0, 0]
    ax1.plot(t, telem["omega_m"], label="Measured Speed $\\omega_m$", color="#1f77b4", linewidth=1.5)
    ax1.axhline(150.0, color="#d62728", linestyle="--", label="Target $\\omega^* = 150$ rad/s")
    ax1.set_title(
        f"PMSM Rotor Speed Step Response (Settling: {metrics.speed_settling_time_s * 1000:.1f}ms)",
        fontsize=11,
        fontweight="bold",
    )
    ax1.set_xlabel("Time [s]")
    ax1.set_ylabel("Speed [rad/s]")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="lower right")

    # 2. Synchronous dq Currents
    ax2 = axs[0, 1]
    ax2.plot(t, telem["i_q"], label="Torque Current $i_q$", color="#2ca02c", linewidth=1.2)
    ax2.plot(t, telem["i_d"], label="Flux Current $i_d$", color="#ff7f0e", linewidth=1.2)
    ax2.set_title("Synchronous Rotating Frame Currents ($i_d, i_q$)", fontsize=11, fontweight="bold")
    ax2.set_xlabel("Time [s]")
    ax2.set_ylabel("Current [A]")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="upper right")

    # 3. Electromagnetic Torque vs Load
    ax3 = axs[1, 0]
    ax3.plot(t, telem["torque_e"], label="Electromagnetic Torque $\\tau_e$", color="#9467bd", linewidth=1.2)
    ax3.axvline(0.25, color="#7f7f7f", linestyle=":", label="Load Step $\\tau_L = 4$ Nm")
    ax3.set_title(
        f"Electromagnetic Torque Dynamic Response (Ripple: {metrics.torque_ripple_pct:.1f}%)",
        fontsize=11,
        fontweight="bold",
    )
    ax3.set_xlabel("Time [s]")
    ax3.set_ylabel("Torque [N*m]")
    ax3.grid(True, linestyle=":", alpha=0.6)
    ax3.legend(loc="upper right")

    # 4. Instantaneous Stator Phase Current Waveform
    ax4 = axs[1, 1]
    zoom_mask = (t >= 0.35) & (t <= 0.38)
    ax4.plot(t[zoom_mask], telem["i_phase_a"][zoom_mask], label="Phase A Current $i_a$", color="#e377c2", linewidth=1.5)
    ax4.set_title(
        f"Steady-State Phase Current Waveform (THD: {metrics.current_thd_pct:.2f}%)", fontsize=11, fontweight="bold"
    )
    ax4.set_xlabel("Time [s]")
    ax4.set_ylabel("Phase Current [A]")
    ax4.grid(True, linestyle=":", alpha=0.6)
    ax4.legend(loc="upper right")

    out_dir = Path(__file__).resolve().parent.parent / "results" / "figures"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_png = out_dir / "foc_dashboard.png"
    plt.savefig(out_png, bbox_inches="tight")
    plt.close()
    print(f"[+] Saved dashboard to: {out_png}")


if __name__ == "__main__":
    main()
