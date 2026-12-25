"""Project BNEAT: 6-DOF Monte Carlo Dispersion & 50 km Recovery Zone Verification."""
import argparse
import math
import random
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Ellipse
from sim.six_dof import SixDOFConfig, WindModel, run_six_dof


def covariance_ellipse(xs_km: np.ndarray, ys_km: np.ndarray, n_std: float = 3.0):
    mean_x, mean_y = float(np.mean(xs_km)), float(np.mean(ys_km))
    if len(xs_km) < 2:
        return mean_x, mean_y, 0.0, 0.0, 0.0
    cov = np.cov(xs_km, ys_km)
    vals, vecs = np.linalg.eigh(cov)
    order = vals.argsort()[::-1]
    vals, vecs = vals[order], vecs[:, order]
    angle = math.degrees(math.atan2(vecs[1, 0], vecs[0, 0]))
    width, height = 2.0 * n_std * np.sqrt(np.maximum(vals, 1e-9))
    return mean_x, mean_y, width, height, angle


def run_monte_carlo(n_runs: int = 100, seed: int = 2026, plot_path: str = "bneat_monte_carlo.png") -> dict:
    if n_runs < 1:
        raise ValueError(f"n_runs must be >= 1, got {n_runs}")

    rng = random.Random(seed)
    results = []

    for _ in range(n_runs):
        wind = WindModel(
            surface_speed_mps=max(0.5, rng.gauss(5.0, 2.5)),
            surface_dir_deg=rng.gauss(270.0, 25.0) % 360.0,
            jet_speed_mps=max(5.0, rng.gauss(26.0, 8.0)),
            jet_dir_deg=rng.gauss(265.0, 20.0) % 360.0,
            jet_alt_m=rng.gauss(12000.0, 1200.0),
        )
        cfg = SixDOFConfig(
            s1_thrust_n=3050.0 * rng.gauss(1.0, 0.035),
            s2_thrust_n=1850.0 * rng.gauss(1.0, 0.035),
            coast_before_s2_s=max(2.5, rng.gauss(4.5, 0.3)),
            launch_elev_deg=min(89.5, max(83.0, rng.gauss(87.0, 0.8))),
            launch_azim_deg=(90.0 + rng.gauss(0.0, 6.0)) % 360.0,
            cd_scale=rng.gauss(1.0, 0.07),
            static_margin_cal=max(1.5, rng.gauss(2.2, 0.15)),
            wind=wind,
        )
        results.append(run_six_dof(cfg))

    apogees_km = np.array([r.apogee_m / 1000.0 for r in results])
    easts_km = np.array([r.landing_east_m / 1000.0 for r in results])
    norths_km = np.array([r.landing_north_m / 1000.0 for r in results])
    ranges_km = np.array([r.landing_range_m / 1000.0 for r in results])
    tilts_deg = np.array([r.s2_ign_tilt_deg for r in results])
    machs = np.array([r.max_mach for r in results])
    flutters = np.array([r.min_flutter_margin for r in results])

    ok_apogee = apogees_km >= 30.0
    ok_zone = ranges_km <= 50.0
    ok_flutter = flutters >= 1.25
    ok_tilt = tilts_deg < 20.0
    ok_s2 = np.array([r.s2_ignited for r in results], dtype=bool)
    ok_all = ok_apogee & ok_zone & ok_flutter & ok_tilt & ok_s2

    pct_over_30km = 100.0 * float(np.mean(ok_apogee))
    pct_in_50km = 100.0 * float(np.mean(ok_zone))
    pct_flutter_ok = 100.0 * float(np.mean(ok_flutter))
    pct_tilt_ok = 100.0 * float(np.mean(ok_tilt))
    pct_s2_ok = 100.0 * float(np.mean(ok_s2))
    pct_all_passed = 100.0 * float(np.mean(ok_all))

    summary = {
        "n_runs": n_runs,
        "apogee_mean_km": float(np.mean(apogees_km)),
        "apogee_std_km": float(np.std(apogees_km)),
        "apogee_min_km": float(np.min(apogees_km)),
        "apogee_max_km": float(np.max(apogees_km)),
        "pct_over_30km": pct_over_30km,
        "range_mean_km": float(np.mean(ranges_km)),
        "range_p95_km": float(np.percentile(ranges_km, 95)),
        "range_max_km": float(np.max(ranges_km)),
        "pct_in_50km": pct_in_50km,
        "s2_ignition_rate_pct": pct_s2_ok,
        "pct_tilt_ok": pct_tilt_ok,
        "max_tilt_deg": float(np.max(tilts_deg)),
        "mach_mean": float(np.mean(machs)),
        "min_flutter_margin": float(np.min(flutters)),
        "pct_flutter_ok": pct_flutter_ok,
        "pct_all_criteria_passed": pct_all_passed,
    }

    plt.style.use("dark_background")
    fig, axes = plt.subplots(2, 2, figsize=(13, 9.5), dpi=160)
    fig.patch.set_facecolor("#0B101B")
    for ax in axes.flat:
        ax.set_facecolor("#121928")
        ax.grid(color="#243047", linestyle="--", linewidth=0.6, alpha=0.7)

    # Panel 1: Landing Dispersion Footprint vs 50 km Isolated Zone
    ax0 = axes[0, 0]
    ax0.add_patch(Circle((0, 0), 50.0, fill=False, edgecolor="#22C55E", linestyle="--", linewidth=1.8, label="50 km Isolated Zone"))
    ax0.scatter(easts_km, norths_km, c=apogees_km, cmap="plasma", s=26, alpha=0.85, edgecolors="none", zorder=4)
    mx, my, w3, h3, ang = covariance_ellipse(easts_km, norths_km, n_std=3.0)
    if w3 > 0.0 and h3 > 0.0:
        ax0.add_patch(Ellipse((mx, my), w3, h3, angle=ang, fill=False, edgecolor="#38BDF8", linewidth=1.8, label="3-Sigma Ellipse"))
    ax0.scatter([0], [0], marker="^", color="#FACC15", s=90, zorder=5, label="Launch Pad")
    ax0.set_xlim(-55, 55)
    ax0.set_ylim(-55, 55)
    ax0.set_aspect("equal")
    ax0.set_title("Landing Dispersion vs. 50 km Recovery Zone", color="#F8FAFC", fontsize=11, fontweight="bold")
    ax0.set_xlabel("East (km)")
    ax0.set_ylabel("North (km)")
    ax0.legend(loc="upper left", fontsize=8, frameon=True, facecolor="#0B101B")

    # Panel 2: Apogee Distribution vs 30 km Target
    ax1 = axes[0, 1]
    ax1.hist(apogees_km, bins=18, color="#38BDF8", edgecolor="#0B101B", alpha=0.85)
    ax1.axvline(30.0, color="#EF4444", linestyle="--", linewidth=2.0, label="30 km Target")
    ax1.axvline(summary["apogee_mean_km"], color="#FACC15", linewidth=1.8, label=f"Mean: {summary['apogee_mean_km']:.1f} km")
    ax1.set_title("Apogee Distribution (ASL)", color="#F8FAFC", fontsize=11, fontweight="bold")
    ax1.set_xlabel("Apogee Altitude (km)")
    ax1.set_ylabel("Flights")
    ax1.legend(fontsize=8.5, frameon=True, facecolor="#0B101B")

    # Panel 3: Stage-2 Ignition Tilt vs 20 deg Lockout
    ax2 = axes[1, 0]
    ax2.hist(tilts_deg, bins=16, color="#A855F7", edgecolor="#0B101B", alpha=0.85)
    ax2.axvline(20.0, color="#EF4444", linestyle="--", linewidth=2.0, label="20° FSW Tilt Lockout")
    ax2.set_title("Stage-2 Ignition Tilt Angle", color="#F8FAFC", fontsize=11, fontweight="bold")
    ax2.set_xlabel("Tilt from Vertical (deg)")
    ax2.set_ylabel("Flights")
    ax2.legend(fontsize=8.5, frameon=True, facecolor="#0B101B")

    # Panel 4: Downrange Distance vs Apogee
    ax3 = axes[1, 1]
    sc = ax3.scatter(ranges_km, apogees_km, c=machs, cmap="viridis", s=30, alpha=0.9)
    ax3.axhline(30.0, color="#EF4444", linestyle="--", linewidth=1.5, label="30 km Apogee Goal")
    ax3.axvline(50.0, color="#22C55E", linestyle="--", linewidth=1.5, label="50 km Zone Limit")
    cb = fig.colorbar(sc, ax=ax3, pad=0.02)
    cb.set_label("Max Mach", color="#E2E8F0", fontsize=9)
    ax3.set_title("Recovery Range vs. Apogee (Colored by Max Mach)", color="#F8FAFC", fontsize=11, fontweight="bold")
    ax3.set_xlabel("Landing Distance from Pad (km)")
    ax3.set_ylabel("Apogee Altitude (km)")
    ax3.legend(loc="lower right", fontsize=8, frameon=True, facecolor="#0B101B")

    fig.suptitle(
        f"PROJECT BNEAT — {n_runs}-Run 6-DOF Monte Carlo | "
        f"≥30 km: {pct_over_30km:.0f}% | ≤50 km: {pct_in_50km:.0f}% | "
        f"Flutter ≥1.25x: {pct_flutter_ok:.0f}% ({summary['min_flutter_margin']:.2f}x) | "
        f"All Pass: {pct_all_passed:.0f}%",
        color="#F8FAFC", fontsize=11.5, fontweight="bold", y=0.98
    )
    plt.tight_layout(rect=[0, 0, 1, 0.95])
    out_p = Path(plot_path)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_p, facecolor=fig.get_facecolor())
    plt.close(fig)

    print("=== PROJECT BNEAT 6-DOF MONTE CARLO SUMMARY ===")
    for k, v in summary.items():
        print(f"  {k:24s}: {v:.2f}" if isinstance(v, float) else f"  {k:24s}: {v}")
    print(f"Saved dispersion plot to: {out_p.resolve()}")
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=int, default=100)
    parser.add_argument("--plot", type=str, default="bneat_monte_carlo.png")
    args = parser.parse_args()
    run_monte_carlo(n_runs=args.runs, plot_path=args.plot)
