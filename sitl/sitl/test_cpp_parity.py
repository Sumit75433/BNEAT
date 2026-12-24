"""Project BNEAT Phase 4 — Python <-> C++20 Bit-for-Bit State-Transition Parity Test."""
from __future__ import annotations

from pathlib import Path
import subprocess
import tempfile

import pytest

from fsw.flight_computer import FlightComputer, SensorSample
from sim.atmosphere import G0, get_atmosphere
from sitl.fault_injection import get_fault_scenarios, run_closed_loop_6dof_fault

REPO_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def cpp_runner_bin(tmp_path_factory: pytest.TempPathFactory) -> Path:
    out_dir = tmp_path_factory.mktemp("bneat_cpp_parity")
    bin_path = out_dir / "parity_runner"
    cmd = [
        "g++",
        "-std=c++20",
        "-O2",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-pedantic",
        str(REPO_ROOT / "sitl" / "parity_runner.cpp"),
        "-o",
        str(bin_path),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    assert proc.returncode == 0, f"C++20 compile failed:\n{proc.stderr}"
    return bin_path


def test_pad_idle_and_false_liftoff_cpp_parity(cpp_runner_bin: Path) -> None:
    fc = FlightComputer(ground_alt_m=430.0)
    p0 = get_atmosphere(430.0).pressure_pa

    stdin_lines = []
    py_rows = []

    def push_tick(t_s: float, az: float) -> None:
        s = SensorSample(t_s=t_s, accel_z_mps2=az, pressure_pa=p0, tilt_deg=0.0)
        tlm = fc.step(s)
        stdin_lines.append(f"{t_s:.6f},{az:.9f},{p0:.6f},0.0")
        py_rows.append((int(tlm.state), int(tlm.baro_gated), int(tlm.drogue_fired), int(tlm.main_fired), tlm.alt_m))

    # PAD_IDLE under 10g, failed arm, valid arm, disarm, re-arm, false liftoff, true liftoff
    for i in range(10):
        push_tick(i * 0.01, 10.0 * G0)
    fc.arm(False); stdin_lines.append("ARM_FAIL")
    push_tick(0.10, 5.0 * G0)
    fc.arm(True); stdin_lines.append("ARM_OK")
    for i in range(4):
        push_tick(0.11 + i * 0.01, 6.0 * G0)
    push_tick(0.15, 0.0)
    for i in range(6):
        push_tick(0.16 + i * 0.01, 4.5 * G0)

    proc = subprocess.run(
        [str(cpp_runner_bin), "430.0", "500.0", "1", "0"],
        input="\n".join(stdin_lines) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    cpp_lines = [ln for ln in proc.stdout.strip().splitlines() if ln]
    assert len(cpp_lines) == len(py_rows)

    for idx, (py_row, cpp_ln) in enumerate(zip(py_rows, cpp_lines)):
        st, bg, dr, mn, alt = cpp_ln.split(",")
        assert (int(st), int(bg), int(dr), int(mn)) == py_row[:4], f"Mismatch at tick {idx}"
        assert abs(float(alt) - py_row[4]) < 1e-4


@pytest.mark.parametrize("scenario", get_fault_scenarios(), ids=lambda s: s[0])
def test_fault_scenarios_cpp_parity(cpp_runner_bin: Path, scenario) -> None:
    name, faults, cfg = scenario
    tr = run_closed_loop_6dof_fault(name, faults, cfg)

    stdin_payload = "\n".join(
        f"{s.t_s:.6f},{s.accel_z_mps2:.9f},{s.pressure_pa:.6f},{s.tilt_deg:.6f}"
        for s in tr.samples
    ) + "\n"

    proc = subprocess.run(
        [str(cpp_runner_bin), str(cfg.launch_alt_m), str(cfg.main_deploy_agl_m), "1", "1"],
        input=stdin_payload,
        capture_output=True,
        text=True,
        check=True,
    )
    cpp_lines = [ln for ln in proc.stdout.strip().splitlines() if ln]
    assert len(cpp_lines) == len(tr.samples)

    for idx, cpp_ln in enumerate(cpp_lines):
        st, bg, dr, mn, alt = cpp_ln.split(",")
        assert int(st) == tr.py_states[idx], f"[{name}] State divergence at tick {idx}: py={tr.py_states[idx]} cpp={st}"
        assert bool(int(bg)) == tr.py_baro_gated[idx], f"[{name}] baro_gated divergence at tick {idx}"
        assert bool(int(dr)) == tr.py_drogue[idx], f"[{name}] drogue divergence at tick {idx}"
        assert bool(int(mn)) == tr.py_main[idx], f"[{name}] main divergence at tick {idx}"
        assert abs(float(alt) - tr.py_alt_m[idx]) < 1e-3, f"[{name}] alt divergence at tick {idx}"
