"""Headless full-mission MuJoCo verification: Pickup -> Anti-Swing Transit (+2.2m) -> Touchdown Auto-Unhook -> Empty Ascent."""

from __future__ import annotations

import json
import math
import pathlib
import sys
import numpy as np
import mujoco

SIM_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(SIM_DIR))

from scene_builder import build_spec
from sim_plugin import AutoHookController

SCENARIOS = [
    {"name": "S1_Nominal_30kg", "cargo_mass_kg": 30.0, "sway_mm": 0.0, "wind_n": 0.0, "hover_y_mm": 0.0, "hover_z_mm": 0.0},
    {"name": "S2_DiagonalPull_Y90_Z50_30kg", "cargo_mass_kg": 30.0, "sway_mm": 160.0, "wind_n": 2.0, "hover_y_mm": 90.0, "hover_z_mm": 50.0},
    {"name": "S3_MaxSway240_Diag_Wind_30kg", "cargo_mass_kg": 30.0, "sway_mm": 240.0, "wind_n": 6.0, "hover_y_mm": 80.0, "hover_z_mm": 40.0},
    {"name": "S4_HeavyLift_200kg_Diagonal_SouthGrid", "cargo_mass_kg": 200.0, "sway_mm": 200.0, "wind_n": 8.0, "hover_y_mm": 90.0, "hover_z_mm": 50.0},
    {"name": "S5_HighAlt_Y95_Z70_30kg", "cargo_mass_kg": 30.0, "sway_mm": 160.0, "wind_n": 2.0, "hover_y_mm": 95.0, "hover_z_mm": 70.0},
]


def run_scenario(cfg: dict) -> dict:
    spec = build_spec(cargo_mass_kg=cfg["cargo_mass_kg"])
    model = spec.compile()
    data = mujoco.MjData(model)
    ctrl = AutoHookController(model, data)
    ctrl.auto_cycle = False
    ctrl.reset_cycle(
        initial_sway_mm=cfg["sway_mm"],
        wind_force_n=cfg["wind_n"],
        hover_z_err_mm=cfg.get("hover_z_mm", 0.0),
        hover_y_err_mm=cfg.get("hover_y_mm", 0.0),
    )

    sway_after_capture_mm = None
    err_at_lock_mm = None
    max_lift_mm = 0.0
    max_flight_tilt_deg = 0.0
    max_flight_swing_deg = 0.0

    dt = model.opt.timestep
    steps = int(32.0 / dt)
    for _ in range(steps):
        ctrl.step_control()
        mujoco.mj_step(model, data)
        snap = ctrl.snapshot(cfg["cargo_mass_kg"])
        t = snap.cycle_time_s
        if 4.25 <= t <= 4.35 and sway_after_capture_mm is None:
            sway_after_capture_mm = snap.disc_sway_mm
        if 12.60 <= t <= 12.70 and err_at_lock_mm is None:
            err_at_lock_mm = snap.hook_ring_err_mm
        if 19.6 <= t <= 25.8:
            max_lift_mm = max(max_lift_mm, snap.cargo_height_mm)
            q_adr = ctrl.q_cargo
            quat = data.qpos[q_adr + 3 : q_adr + 7]
            cos_t = max(-1.0, min(1.0, 1.0 - 2.0 * (quat[1] ** 2 + quat[2] ** 2)))
            max_flight_tilt_deg = max(max_flight_tilt_deg, math.degrees(math.acos(cos_t)))
            sw_deg = math.degrees(math.hypot(float(data.qpos[ctrl.q_swing_x]), float(data.qpos[ctrl.q_swing_y])))
            max_flight_swing_deg = max(max_flight_swing_deg, sw_deg)

    final_snap = ctrl.snapshot(cfg["cargo_mass_kg"])
    cargo_final_x = float(data.qpos[ctrl.q_cargo])
    cargo_final_z_mm = float(max(0.0, data.qpos[ctrl.q_cargo + 2]) * 1000.0)
    hook_sep_mm = float(np.linalg.norm(data.site_xpos[ctrl.s_hook_bore] - data.site_xpos[ctrl.s_ring]) * 1000.0)
    empty_hook_retract_mm = float(abs(data.qpos[ctrl.q_bypass_z]) * 1000.0)

    passed = (
        (sway_after_capture_mm is not None and sway_after_capture_mm < 15.0)
        and (err_at_lock_mm is not None and err_at_lock_mm < 10.0)
        and max_lift_mm > 180.0
        and abs(cargo_final_x - 2.20) < 0.25
        and cargo_final_z_mm < 15.0
        and ctrl.unhooked
        and final_snap.jaw_open_deg > 45.0
        and hook_sep_mm > 300.0
    )
    return {
        "scenario": cfg["name"],
        "cargo_mass_kg": cfg["cargo_mass_kg"],
        "sway_after_capture_mm": round(sway_after_capture_mm or 0.0, 2),
        "err_at_lock_mm": round(err_at_lock_mm or 0.0, 2),
        "max_lift_mm": round(max_lift_mm, 1),
        "max_flight_cargo_tilt_deg": round(max_flight_tilt_deg, 2),
        "max_flight_swing_deg": round(max_flight_swing_deg, 2),
        "dropoff_x_m": round(cargo_final_x, 3),
        "dropoff_z_mm": round(cargo_final_z_mm, 1),
        "unhooked": ctrl.unhooked,
        "final_jaw_open_deg": round(final_snap.jaw_open_deg, 1),
        "hook_release_sep_mm": round(hook_sep_mm, 1),
        "empty_retract_residual_mm": round(empty_hook_retract_mm, 1),
        "passed": passed,
    }


def main() -> None:
    results = [run_scenario(cfg) for cfg in SCENARIOS]
    out_path = SIM_DIR / "verification_metrics.json"
    out_path.write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(results, indent=2, ensure_ascii=False))
    if not all(r["passed"] for r in results):
        sys.exit(1)


if __name__ == "__main__":
    main()
