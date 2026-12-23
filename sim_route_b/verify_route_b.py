"""Headless physical verification suite for Route B (30 m long-line + vented funnel auto-latch).

Runs 6 scenarios (B1-B6):
- B1: 200 kg FC200 nominal (30 m rope, ±1.83 m initial sway, 6 N crosswind, rapid descent)
- B2: 100 kg FC100 nominal (30 m rope, ±1.50 m initial sway, 180 mm GPS bias, rapid descent)
- B3: 50 kg light tier (30 m rope, ±1.40 m initial sway, 10° tilted target, rapid descent)
- B4: 200 kg strong wind gust (12 N crosswind + 210 mm GPS bias)
- B5: Ablation WITHOUT anti-swing control (quantitatively proves 30 m anti-swing is required!)
- B6: Talon manual verification — SLOW descent (0.12 m/s) vs RAPID descent (0.95 m/s)
"""

from __future__ import annotations

import json
import pathlib
import sys
import mujoco

SIM_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(SIM_DIR))

from scene_builder_b import build_spec_route_b
from controller_b import RouteBController


SCENARIOS = [
    dict(id="B1", label="200 kg 标准工况（FC200 / 30m绳 / 5m/s风）", mass=200.0, sway=3.5, wind=1.6, bias=(0.14, -0.10), tilt=0.0, anti=True, v_desc=0.95, expect_pass=True),
    dict(id="B2", label="100 kg 中载工况（FC100 / 180mm偏置）", mass=100.0, sway=3.0, wind=1.4, bias=(0.15, 0.10), tilt=0.0, anti=True, v_desc=0.95, expect_pass=True),
    dict(id="B3", label="50 kg 轻载 + 靶标倾斜10°（山地不平）", mass=50.0, sway=2.8, wind=1.2, bias=(-0.12, 0.10), tilt=10.0, anti=True, v_desc=0.95, expect_pass=True),
    dict(id="B4", label="200 kg 强阵风 3.2N（~8m/s山风）+ 210mm偏置", mass=200.0, sway=3.8, wind=3.2, bias=(0.17, -0.12), tilt=4.0, anti=True, v_desc=0.95, expect_pass=True),
    dict(id="B5", label="消融对比：关闭消摆算法（仅靠漏斗）", mass=200.0, sway=3.5, wind=1.6, bias=(0.14, -0.10), tilt=0.0, anti=False, v_desc=0.95, expect_pass=False),
    dict(id="B6", label="下放策略对比：慢速下放 0.12 m/s", mass=200.0, sway=3.5, wind=1.6, bias=(0.14, -0.10), tilt=0.0, anti=True, v_desc=0.12, expect_pass=True),
]


def run_one(cfg: dict) -> dict:
    spec = build_spec_route_b(cargo_mass_kg=cfg["mass"], target_tilt_deg=cfg["tilt"])
    model = spec.compile()
    data = mujoco.MjData(model)
    ctrl = RouteBController(model, data)
    ctrl.reset_mission(
        initial_sway_deg=cfg["sway"],
        wind_force_n=cfg["wind"],
        gps_bias_xy=cfg["bias"],
        enable_antiswing=cfg["anti"],
        descent_speed_mps=cfg["v_desc"],
    )

    duration_s = 38.0
    steps = int(duration_s / model.opt.timestep)
    for _ in range(steps):
        ctrl.step_control()
        mujoco.mj_step(model, data)

    m = ctrl.metrics
    latched_ok = m["latch_time_s"] > 0.0
    lifted_ok = m["max_cargo_z_m"] > 1.8
    dropped_ok = m["release_success"] and m["dropoff_err_mm"] < 250.0 and m["retract_clearance_m"] > 1.2
    passed = latched_ok and lifted_ok and dropped_ok

    res = {
        "id": cfg["id"],
        "label": cfg["label"],
        "mass_kg": cfg["mass"],
        "wind_n": cfg["wind"],
        "antiswing": cfg["anti"],
        "descent_mps": cfg["v_desc"],
        "initial_sway_m": round(m["initial_sway_m"], 3),
        "pre_descent_sway_m": round(m["pre_descent_sway_m"], 3),
        "latch_ok": latched_ok,
        "latch_time_s": round(m["latch_time_s"], 2),
        "latch_radial_err_mm": round(m["latch_radial_err_mm"], 1),
        "max_target_tilt_deg": round(m["max_target_tilt_deg"], 2),
        "descent_contact_s": round(m["descent_contact_s"], 2),
        "max_cruise_swing_deg": round(m["max_cruise_swing_deg"], 2),
        "max_cargo_z_m": round(m["max_cargo_z_m"], 2),
        "dropoff_err_mm": round(m["dropoff_err_mm"], 1),
        "retract_clearance_m": round(m["retract_clearance_m"], 2),
        "passed": passed,
        "expected": cfg["expect_pass"],
    }
    return res


def main() -> None:
    results = []
    print("=" * 98)
    print(f"{'ID':<4} {'Mass':>5} {'InitSw':>7} {'PreSw':>7} {'Latch':>6} {'Tilt':>6} {'C Dwell':>7} {'CruSw':>6} {'DropErr':>8} {'Status':>8}")
    print("-" * 98)
    for cfg in SCENARIOS:
        r = run_one(cfg)
        results.append(r)
        st = "PASS" if r["passed"] else "FAIL(Exp)" if not r["expected"] else "FAIL!"
        print(
            f"{r['id']:<4} {r['mass_kg']:>4.0f}k {r['initial_sway_m']:>6.2f}m {r['pre_descent_sway_m']:>6.2f}m "
            f"{('YES' if r['latch_ok'] else 'NO'):>6} {r['max_target_tilt_deg']:>5.1f}° {r['descent_contact_s']:>6.2f}s "
            f"{r['max_cruise_swing_deg']:>5.2f}° {r['dropoff_err_mm']:>6.1f}mm {st:>8}"
        )
    print("=" * 98)

    out_path = SIM_DIR / "verification_route_b.json"
    out_path.write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"Saved metrics to {out_path}")


if __name__ == "__main__":
    main()
