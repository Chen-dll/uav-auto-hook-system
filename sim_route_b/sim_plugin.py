"""MuJoCo Studio SimPlugin for Route B with 4 Horizontal Micro-Thrusters (15 N) + Proof-Lift Dwell."""

from __future__ import annotations

import math
import pathlib
import sys
import numpy as np
import mujoco
from mujoco.studio import messages as studio_messages
from mujoco.studio import plugin

SIM_DIR = pathlib.Path(__file__).resolve().parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from scene_builder_b import build_spec_route_b
from controller_b import RouteBController, PHASE_NAMES
from messages import RouteBControlEvent, RouteBTelemetry


PRESETS = {
    "M1": dict(name="M1: 4 Micro-Thrusters (Stock FC200 + 5m/s Wind)", mass=200.0, sway=3.5, wind=1.6, bias=(0.30, -0.25), tilt=0.0, anti=True, thr=True, tmax=15.0, v_desc=1.05, edge_drop=False),
    "M2": dict(name="M2: 4 Micro-Thrusters (8m/s Gust + 6deg Slope)", mass=200.0, sway=3.8, wind=3.2, bias=(0.45, -0.35), tilt=6.0, anti=True, thr=True, tmax=15.0, v_desc=1.05, edge_drop=False),
    "M3": dict(name="M3: Level-6 Mountain Gust (11m/s / 6.5N Wind, 15N)", mass=200.0, sway=4.2, wind=6.5, bias=(0.45, -0.35), tilt=6.0, anti=True, thr=True, tmax=15.0, v_desc=1.05, edge_drop=False),
    "B1": dict(name="B1: NO Thrusters (Top-UAV Anti-Swing ONLY)", mass=200.0, sway=3.5, wind=1.6, bias=(0.14, -0.10), tilt=0.0, anti=True, thr=False, tmax=15.0, v_desc=0.95, edge_drop=False),
    "B5": dict(name="B5: NO Thrusters & NO Anti-Swing (Baseline)", mass=200.0, sway=3.5, wind=1.6, bias=(0.14, -0.10), tilt=0.0, anti=False, thr=False, tmax=15.0, v_desc=0.95, edge_drop=False),
    "B7": dict(name="B7: 220mm Rim Edge-Impact Test", mass=200.0, sway=0.0, wind=0.0, bias=(0.22, 0.0), tilt=0.0, anti=True, thr=False, tmax=15.0, v_desc=1.05, edge_drop=True),
}


class RouteBSimPlugin(plugin.SimPlugin):
    cargo_mass_kg: float = 200.0
    initial_sway_deg: float = 3.5
    wind_force_n: float = 1.6
    target_tilt_deg: float = 0.0
    antiswing_on: bool = True
    thrusters_on: bool = True
    thruster_max_n: float = 15.0
    descent_mps: float = 1.05
    auto_loop: bool = True
    edge_drop_mode: bool = False
    preset_name: str = PRESETS["M1"]["name"]
    bias_xy: tuple[float, float] = (0.30, -0.25)

    _ctrl: RouteBController | None = None
    _last_pub_t: float = -1.0

    def _reset_controller(self) -> None:
        if self._ctrl is None:
            return
        self._ctrl.reset_mission(
            initial_sway_deg=self.initial_sway_deg,
            wind_force_n=self.wind_force_n,
            gps_bias_xy=self.bias_xy,
            enable_antiswing=self.antiswing_on,
            descent_speed_mps=self.descent_mps,
            enable_micro_thrusters=self.thrusters_on,
            thruster_max_n=self.thruster_max_n,
        )
        if self.edge_drop_mode:
            d = self.handle.data
            c = self._ctrl
            d.qpos[c.q_uav_x] = 0.22
            d.qpos[c.q_uav_y] = 0.0
            d.qpos[c.q_sw_x] = 0.0
            d.qpos[c.q_sw_y] = 0.0
            d.qvel[:] = 0.0
            mujoco.mj_forward(self.handle.model, d)
            c.uav_pos_cmd[:] = [0.22, 0.0, 0.15]
            c.phase_idx = 2
            c.phase_t0 = 0.0
        self._last_pub_t = -1.0

    def _make_snapshot(self) -> RouteBTelemetry:
        assert self._ctrl is not None
        d = self.handle.data
        c = self._ctrl
        pf = d.site_xpos[c.sid_funnel]
        ps = d.site_xpos[c.sid_stem]
        pc = d.xpos[c.bid_cargo]
        rad_mm = float(np.linalg.norm(pf[:2] - ps[:2]) * 1000.0)
        z_mm = float((pf[2] - ps[2]) * 1000.0)
        tilt_deg = math.degrees(math.hypot(d.qpos[c.q_tip_x], d.qpos[c.q_tip_y]))
        sw_deg = math.degrees(math.hypot(d.qpos[c.q_sw_x], d.qpos[c.q_sw_y]))
        pname = PHASE_NAMES[c.phase_idx] if 0 <= c.phase_idx < len(PHASE_NAMES) else str(c.phase_idx)
        return RouteBTelemetry(
            phase_idx=c.phase_idx,
            phase_name=pname,
            sim_time_s=float(d.time),
            rad_err_mm=rad_mm,
            z_err_mm=z_mm,
            target_tilt_deg=tilt_deg,
            swing_deg=sw_deg,
            thruster_n=float(c.last_thrust_n),
            peak_thruster_n=float(c.metrics.get("peak_thruster_n", 0.0)),
            thruster_max_n=float(self.thruster_max_n),
            latch_time_s=float(c.metrics.get("latch_time_s", -1.0)),
            proof_lift_passed=bool(c.proof_lift_passed),
            proof_lift_delta_mm=float(c.proof_lift_delta_m * 1000.0),
            proof_lift_hold_s=float(c.proof_lift_hold_s),
            cargo_z_m=float(pc[2]),
            cargo_mass_kg=self.cargo_mass_kg,
            wind_force_n=self.wind_force_n,
            antiswing_on=self.antiswing_on,
            thrusters_on=self.thrusters_on,
            latched=bool(c.latched),
            auto_loop=self.auto_loop,
            preset_name=self.preset_name,
        )

    @studio_messages.handler
    def on_load_model(self, event: studio_messages.LoadModelEvent) -> bool:
        if event.path:
            return False
        spec = build_spec_route_b(cargo_mass_kg=self.cargo_mass_kg, target_tilt_deg=self.target_tilt_deg)
        self.handle.set_model(spec)
        return True

    @studio_messages.handler
    def on_hot_reload(self, event: studio_messages.HotReloadEvent) -> None:
        if self in event.plugins:
            self.handle.reload()

    @studio_messages.handler
    def on_post_model(self, event: studio_messages.PostModelEvent) -> None:
        self._ctrl = RouteBController(self.handle.model, self.handle.data)
        self._reset_controller()
        self.handle.send_to_viewer(self._make_snapshot())

    @studio_messages.handler
    def on_reset(self, event: studio_messages.ResetEvent) -> None:
        self._reset_controller()
        if self._ctrl is not None:
            self.handle.send_to_viewer(self._make_snapshot())

    @studio_messages.handler
    def on_control(self, event: RouteBControlEvent) -> None:
        need_rebuild = False
        if event.preset and event.preset in PRESETS:
            p = PRESETS[event.preset]
            if abs(p["mass"] - self.cargo_mass_kg) > 0.5 or abs(p["tilt"] - self.target_tilt_deg) > 0.1:
                need_rebuild = True
            self.cargo_mass_kg = float(p["mass"])
            self.initial_sway_deg = float(p["sway"])
            self.wind_force_n = float(p["wind"])
            self.bias_xy = tuple(p["bias"])
            self.target_tilt_deg = float(p["tilt"])
            self.antiswing_on = bool(p["anti"])
            self.thrusters_on = bool(p["thr"])
            self.thruster_max_n = float(p["tmax"])
            self.descent_mps = float(p["v_desc"])
            self.edge_drop_mode = bool(p["edge_drop"])
            self.preset_name = str(p["name"])
        else:
            if event.cargo_mass_kg is not None and abs(event.cargo_mass_kg - self.cargo_mass_kg) > 0.5:
                self.cargo_mass_kg = float(event.cargo_mass_kg)
                need_rebuild = True
            if event.target_tilt_deg is not None and abs(event.target_tilt_deg - self.target_tilt_deg) > 0.1:
                self.target_tilt_deg = float(event.target_tilt_deg)
                need_rebuild = True
            if event.initial_sway_deg is not None:
                self.initial_sway_deg = float(event.initial_sway_deg)
            if event.wind_force_n is not None:
                self.wind_force_n = float(event.wind_force_n)
            if event.antiswing_on is not None:
                self.antiswing_on = bool(event.antiswing_on)
            if event.thrusters_on is not None:
                self.thrusters_on = bool(event.thrusters_on)
            if event.thruster_max_n is not None:
                self.thruster_max_n = float(event.thruster_max_n)
            if event.descent_mps is not None:
                self.descent_mps = float(event.descent_mps)
            if event.auto_loop is not None:
                self.auto_loop = bool(event.auto_loop)
            if event.reset_now:
                self.edge_drop_mode = False
                self.preset_name = "Custom Parameters"

        if need_rebuild or event.rebuild_model:
            self.handle.reload()
        elif event.reset_now or event.preset:
            self._reset_controller()
            if self._ctrl is not None:
                self.handle.send_to_viewer(self._make_snapshot())

    @studio_messages.handler
    def on_pre_step(self, event: studio_messages.PreStepEvent) -> None:
        if self._ctrl is None:
            return
        self._ctrl.step_control()
        if self.edge_drop_mode and self._ctrl.phase_idx == 2:
            self._ctrl.uav_pos_cmd[0] = 0.22
            self._ctrl.uav_pos_cmd[1] = 0.0
            self.handle.data.ctrl[self._ctrl.act_x] = 0.22
            self.handle.data.ctrl[self._ctrl.act_y] = 0.0

    @studio_messages.handler
    def on_post_step(self, event: studio_messages.PostStepEvent) -> None:
        if self._ctrl is None:
            return
        now = float(self.handle.data.time)
        loop_end = 30.0 if self.thrusters_on else 36.0
        if self.auto_loop and now >= loop_end:
            self._reset_controller()
            self.handle.send_to_viewer(self._make_snapshot())
            return
        if now - self._last_pub_t >= 0.033 or now < self._last_pub_t:
            self._last_pub_t = now
            self.handle.send_to_viewer(self._make_snapshot())
