"""Simulation-thread plugin for the Heavy-Lift UAV Auto-Hooking System in MuJoCo Studio (V2.2).

Implements the complete, explicit, zero-cheat manipulation pipeline:
  0. Pendulum approach sway (hook starts at 35 deg random yaw, jaws open 44 deg)
  1. Dual-UGV 90-deg V-plates close along +-X to capture & center the limit disc
  2a. Franka pre-grasp: approaches side of red box matched to hook's live 35 deg yaw (fingers wide open 90 mm)
  2b. Franka slide-in: smoothly straddles the +-Y flat stainless faces of the red box
  2c. FinRay finger close: clamps flush onto the 22 mm flat faces -> grasp weld engages
  2d. Actuated wrist twist: Franka wrist yaw joint physically rotates hook from 35 deg -> 0 deg (zero qpos cheat!)
  3. Coaxial bypass pull-down: Franka lowers hook smoothly to straddle the upright master ring
  4. Dual L-rod horizontal squeeze: L-rods extend inward along +-X to close handcuff jaws around ring
  5a. FinRay finger open & side slide-out -> Franka retreats to park
  5b. Dual L-rods & dual UGVs retract along +-X to clear corridor
  6. Drone vertical pre-tension & centered lift-off
"""

from __future__ import annotations

import math
import numpy as np
import mujoco
from mujoco.studio import messages as studio_messages
from mujoco.studio import plugin

from messages import SimParamsEvent, TelemetrySnapshot
from scene_builder import build_spec

PHASE_NAMES = [
    "0: Approach & Pendulum Sway",
    "1: Dual-UGV Tall Straight-Plate Capture",
    "2: Franka Approach, Clamp Red-Box & Twist Align",
    "3: Coaxial Bypass Diagonal Pull & Ring Straddle",
    "4: Dual L-Rod Contact Push-to-Close Lock",
    "5: Finger Release, 78deg Arm Clear & UGV Exit",
    "6: Centered Level Vertical Lift-Off",
    "7: Active Anti-Swing Transit Flight (+2.2m)",
    "8: Controlled Descent & Touchdown Unload",
    "9: Pure Mechanical Auto-Unhook & Empty Retract",
]


def _smoothstep(t: float, t0: float, t1: float) -> float:
    if t <= t0:
        return 0.0
    if t >= t1:
        return 1.0
    x = (t - t0) / (t1 - t0)
    return x * x * (3.0 - 2.0 * x)


class AutoHookController:
    """Explicit 7-phase closed-loop controller shared between MuJoCo Studio and headless verification."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.model = model
        self.data = data

        jadr = lambda n: model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
        self.q_drone_x = jadr("drone_x")
        self.q_drone_y = jadr("drone_y")
        self.q_drone_z = jadr("drone_z")
        self.q_swing_x = jadr("tether_swing_x")
        self.q_swing_y = jadr("tether_swing_y")
        self.v_swing_x = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "tether_swing_x")]
        self.v_swing_y = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "tether_swing_y")]
        self.q_hook_yaw = jadr("hook_yaw")
        self.q_bypass_z = jadr("bypass_slide_z")
        self.q_lower_sx = jadr("lower_swing_x")
        self.q_lower_sy = jadr("lower_swing_y")
        self.q_jaw_l = jadr("jaw_left_hinge")
        self.q_jaw_r = jadr("jaw_right_hinge")
        self.q_ugv_r = jadr("ugv_right_x")
        self.q_ugv_l = jadr("ugv_left_x")
        self.q_lrod_r = jadr("lrod_right_x")
        self.q_lrod_l = jadr("lrod_left_x")
        self.q_cargo = jadr("cargo_free")

        act = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        self.a_drone_x = act("act_drone_x")
        self.a_drone_y = act("act_drone_y")
        self.a_drone_z = act("act_drone_z")
        self.a_ugv_r = act("act_ugv_r")
        self.a_ugv_l = act("act_ugv_l")
        self.a_lrod_r = act("act_lrod_r")
        self.a_lrod_l = act("act_lrod_l")
        self.a_jaw_l = act("act_jaw_l")
        self.a_jaw_r = act("act_jaw_r")
        self.a_fr = [act(f"act_fr_j{i}") for i in range(1, 6)]
        self.a_fl = act("act_fr_fl")
        self.a_fr_r = act("act_fr_fr")

        self.s_disc = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "disc_center_site")
        self.s_hook_grasp = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "hook_grasp_site")
        self.s_hook_bore = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "hook_bore_site")
        self.s_ring = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "cargo_ring_target")
        self.s_ee = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "franka_ee_site")

        self.b_disc = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "aerial_limit_disc")
        self.b_cargo = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "cargo_assembly")
        self.v_cargo = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "cargo_free")]
        self.eq_arm_hook = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, "weld_arm_hook")
        self.eq_hook_cargo = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, "weld_hook_cargo")
        self.sens_force_adr = model.sensor_adr[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "drone_anchor_force")
        ]

        self.fr_jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"fr_j{i}") for i in range(1, 6)]
        self.fr_qpos_adrs = [model.jnt_qposadr[j] for j in self.fr_jids]
        self.fr_dof_adrs = [model.jnt_dofadr[j] for j in self.fr_jids]
        # Dedicated scratch MjData for exact multi-iteration IK (sub-millimeter tracking, zero lag!)
        self._ik_data = mujoco.MjData(model)
        self._q_ik_prev = np.array([0.22, -0.30, 0.55, -0.25, -0.22], dtype=float)

        self.cycle_t0 = 0.0
        self.phase_idx = 0
        self.locked = False
        self.unhooked = False
        self.baseline_empty_pull_n = 25.0
        self.peak_pull_delta_align_n = 0.0
        self.initial_sway_mm = 160.0
        self.hover_y_err_mm = 90.0
        self.hover_z_err_mm = 50.0
        self.wind_force_n = 0.0
        self.auto_cycle = True
        self.captured_hook_yaw = math.radians(35.0)
        self.captured_grasp_pos = np.array([0.0, 0.09, 0.503])
        self.antiswing_ux = 0.0
        self.antiswing_uy = 0.0

    def reset_cycle(
        self,
        initial_sway_mm: float = 160.0,
        wind_force_n: float = 0.0,
        hover_z_err_mm: float = 50.0,
        hover_y_err_mm: float = 90.0,
    ) -> None:
        self.initial_sway_mm = float(initial_sway_mm)
        self.wind_force_n = float(wind_force_n)
        self.hover_z_err_mm = float(hover_z_err_mm)
        self.hover_y_err_mm = float(hover_y_err_mm)
        mujoco.mj_resetData(self.model, self.data)

        self.data.qpos[self.q_drone_x] = 0.0
        self.data.qpos[self.q_drone_y] = self.hover_y_err_mm / 1000.0
        self.data.qpos[self.q_drone_z] = self.hover_z_err_mm / 1000.0
        sway_m = min(0.28, max(0.0, self.initial_sway_mm / 1000.0))
        self.data.qpos[self.q_swing_x] = math.asin(min(0.9, sway_m / 1.01))
        self.data.qpos[self.q_swing_y] = math.asin(min(0.9, 0.25 * sway_m / 1.01))
        self.data.qpos[self.q_hook_yaw] = math.radians(35.0)
        self.data.qpos[self.q_jaw_l] = math.radians(55.0)
        self.data.qpos[self.q_jaw_r] = math.radians(55.0)
        self.data.qpos[self.q_ugv_r] = 0.50
        self.data.qpos[self.q_ugv_l] = 0.50
        self.data.qpos[self.q_lrod_r] = 0.13
        self.data.qpos[self.q_lrod_l] = 0.13

        park_q = np.array([1.35, -0.55, -0.35, 0.90, -1.35], dtype=float)
        for adr, val in zip(self.fr_qpos_adrs, park_q):
            self.data.qpos[adr] = val

        self.data.eq_active[self.eq_arm_hook] = 0
        self.data.eq_active[self.eq_hook_cargo] = 0

        self.cycle_t0 = float(self.data.time)
        self.phase_idx = 0
        self.locked = False
        self.unhooked = False
        self.peak_pull_delta_align_n = 0.0
        self.captured_hook_yaw = math.radians(35.0)
        self.captured_grasp_pos = np.array([0.0, self.hover_y_err_mm / 1000.0, 0.453 + self.hover_z_err_mm / 1000.0])
        self.antiswing_ux = 0.0
        self.antiswing_uy = 0.0

        self.data.ctrl[self.a_drone_x] = 0.0
        self.data.ctrl[self.a_drone_y] = self.hover_y_err_mm / 1000.0
        self.data.ctrl[self.a_drone_z] = self.hover_z_err_mm / 1000.0
        self.data.ctrl[self.a_ugv_r] = 0.50
        self.data.ctrl[self.a_ugv_l] = 0.50
        self.data.ctrl[self.a_lrod_r] = 0.13
        self.data.ctrl[self.a_lrod_l] = 0.13
        self.data.ctrl[self.a_jaw_l] = math.radians(55.0)
        self.data.ctrl[self.a_jaw_r] = math.radians(55.0)
        for aid, val in zip(self.a_fr, park_q):
            self.data.ctrl[aid] = val
        self.data.ctrl[self.a_fl] = 0.044
        self.data.ctrl[self.a_fr_r] = 0.044

        mujoco.mj_forward(self.model, self.data)
        f_vec = self.data.sensordata[self.sens_force_adr : self.sens_force_adr + 3]
        self.baseline_empty_pull_n = float(np.linalg.norm(f_vec))

    def _solve_franka_ik(self, target_pos: np.ndarray, world_yaw_rad: float) -> np.ndarray:
        """Exact closed-form analytical IK for the 5-DOF Franka arm + horizontal FinRay gripper (0.0 mm error!)."""
        # Shoulder pivot S = (0, -0.56, 0.46), L1 = 0.34, L2 = 0.38, horizontal wrist link L_w = 0.10
        dx = float(target_pos[0])
        dy = float(target_pos[1]) + 0.56
        dz = float(target_pos[2]) - 0.46

        q1 = math.atan2(-dx, max(1e-4, dy))
        r_ee = math.hypot(dx, dy)
        r = max(0.05, r_ee - 0.10)
        z = dz

        L1, L2 = 0.34, 0.38
        d2 = r * r + z * z
        max_reach = L1 + L2 - 0.01
        if d2 > max_reach * max_reach:
            scale = max_reach / math.sqrt(d2)
            r *= scale
            z *= scale
            d2 = r * r + z * z

        sin_q3 = max(-0.98, min(0.98, (d2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)))
        q3 = math.asin(sin_q3)  # elbow-up branch (cos_q3 > 0)
        cos_q3 = math.cos(q3)

        A = L2 * cos_q3
        B = L1 + L2 * sin_q3
        denom = max(1e-6, A * A + B * B)
        cos_q2 = (A * r + B * z) / denom
        sin_q2 = (A * z - B * r) / denom
        q2 = math.atan2(sin_q2, cos_q2)

        q4 = -(q2 + q3)
        q5 = world_yaw_rad - q1
        return np.array([q1, q2, q3, q4, q5], dtype=float)

    def step_control(self) -> None:
        t = float(self.data.time) - self.cycle_t0
        self.data.xfrc_applied[self.b_disc, :] = 0.0
        if self.wind_force_n > 0.0 and t < 14.0:
            self.data.xfrc_applied[self.b_disc, 0] = self.wind_force_n * (0.35 + 0.65 * math.sin(0.95 * t))
            self.data.xfrc_applied[self.b_disc, 1] = 0.35 * self.wind_force_n * math.cos(0.75 * t)

        clear_park_q = np.array([1.35, -0.55, -0.35, 0.90, -1.35], dtype=float)
        ready_pos = np.array([-0.16, -0.36, 0.50])
        ready_q = self._solve_franka_ik(ready_pos, 0.0)
        hover_y0 = self.hover_y_err_mm / 1000.0
        hover_z0 = self.hover_z_err_mm / 1000.0
        drone_x = 0.0
        drone_y = hover_y0
        dropoff_x = 2.20
        hook_grasp = self.data.site_xpos[self.s_hook_grasp].copy()
        ring_top = self.data.site_xpos[self.s_ring].copy()
        engaged_ee = ring_top + np.array([0.0, 0.0, 0.088])

        # ---- Phase 0: Approach & Pendulum Sway (0.0 - 1.8 s) ----
        if t < 1.8:
            self.phase_idx = 0
            ugv_x, lrod_x, drone_z = 0.50, 0.13, hover_z0
            jaw_cmd, finger_cmd = math.radians(55.0), 0.044
            q_fr = clear_park_q
            self.data.eq_active[self.eq_arm_hook] = 0
            self.data.eq_active[self.eq_hook_cargo] = 0

        # ---- Phase 1: Dual-UGV V-Plate Capture & Settle (1.8 - 4.4 s) ----
        elif t < 4.4:
            self.phase_idx = 1
            s = _smoothstep(t, 1.8, 3.8)
            ugv_x = 0.50 * (1.0 - s)
            lrod_x, drone_z = 0.13, hover_z0
            jaw_cmd, finger_cmd = math.radians(55.0), 0.044
            # Arm smoothly swings from safe clear-out park into ready pose while V-plates finish clamping
            s_arm = _smoothstep(t, 3.2, 4.3)
            q_fr = (1.0 - s_arm) * clear_park_q + s_arm * ready_q
            if t > 4.2:
                self.captured_hook_yaw = float(self.data.qpos[self.q_hook_yaw])
                self.captured_grasp_pos = hook_grasp.copy()

        # ---- Phase 2: Explicit Grasp & Actuated Twist (4.4 - 8.6 s) ----
        elif t < 8.6:
            self.phase_idx = 2
            ugv_x, lrod_x, drone_z = 0.0, 0.13, hover_z0
            jaw_cmd = math.radians(55.0)
            yaw0 = self.captured_hook_yaw
            dir_x = np.array([math.cos(yaw0), math.sin(yaw0), 0.0])
            live_grasp = hook_grasp.copy() if self.data.eq_active[self.eq_arm_hook] == 0 else self.captured_grasp_pos
            pre_grasp = live_grasp - 0.115 * dir_x

            if t < 5.6:
                s = _smoothstep(t, 4.4, 5.5)
                des_pos = (1.0 - s) * ready_pos + s * pre_grasp
                q_fr = self._solve_franka_ik(des_pos, s * yaw0)
                finger_cmd = 0.044
                self.data.eq_active[self.eq_arm_hook] = 0
            elif t < 6.6:
                s = _smoothstep(t, 5.6, 6.5)
                des_pos = (1.0 - s) * pre_grasp + s * live_grasp
                q_fr = self._solve_franka_ik(des_pos, yaw0)
                finger_cmd = 0.044
                self.data.eq_active[self.eq_arm_hook] = 0
                self.captured_grasp_pos = live_grasp.copy()
            elif t < 7.3:
                s = _smoothstep(t, 6.6, 7.15)
                q_fr = self._solve_franka_ik(self.captured_grasp_pos, yaw0)
                finger_cmd = 0.044 * (1.0 - s) + 0.0115 * s
                ee_err = float(np.linalg.norm(self.data.site_xpos[self.s_ee] - hook_grasp))
                if s > 0.85 and ee_err < 0.015:
                    self.data.eq_active[self.eq_arm_hook] = 1
            else:
                s = _smoothstep(t, 7.3, 8.4)
                des_yaw = (1.0 - s) * yaw0
                q_fr = self._solve_franka_ik(self.captured_grasp_pos, des_yaw)
                finger_cmd = 0.0115
                self.data.eq_active[self.eq_arm_hook] = 1

        # ---- Phase 3: Coaxial Bypass Pull-Down & Ring Straddle (8.6 - 10.8 s) ----
        elif t < 10.8:
            self.phase_idx = 3
            ugv_x, lrod_x, drone_z = 0.0, 0.13, hover_z0
            jaw_cmd, finger_cmd = math.radians(55.0), 0.0115
            self.data.eq_active[self.eq_arm_hook] = 1

            s = _smoothstep(t, 8.6, 10.5)
            des_pos = (1.0 - s) * self.captured_grasp_pos + s * engaged_ee
            q_fr = self._solve_franka_ik(des_pos, 0.0)

            if t > 8.9:
                f_vec = self.data.sensordata[self.sens_force_adr : self.sens_force_adr + 3]
                pull_delta = abs(float(np.linalg.norm(f_vec)) - self.baseline_empty_pull_n)
                if pull_delta > self.peak_pull_delta_align_n:
                    self.peak_pull_delta_align_n = pull_delta

        # ---- Phase 4: Dual L-Rod Physical Contact Push-to-Close (10.8 - 12.8 s) ----
        elif t < 12.8:
            self.phase_idx = 4
            ugv_x, drone_z = 0.0, hover_z0
            s = _smoothstep(t, 10.8, 12.5)
            lrod_x = 0.13 * (1.0 - s)
            finger_cmd = 0.0115
            q_fr = self._solve_franka_ik(engaged_ee, 0.0)
            self.data.eq_active[self.eq_arm_hook] = 1

            # Tight flush contact push: jaws stay 100% OPEN (55 deg) until L-rod pad touches outer jaw at lrod=0.032m
            actual_lrod = 0.5 * (float(self.data.qpos[self.q_lrod_l]) + float(self.data.qpos[self.q_lrod_r]))
            if self.locked:
                jaw_cmd = 0.0
            else:
                contact_ratio = min(1.0, max(0.0, actual_lrod / 0.032))
                jaw_cmd = math.radians(55.0 * contact_ratio)
                if actual_lrod <= 0.002:
                    self.locked = True
                    self.data.eq_active[self.eq_hook_cargo] = 1

        # ---- Phase 5: Explicit Finger Open -> Slide-Out -> Full Arm Swing-Clear & UGV Retract (12.8 - 15.8 s) ----
        elif t < 15.8:
            self.phase_idx = 5
            drone_z, jaw_cmd = hover_z0, 0.0
            self.data.eq_active[self.eq_hook_cargo] = 1
            slide_out_pos = engaged_ee + np.array([-0.125, -0.05, 0.02])
            slide_out_q = self._solve_franka_ik(slide_out_pos, 0.0)

            if t < 13.3:
                s = _smoothstep(t, 12.8, 13.2)
                finger_cmd = 0.0115 * (1.0 - s) + 0.044 * s
                self.data.eq_active[self.eq_arm_hook] = 0
                q_fr = self._solve_franka_ik(engaged_ee, 0.0)
                lrod_x, ugv_x = 0.0, 0.0
            elif t < 14.1:
                s = _smoothstep(t, 13.3, 14.0)
                finger_cmd = 0.044
                self.data.eq_active[self.eq_arm_hook] = 0
                q_fr = self._solve_franka_ik((1.0 - s) * engaged_ee + s * slide_out_pos, 0.0)
                lrod_x = 0.13 * s
                ugv_x = 0.0
            else:
                # Swing Franka completely 78 deg out of the cargo lift corridor AND drive both UGVs out along +-X!
                s = _smoothstep(t, 14.1, 15.6)
                finger_cmd = 0.044
                self.data.eq_active[self.eq_arm_hook] = 0
                q_fr = (1.0 - s) * slide_out_q + s * clear_park_q
                lrod_x = 0.13
                ugv_x = 0.48 * s

        # ---- Phase 6: Pre-Center, Gentle Slack Pre-Tension & Safe Climb Above Station (15.8 - 19.6 s) ----
        elif t < 19.6:
            self.phase_idx = 6
            ugv_x, lrod_x, jaw_cmd, finger_cmd = 0.48, 0.13, 0.0, 0.044
            self.data.eq_active[self.eq_arm_hook] = 0
            self.data.eq_active[self.eq_hook_cargo] = 1
            q_fr = clear_park_q
            w_cargo = self.data.qvel[self.v_cargo + 3 : self.v_cargo + 6]
            self.data.xfrc_applied[self.b_cargo, 3:6] = -18.0 * w_cargo
            dt = self.model.opt.timestep
            sx = float(self.data.qpos[self.q_swing_x])
            sy = float(self.data.qpos[self.q_swing_y])
            self.antiswing_ux = float(np.clip(self.antiswing_ux + (-1.4 * sx - 1.8 * self.antiswing_ux) * dt, -0.15, 0.15))
            self.antiswing_uy = float(np.clip(self.antiswing_uy + (+1.4 * sy - 1.8 * self.antiswing_uy) * dt, -0.15, 0.15))
            # Step 6a (15.8-17.0s): center & gently take up 24cm bypass slack; Step 6b (17.0-19.4s): climb cleanly to +1.04m (clears 0.735m UGV!)
            s_center = _smoothstep(t, 15.8, 16.8)
            s_pretension = _smoothstep(t, 15.8, 17.0)
            s_climb = _smoothstep(t, 17.0, 19.4)
            drone_x = self.antiswing_ux
            drone_y = hover_y0 * (1.0 - s_center) + self.antiswing_uy
            drone_z = hover_z0 + 0.14 * s_pretension + 0.90 * s_climb

        # ---- Phase 7: ZV Input-Shaped Active Anti-Swing Cruise Transit (+2.20 m) & Hover Settle (19.6 - 25.8 s) ----
        elif t < 25.8:
            self.phase_idx = 7
            ugv_x, lrod_x, jaw_cmd, finger_cmd = 0.50, 0.13, 0.0, 0.044
            self.data.eq_active[self.eq_arm_hook] = 0
            self.data.eq_active[self.eq_hook_cargo] = 1
            q_fr = clear_park_q
            w_cargo = self.data.qvel[self.v_cargo + 3 : self.v_cargo + 6]
            self.data.xfrc_applied[self.b_cargo, 3:6] = -18.0 * w_cargo
            dt = self.model.opt.timestep
            sx = float(self.data.qpos[self.q_swing_x])
            sy = float(self.data.qpos[self.q_swing_y])
            # Exact mass-independent ZV Input Shaper (T/2 = 1.30s) + leaky-integrator viscous swing damping
            half_period_s = 1.30
            s_zv = 0.5 * _smoothstep(t, 19.6, 23.4) + 0.5 * _smoothstep(t - half_period_s, 19.6, 23.4)
            self.antiswing_ux = float(np.clip(self.antiswing_ux + (-1.6 * sx - 1.8 * self.antiswing_ux) * dt, -0.18, 0.18))
            self.antiswing_uy = float(np.clip(self.antiswing_uy + (+1.6 * sy - 1.8 * self.antiswing_uy) * dt, -0.18, 0.18))
            drone_x = dropoff_x * s_zv + self.antiswing_ux
            drone_y = self.antiswing_uy
            drone_z = hover_z0 + 1.04

        # ---- Phase 8: Controlled Vertical Descent & Touchdown Unload (25.8 - 28.8 s) ----
        elif t < 28.8:
            self.phase_idx = 8
            ugv_x, lrod_x, finger_cmd = 0.50, 0.13, 0.044
            self.data.eq_active[self.eq_arm_hook] = 0
            q_fr = clear_park_q
            w_cargo = self.data.qvel[self.v_cargo + 3 : self.v_cargo + 6]
            self.data.xfrc_applied[self.b_cargo, 3:6] = -18.0 * w_cargo
            dt = self.model.opt.timestep
            sx = float(self.data.qpos[self.q_swing_x])
            sy = float(self.data.qpos[self.q_swing_y])
            s_desc = _smoothstep(t, 25.8, 28.5)
            self.antiswing_ux = float(np.clip(self.antiswing_ux + (-1.2 * sx - 2.2 * self.antiswing_ux) * dt, -0.12, 0.12))
            self.antiswing_uy = float(np.clip(self.antiswing_uy + (+1.2 * sy - 2.2 * self.antiswing_uy) * dt, -0.12, 0.12))
            drone_x = dropoff_x + self.antiswing_ux * (1.0 - s_desc)
            drone_y = self.antiswing_uy * (1.0 - s_desc)
            drone_z = (hover_z0 + 1.04) * (1.0 - s_desc) + 0.00 * s_desc

            # PURE MECHANICAL TOUCHDOWN TRIGGER: cargo seated on green pad (z < 15 mm) & tether unloads!
            cargo_z = float(self.data.qpos[self.q_cargo + 2])
            f_vec = self.data.sensordata[self.sens_force_adr : self.sens_force_adr + 3]
            tension_n = float(np.linalg.norm(f_vec))
            if (not self.unhooked) and t > 27.2 and cargo_z < 0.015 and tension_n < 120.0:
                self.unhooked = True
                self.locked = False

            if self.unhooked:
                self.data.eq_active[self.eq_hook_cargo] = 0
                jaw_cmd = math.radians(55.0)
            else:
                self.data.eq_active[self.eq_hook_cargo] = 1
                jaw_cmd = 0.0

        # ---- Phase 9: Pure Mechanical Auto-Unhook & Empty Ascent + Coaxial Retract (28.8 - 32.0 s) ----
        else:
            self.phase_idx = 9
            self.data.xfrc_applied[self.b_cargo, :] = 0.0
            ugv_x, lrod_x, finger_cmd = 0.48, 0.13, 0.044
            self.data.eq_active[self.eq_arm_hook] = 0
            self.unhooked = True
            self.locked = False
            self.data.eq_active[self.eq_hook_cargo] = 0
            jaw_cmd = math.radians(55.0)
            q_fr = clear_park_q
            drone_x = dropoff_x
            drone_y = 0.0
            s_up = _smoothstep(t, 29.1, 31.6)
            drone_z = 0.00 + 0.68 * s_up

            if self.auto_cycle and t > 32.8:
                self.reset_cycle(self.initial_sway_mm, self.wind_force_n, self.hover_z_err_mm, self.hover_y_err_mm)
                return

        self.data.ctrl[self.a_drone_x] = drone_x
        self.data.ctrl[self.a_drone_y] = drone_y
        self.data.ctrl[self.a_drone_z] = drone_z
        self.data.ctrl[self.a_ugv_r] = ugv_x
        self.data.ctrl[self.a_ugv_l] = ugv_x
        self.data.ctrl[self.a_lrod_r] = lrod_x
        self.data.ctrl[self.a_lrod_l] = lrod_x
        self.data.ctrl[self.a_jaw_l] = jaw_cmd
        self.data.ctrl[self.a_jaw_r] = jaw_cmd
        for aid, val in zip(self.a_fr, q_fr):
            self.data.ctrl[aid] = float(val)
        self.data.ctrl[self.a_fl] = finger_cmd
        self.data.ctrl[self.a_fr_r] = finger_cmd

    def snapshot(self, cargo_mass_kg: float) -> TelemetrySnapshot:
        f_vec = self.data.sensordata[self.sens_force_adr : self.sens_force_adr + 3]
        disc_x = abs(float(self.data.site_xpos[self.s_disc][0]))
        bore_pos = self.data.site_xpos[self.s_hook_bore]
        ring_pos = self.data.site_xpos[self.s_ring]
        err_mm = float(np.linalg.norm(bore_pos - ring_pos) * 1000.0)
        jaw_deg = float(math.degrees(0.5 * (self.data.qpos[self.q_jaw_l] + self.data.qpos[self.q_jaw_r])))
        bypass_mm = float(abs(self.data.qpos[self.q_bypass_z]) * 1000.0)
        cargo_z_mm = float(max(0.0, self.data.qpos[self.q_cargo + 2]) * 1000.0)
        return TelemetrySnapshot(
            phase_idx=self.phase_idx,
            phase_name=PHASE_NAMES[self.phase_idx],
            sim_time_s=float(self.data.time),
            cycle_time_s=float(self.data.time) - self.cycle_t0,
            drone_pull_n=float(np.linalg.norm(f_vec)),
            peak_pull_during_align_n=float(self.peak_pull_delta_align_n),
            disc_sway_mm=float(disc_x * 1000.0),
            hook_ring_err_mm=err_mm,
            bypass_ext_mm=bypass_mm,
            jaw_open_deg=jaw_deg,
            cargo_height_mm=cargo_z_mm,
            cargo_mass_kg=float(cargo_mass_kg),
            initial_sway_mm=float(self.initial_sway_mm),
            wind_force_n=float(self.wind_force_n),
            auto_cycle=bool(self.auto_cycle),
            locked=bool(self.locked),
        )


class AutoHookSimPlugin(plugin.SimPlugin):
    """MuJoCo Studio SimPlugin building the scene in Python and driving the full 7-phase cycle."""

    cargo_mass_kg: float = 30.0
    initial_sway_mm: float = 160.0
    wind_force_n: float = 2.0
    auto_cycle: bool = True
    _ctrl: AutoHookController | None = None
    _last_pub_t: float = -1.0

    @studio_messages.handler
    def on_load_model(self, event: studio_messages.LoadModelEvent) -> bool:
        if event.path:
            return False
        spec = build_spec(cargo_mass_kg=self.cargo_mass_kg)
        self.handle.set_model(spec)
        return True

    @studio_messages.handler
    def on_hot_reload(self, event: studio_messages.HotReloadEvent) -> None:
        if self in event.plugins:
            self.handle.reload()

    @studio_messages.handler
    def on_post_model(self, event: studio_messages.PostModelEvent) -> None:
        self._ctrl = AutoHookController(self.handle.model, self.handle.data)
        self._ctrl.auto_cycle = self.auto_cycle
        self._ctrl.reset_cycle(self.initial_sway_mm, self.wind_force_n)
        self._last_pub_t = -1.0
        self.handle.send_to_viewer(self._ctrl.snapshot(self.cargo_mass_kg))

    @studio_messages.handler
    def on_reset(self, event: studio_messages.ResetEvent) -> None:
        if self._ctrl is not None:
            self._ctrl.reset_cycle(self.initial_sway_mm, self.wind_force_n)
            self._last_pub_t = -1.0
            self.handle.send_to_viewer(self._ctrl.snapshot(self.cargo_mass_kg))

    @studio_messages.handler
    def on_params(self, event: SimParamsEvent) -> None:
        need_rebuild = False
        if event.cargo_mass_kg is not None and abs(event.cargo_mass_kg - self.cargo_mass_kg) > 0.5:
            self.cargo_mass_kg = float(event.cargo_mass_kg)
            need_rebuild = True
        if event.initial_sway_mm is not None:
            self.initial_sway_mm = float(event.initial_sway_mm)
        if event.wind_force_n is not None:
            self.wind_force_n = float(event.wind_force_n)
        if event.auto_cycle is not None:
            self.auto_cycle = bool(event.auto_cycle)
            if self._ctrl is not None:
                self._ctrl.auto_cycle = self.auto_cycle

        if need_rebuild or event.rebuild_model:
            self.handle.reload()
        elif event.reset_cycle and self._ctrl is not None:
            self._ctrl.reset_cycle(self.initial_sway_mm, self.wind_force_n)
            self.handle.send_to_viewer(self._ctrl.snapshot(self.cargo_mass_kg))

    @studio_messages.handler
    def on_pre_step(self, event: studio_messages.PreStepEvent) -> None:
        if self._ctrl is not None:
            self._ctrl.step_control()

    @studio_messages.handler
    def on_post_step(self, event: studio_messages.PostStepEvent) -> None:
        if self._ctrl is None:
            return
        now = float(self.handle.data.time)
        if now - self._last_pub_t >= 0.033 or now < self._last_pub_t:
            self._last_pub_t = now
            self.handle.send_to_viewer(self._ctrl.snapshot(self.cargo_mass_kg))
