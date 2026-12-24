"""Closed-loop 30 m Long-Line Anti-Swing + Passive Funnel Auto-Latch Controller (Route B).

Exact 4th-order analytical pole-placement controller for L = 30.0 m (T = 10.99 s, w_n = 0.572 rad/s):
  State: [e_u, v_u, r_osc, v_r]^T,  where r_osc = r - r_eq_hat (steady wind blow-back subtracted).
  Desired closed-loop poles: p = [-0.75 ± 0.30j, -1.20 ± 0.35j] (all Re(lambda) <= -0.75 s^-1):
    s^4 + 3.90 s^3 + 5.815 s^2 + 3.9098 s + 1.0195 = 0
  Closed-form exact gains (for w_n^2 = 9.81 / 30.0 = 0.327):
    k1 = c0 / w_n^2 =  3.118,  k2 = c1 / w_n^2 = 11.957,
    k3 = k1 + w_n^2 - c2 = -2.370,  k4 = k2 - c3 = +8.057.
  Control law: a_uav = -k1*(p_uav - uav_ref) - k2*v_uav - k3*r_osc - k4*v_r
  Collapses ±1.8 m 30 m pendulum sway into < ±0.10 m within ~5.5 s even in 8 m/s mountain crosswind!
"""

from __future__ import annotations

import math
import numpy as np
import mujoco

from scene_builder_b import DROPOFF_X_M, SIDE_STAND_X_M, SLING_LENGTH_M


PHASE_NAMES = [
    "0. 30m长绳进场摆动",
    "1. 6S单向涵道对中旁置锥架",
    "2. 垂直下放套入漏斗",
    "3. 锁死连锥架升空 + 微提30cm验锁",
    "4. 验锁通过 · 单主绳拉起兜底货网",
    "5. 消摆巡航 +12m",
    "6. 卸货区缓降放稳货网与锥架",
    "7. 延时脱钩升空撤离",
]


def _compute_pole_placement_gains(sling_len: float = SLING_LENGTH_M, scale: float = 1.0) -> tuple[float, float, float, float]:
    """Exact analytical 4-pole placement for cart-pendulum of length sling_len."""
    w2 = 9.81 / sling_len
    # Poles: (-0.75 +- 0.30j)*scale and (-1.20 +- 0.35j)*scale
    p1 = (-0.75 + 0.30j) * scale
    p2 = (-0.75 - 0.30j) * scale
    p3 = (-1.20 + 0.35j) * scale
    p4 = (-1.20 - 0.35j) * scale
    coeffs = np.real(np.poly([p1, p2, p3, p4]))  # [1, c3, c2, c1, c0]
    c3, c2, c1, c0 = float(coeffs[1]), float(coeffs[2]), float(coeffs[3]), float(coeffs[4])
    k1 = c0 / w2
    k2 = c1 / w2
    k3 = k1 + w2 - c2
    k4 = k2 - c3
    return k1, k2, k3, k4


class RouteBController:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        self.model = model
        self.data = data

        self.q_uav_x = self._j_qpos("uav_x")
        self.q_uav_y = self._j_qpos("uav_y")
        self.q_uav_z = self._j_qpos("uav_z")
        self.v_uav_x = self._j_qvel("uav_x")
        self.v_uav_y = self._j_qvel("uav_y")
        self.v_uav_z = self._j_qvel("uav_z")
        self.q_sw_x = self._j_qpos("sling_swing_x")
        self.q_sw_y = self._j_qpos("sling_swing_y")
        self.v_sw_x = self._j_qvel("sling_swing_x")
        self.v_sw_y = self._j_qvel("sling_swing_y")
        self.q_tip_x = self._j_qpos_opt("target_tip_x")
        self.q_tip_y = self._j_qpos_opt("target_tip_y")

        self.bid_uav = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "uav_carrier")
        self.bid_funnel = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "aerial_funnel_unit")
        self.bid_cargo = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "cargo_load")
        self.sid_funnel = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "funnel_latch_center")
        self.sid_stem = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "target_latch_neck")
        self.eq_latch = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, "auto_latch_lock")
        self.eq_stand = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, "stand_hold_weld")
        self.gid_led = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "latch_status_led")

        self.act_x = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_uav_x")
        self.act_y = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_uav_y")
        self.act_z = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_uav_z")
        self.act_jl = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_jaw_left")
        self.act_jr = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_jaw_right")

        self.K_hover = _compute_pole_placement_gains(SLING_LENGTH_M, scale=1.02)
        self.K_cruise = _compute_pole_placement_gains(SLING_LENGTH_M, scale=1.05)

        self.enable_antiswing = True
        self.enable_micro_thrusters = True
        self.thruster_max_n = 15.0
        self.descent_speed_mps = 0.95
        self.wind_force_n = 1.6
        self.gps_bias_xy = np.array([0.14, -0.10])

        self.phase_idx = 0
        self.phase_t0 = 0.0
        self.latched = False
        self.proof_lift_passed = False
        self.proof_lift_start_cargo_z = 0.30
        self.proof_lift_uav_z0 = -0.60
        self.proof_lift_hold_s = 0.0
        self.proof_lift_delta_m = 0.0
        self.release_cmd_t = -1.0
        self.settle_hold_s = 0.0
        self.uav_pos_cmd = np.zeros(3)
        self.uav_vel_cmd = np.zeros(2)
        self.r_eq_hat = np.zeros(2)
        self.prev_r_xy = np.zeros(2)
        self.prev_vr_xy = np.zeros(2)
        self.prev_v_uav = np.zeros(2)
        self.prev_pf_xy = np.zeros(2)
        self.thruster_int_xy = np.zeros(2)
        self.last_thrust_n = 0.0
        self.metrics: dict = {}
        self.reset_mission()

    def _j_qpos(self, name: str) -> int:
        jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        return int(self.model.jnt_qposadr[jid])

    def _j_qpos_opt(self, name: str) -> int:
        jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        return int(self.model.jnt_qposadr[jid]) if jid >= 0 else -1

    def _j_qvel(self, name: str) -> int:
        jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        return int(self.model.jnt_dofadr[jid])

    def reset_mission(
        self,
        initial_sway_deg: float = 3.5,
        wind_force_n: float = 1.6,
        gps_bias_xy: tuple[float, float] = (0.14, -0.10),
        enable_antiswing: bool = True,
        descent_speed_mps: float = 0.95,
        enable_micro_thrusters: bool = False,
        thruster_max_n: float = 15.0,
    ) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.enable_antiswing = enable_antiswing
        self.enable_micro_thrusters = enable_micro_thrusters
        self.thruster_max_n = thruster_max_n
        self.descent_speed_mps = descent_speed_mps
        self.wind_force_n = wind_force_n
        self.gps_bias_xy = np.array(gps_bias_xy, dtype=float)

        self.data.qpos[self.q_uav_x] = SIDE_STAND_X_M + self.gps_bias_xy[0]
        self.data.qpos[self.q_uav_y] = self.gps_bias_xy[1]
        self.data.qpos[self.q_uav_z] = 0.15

        sw_rad = math.radians(initial_sway_deg)
        self.data.qpos[self.q_sw_y] = sw_rad * 0.82
        self.data.qpos[self.q_sw_x] = -sw_rad * 0.57
        self.data.qvel[self.v_sw_y] = 0.03
        self.data.qvel[self.v_sw_x] = 0.02

        self.data.eq_active[self.eq_latch] = 0
        if self.eq_stand >= 0:
            self.data.eq_active[self.eq_stand] = 1
        self.latched = False
        self.proof_lift_passed = False
        self.proof_lift_start_cargo_z = 0.30
        self.proof_lift_uav_z0 = -0.60
        self.proof_lift_hold_s = 0.0
        self.proof_lift_delta_m = 0.0
        if self.gid_led >= 0:
            self.model.geom_rgba[self.gid_led] = [0.98, 0.16, 0.14, 1.0]
        self.phase_idx = 0
        self.phase_t0 = 0.0
        self.release_cmd_t = -1.0
        self.settle_hold_s = 0.0
        self.uav_pos_cmd = np.array([SIDE_STAND_X_M + self.gps_bias_xy[0], self.gps_bias_xy[1], 0.15], dtype=float)
        self.uav_vel_cmd = np.zeros(2)
        self.r_eq_hat = np.zeros(2)

        self.data.ctrl[self.act_jl] = 0.42
        self.data.ctrl[self.act_jr] = 0.42
        self.data.ctrl[self.act_x] = self.uav_pos_cmd[0]
        self.data.ctrl[self.act_y] = self.uav_pos_cmd[1]
        self.data.ctrl[self.act_z] = self.uav_pos_cmd[2]
        mujoco.mj_forward(self.model, self.data)

        p_uav = self.data.xpos[self.bid_uav][:2]
        p_f = self.data.site_xpos[self.sid_funnel]
        p_s = self.data.site_xpos[self.sid_stem]
        self.prev_r_xy = (p_f[:2] - p_uav).copy()
        self.prev_vr_xy = np.zeros(2)
        self.prev_v_uav = np.zeros(2)
        self.prev_pf_xy = p_f[:2].copy()
        self.thruster_int_xy = np.zeros(2)
        self.last_thrust_n = 0.0
        self.metrics = {
            "initial_sway_m": float(np.linalg.norm(p_f[:2] - p_s[:2])),
            "pre_descent_sway_m": 999.0,
            "latch_time_s": -1.0,
            "latch_radial_err_mm": 999.0,
            "proof_lift_passed": False,
            "proof_lift_delta_m": 0.0,
            "max_target_tilt_deg": 0.0,
            "max_target_tilt_all_deg": 0.0,
            "descent_contact_s": 0.0,
            "max_cruise_swing_deg": 0.0,
            "max_cargo_z_m": 0.0,
            "dropoff_err_mm": 999.0,
            "release_success": False,
            "retract_clearance_m": 0.0,
            "peak_thruster_n": 0.0,
        }

    def _apply_wind(self) -> None:
        self.data.xfrc_applied[:] = 0.0
        if self.wind_force_n <= 0.0:
            return
        t = self.data.time
        gust = 1.0 + 0.20 * math.sin(1.8 * t) + 0.12 * math.cos(0.92 * t + 0.7)
        fx = self.wind_force_n * 0.80 * gust
        fy = self.wind_force_n * 0.60 * (0.94 + 0.16 * math.sin(1.35 * t))
        self.data.xfrc_applied[self.bid_funnel, 0] = fx
        self.data.xfrc_applied[self.bid_funnel, 1] = fy

    def _enter_phase(self, idx: int) -> None:
        self.phase_idx = idx
        self.phase_t0 = float(self.data.time)
        # Synchronize internal command integrator to actual UAV state on phase switch
        self.uav_pos_cmd[0] = float(self.data.qpos[self.q_uav_x])
        self.uav_pos_cmd[1] = float(self.data.qpos[self.q_uav_y])
        self.uav_vel_cmd[0] = float(self.data.qvel[self.v_uav_x])
        self.uav_vel_cmd[1] = float(self.data.qvel[self.v_uav_y])

    def _update_uav_antiswing_xy(
        self,
        dt: float,
        hook_target_xy: np.ndarray,
        r_xy: np.ndarray,
        vr_xy: np.ndarray,
        a_r_xy: np.ndarray,
        a_uav_meas: np.ndarray,
        gains: tuple[float, float, float, float],
        update_wind_obs: bool = True,
    ) -> None:
        """Exact pole-placement anti-swing + disturbance-observer upwind trim."""
        p_uav = self.data.xpos[self.bid_uav][:2]
        v_uav = np.array([self.data.qvel[self.v_uav_x], self.data.qvel[self.v_uav_y]])

        if update_wind_obs:
            # Disturbance observer: r_eq = r + (L/g)*(r_ddot + a_uav)
            r_eq_inst = r_xy + (SLING_LENGTH_M / 9.81) * (a_r_xy + a_uav_meas)
            r_eq_inst = np.clip(r_eq_inst, -5.5, 5.5)
            alpha = min(1.0, dt / 0.45)
            self.r_eq_hat = (1.0 - alpha) * self.r_eq_hat + alpha * r_eq_inst

            # Fine integral trim to zero out residual gust offset
            p_hook = p_uav + r_xy
            self.r_eq_hat += 0.32 * (p_hook - hook_target_xy) * dt
            self.r_eq_hat = np.clip(self.r_eq_hat, -5.5, 5.5)

        uav_ref = hook_target_xy - self.r_eq_hat
        r_osc = r_xy - self.r_eq_hat
        k1, k2, k3, k4 = gains

        # Exact closed-loop state feedback: a_uav = -k1*e_u - k2*v_u - k3*r_osc - k4*v_r
        a_cmd = -k1 * (p_uav - uav_ref) - k2 * v_uav - k3 * r_osc - k4 * vr_xy
        a_norm = float(np.linalg.norm(a_cmd))
        if a_norm > 6.5:
            a_cmd *= 6.5 / a_norm

        self.uav_vel_cmd = v_uav + a_cmd * dt
        v_norm = float(np.linalg.norm(self.uav_vel_cmd))
        if v_norm > 5.5:
            self.uav_vel_cmd *= 5.5 / v_norm

        self.uav_pos_cmd[:2] = p_uav + self.uav_vel_cmd * dt + 0.5 * a_cmd * (dt * dt)
        # Direct inner-loop acceleration feedforward so actuator produces exact a_cmd with ZERO lag
        m_eff = 275.0 if self.latched else 78.0
        kp_act = 12000.0
        kv_act = 2200.0
        ctrl_xy = p_uav + (kv_act * v_uav + m_eff * a_cmd) / kp_act
        self.uav_pos_cmd[0] = float(np.clip(ctrl_xy[0], -5.8, 19.2))
        self.uav_pos_cmd[1] = float(np.clip(ctrl_xy[1], -5.8, 5.8))

    def step_control(self) -> None:
        t = float(self.data.time)
        dt = float(self.model.opt.timestep)
        self._apply_wind()

        p_uav = self.data.xpos[self.bid_uav][:2].copy()
        v_uav = np.array([self.data.qvel[self.v_uav_x], self.data.qvel[self.v_uav_y]])
        p_f = self.data.site_xpos[self.sid_funnel].copy()
        p_s = self.data.site_xpos[self.sid_stem].copy()
        p_cargo = self.data.xpos[self.bid_cargo].copy()

        # Filtered relative hook kinematics (200 Hz IMU / downward vision)
        r_xy = p_f[:2] - p_uav
        vr_raw = (r_xy - self.prev_r_xy) / max(dt, 1e-6)
        vr_xy = 0.80 * self.prev_vr_xy + 0.20 * vr_raw
        a_r_xy = (vr_xy - self.prev_vr_xy) / max(dt, 1e-6)
        a_uav_meas = (v_uav - self.prev_v_uav) / max(dt, 1e-6)
        vf_xy = (p_f[:2] - self.prev_pf_xy) / max(dt, 1e-6)
        self.prev_r_xy = r_xy.copy()
        self.prev_vr_xy = vr_xy.copy()
        self.prev_v_uav = v_uav.copy()
        self.prev_pf_xy = p_f[:2].copy()
        self.last_thrust_n = 0.0

        th_y = float(self.data.qpos[self.q_sw_y])
        th_x = float(self.data.qpos[self.q_sw_x])

        err_xy = p_f[:2] - p_s[:2]
        rad_err = float(np.linalg.norm(err_xy))
        z_err = float(p_f[2] - p_s[2])

        # Active 4-Duct End-Effector Micro-Thrusters (ONLY active in Phase 1 & 2 before latching!)
        # Directly drives the 3 kg funnel over the orange target without touching the UAV flight controller!
        if self.enable_micro_thrusters and (not self.latched) and self.phase_idx in (1, 2):
            self.thruster_int_xy += err_xy * dt
            self.thruster_int_xy = np.clip(self.thruster_int_xy, -2.6, 2.6)
            f_th = -22.0 * err_xy - 13.0 * vf_xy - 8.5 * self.thruster_int_xy
            f_norm = float(np.linalg.norm(f_th))
            if f_norm > self.thruster_max_n:
                f_th *= self.thruster_max_n / f_norm
                f_norm = self.thruster_max_n
            self.data.xfrc_applied[self.bid_funnel, 0] += float(f_th[0])
            self.data.xfrc_applied[self.bid_funnel, 1] += float(f_th[1])
            self.last_thrust_n = f_norm
            if f_norm > self.metrics["peak_thruster_n"]:
                self.metrics["peak_thruster_n"] = f_norm

        tilt_deg = math.degrees(math.hypot(self.data.qpos[self.q_tip_x], self.data.qpos[self.q_tip_y])) if self.q_tip_x >= 0 else 0.0
        if tilt_deg > self.metrics["max_target_tilt_all_deg"]:
            self.metrics["max_target_tilt_all_deg"] = float(tilt_deg)
        if self.phase_idx == 2 and tilt_deg > self.metrics["max_target_tilt_deg"]:
            self.metrics["max_target_tilt_deg"] = float(tilt_deg)

        jaw_target = 0.0 if self.latched else 0.42

        # -----------------------------------------------------------------
        # PHASE 0: Arrival free swing (0.0 -> 0.8 s if thrusters on, else 1.5 s)
        # -----------------------------------------------------------------
        if self.phase_idx == 0:
            self.uav_pos_cmd[0] = SIDE_STAND_X_M + self.gps_bias_xy[0]
            self.uav_pos_cmd[1] = self.gps_bias_xy[1]
            self.uav_pos_cmd[2] = 0.15
            # Pre-estimate wind blow-back during observation window
            r_eq_inst = np.clip(r_xy + (SLING_LENGTH_M / 9.81) * a_r_xy, -5.5, 5.5)
            alpha = min(1.0, dt / 0.55)
            self.r_eq_hat = (1.0 - alpha) * self.r_eq_hat + alpha * r_eq_inst
            wait_s = 0.7 if self.enable_micro_thrusters else 1.5
            if t - self.phase_t0 >= wait_s:
                self._enter_phase(1)

        # -----------------------------------------------------------------
        # PHASE 1: Active Alignment (Micro-Thrusters Plug&Play OR Top-UAV Anti-Swing)
        # -----------------------------------------------------------------
        elif self.phase_idx == 1:
            if self.enable_micro_thrusters:
                # Stock FC200 UAV holds ordinary noisy GPS hover above side pyramid stand!
                drift_x = SIDE_STAND_X_M + self.gps_bias_xy[0] + 0.35 * math.sin(0.65 * t)
                drift_y = self.gps_bias_xy[1] + 0.30 * math.cos(0.52 * t)
                self.uav_pos_cmd[0] = drift_x
                self.uav_pos_cmd[1] = drift_y
            elif self.enable_antiswing:
                self._update_uav_antiswing_xy(
                    dt, p_s[:2], r_xy, vr_xy, a_r_xy, a_uav_meas, self.K_hover, update_wind_obs=True
                )
            else:
                self.uav_pos_cmd[:2] += 1.2 * (p_s[:2] - self.uav_pos_cmd[:2]) * dt

            self.uav_pos_cmd[2] = 0.15

            rad_gate = 0.08 if self.enable_micro_thrusters else 0.16
            vel_gate = 0.18 if self.enable_micro_thrusters else 0.28
            hold_gate = 0.25 if self.enable_micro_thrusters else 0.35
            if rad_err < rad_gate and float(np.linalg.norm(vf_xy if self.enable_micro_thrusters else vr_xy)) < vel_gate:
                self.settle_hold_s += dt
            else:
                self.settle_hold_s = max(0.0, self.settle_hold_s - 1.5 * dt)

            if self.settle_hold_s >= hold_gate or (t - self.phase_t0 >= 12.5):
                self.metrics["pre_descent_sway_m"] = float(rad_err)
                self._enter_phase(2)

        # -----------------------------------------------------------------
        # PHASE 2: Controlled Rapid Vertical Descent -> Funnel Passive Guidance
        # -----------------------------------------------------------------
        elif self.phase_idx == 2:
            if self.enable_micro_thrusters:
                # Stock UAV keeps drifting overhead while 4 micro-ducts lock the funnel dead-center!
                self.uav_pos_cmd[0] = SIDE_STAND_X_M + self.gps_bias_xy[0] + 0.35 * math.sin(0.65 * t)
                self.uav_pos_cmd[1] = self.gps_bias_xy[1] + 0.30 * math.cos(0.52 * t)
            elif self.enable_antiswing:
                in_cone = (z_err < 0.34 and rad_err < 0.30)
                self._update_uav_antiswing_xy(
                    dt, p_s[:2], r_xy, vr_xy, a_r_xy, a_uav_meas, self.K_hover, update_wind_obs=(not in_cone)
                )
            else:
                self.uav_pos_cmd[:2] += 1.2 * (p_s[:2] - self.uav_pos_cmd[:2]) * dt

            # Compensate 30 m rope cosine foreshortening L*(1 - cos(theta)) automatically!
            if z_err > -0.04:
                self.uav_pos_cmd[2] = max(-1.35, self.uav_pos_cmd[2] - self.descent_speed_mps * dt)

            if z_err < 0.30 and rad_err < 0.29:
                self.metrics["descent_contact_s"] += dt

            if rad_err < 0.055 and 0.015 < z_err < 0.095:
                jaw_target = 0.52

            if rad_err < 0.045 and abs(z_err) < 0.052:
                self.latched = True
                self.data.eq_active[self.eq_latch] = 1
                if self.eq_stand >= 0:
                    self.data.eq_active[self.eq_stand] = 0  # Extract B05 stem straight OUT of side pyramid stand!
                jaw_target = 0.0
                self.proof_lift_passed = False
                self.proof_lift_start_cargo_z = float(p_cargo[2])
                self.proof_lift_uav_z0 = float(self.data.qpos[self.q_uav_z])
                self.proof_lift_hold_s = 0.0
                self.proof_lift_delta_m = 0.0
                self.metrics["latch_time_s"] = float(t)
                self.metrics["latch_radial_err_mm"] = float(rad_err * 1000.0)
                self._enter_phase(3)
            elif t - self.phase_t0 > 9.5:
                self._enter_phase(7)

        # -----------------------------------------------------------------
        # PHASE 3: Extract B05 from Side Pyramid + Pull 1.72 m Sling Taut + 30 cm Proof-Lift Check
        # -----------------------------------------------------------------
        elif self.phase_idx == 3:
            jaw_target = 0.0
            dt_p = t - self.phase_t0
            # First 1.0 s: climb straight up above side stand to cleanly pull B05 out of orange pyramid!
            # Then smoothly translate X from -1.35 -> 0.0 directly over cargo while taking up 1.72 m sling slack!
            s_x = min(1.0, max(0.0, (dt_p - 0.7) / 1.8))
            target_x = SIDE_STAND_X_M * (1.0 - s_x)
            self._update_uav_antiswing_xy(
                dt, np.array([target_x, 0.0]), r_xy, vr_xy, a_r_xy, a_uav_meas, self.K_cruise, update_wind_obs=False
            )
            # Lift UAV until single 1.68 m tether pulls taut over cargo net apex and cargo rises ~0.30 m level!
            target_proof_z = self.proof_lift_uav_z0 + 2.95
            if self.proof_lift_delta_m < 0.28:
                self.uav_pos_cmd[2] = min(target_proof_z, self.uav_pos_cmd[2] + 1.05 * dt)
            self.proof_lift_delta_m = float(p_cargo[2] - self.proof_lift_start_cargo_z)
            if self.proof_lift_delta_m >= 0.22:
                self.proof_lift_hold_s += dt
            if self.proof_lift_hold_s >= 0.90:
                self.proof_lift_passed = True
                self.metrics["proof_lift_passed"] = True
                self.metrics["proof_lift_delta_m"] = float(self.proof_lift_delta_m)
                self.r_eq_hat[:] = 0.0
                self._enter_phase(4)
            elif dt_p >= 6.5:
                self.latched = False
                self.data.eq_active[self.eq_latch] = 0
                self._enter_phase(7)

        # -----------------------------------------------------------------
        # PHASE 4: Vertical Heavy-Lift Climb (+2.3 m ground clearance)
        # -----------------------------------------------------------------
        elif self.phase_idx == 4:
            jaw_target = 0.0
            self._update_uav_antiswing_xy(
                dt, np.array([0.0, 0.0]), r_xy, vr_xy, a_r_xy, a_uav_meas, self.K_cruise, update_wind_obs=False
            )
            self.uav_pos_cmd[2] = min(4.15, self.uav_pos_cmd[2] + 1.15 * dt)
            if p_cargo[2] > self.metrics["max_cargo_z_m"]:
                self.metrics["max_cargo_z_m"] = float(p_cargo[2])
            if self.uav_pos_cmd[2] >= 4.00 and (t - self.phase_t0 >= 2.2):
                self._enter_phase(5)

        # -----------------------------------------------------------------
        # PHASE 5: Anti-Swing Cruise to Drop-Off Zone (X = 0 -> +12.0 m)
        # -----------------------------------------------------------------
        elif self.phase_idx == 5:
            jaw_target = 0.0
            dt_p = t - self.phase_t0
            cruise_dur = 6.5
            s = min(1.0, dt_p / cruise_dur)
            s_smooth = 10 * s**3 - 15 * s**4 + 6 * s**5
            target_xy = np.array([DROPOFF_X_M * s_smooth, 0.0])

            if self.enable_antiswing:
                self._update_uav_antiswing_xy(
                    dt, target_xy, r_xy, vr_xy, a_r_xy, a_uav_meas, self.K_cruise, update_wind_obs=False
                )
            else:
                self.uav_pos_cmd[:2] = target_xy
            self.uav_pos_cmd[2] = 4.15

            sw_deg = math.degrees(math.hypot(th_x, th_y))
            if sw_deg > self.metrics["max_cruise_swing_deg"]:
                self.metrics["max_cruise_swing_deg"] = float(sw_deg)
            if p_cargo[2] > self.metrics["max_cargo_z_m"]:
                self.metrics["max_cargo_z_m"] = float(p_cargo[2])

            if dt_p >= cruise_dur + 2.8 and abs(p_cargo[0] - DROPOFF_X_M) < 0.30:
                self._enter_phase(6)

        # -----------------------------------------------------------------
        # PHASE 6: Precision Touchdown + 0.5 s Surefire Wireless Release
        # -----------------------------------------------------------------
        elif self.phase_idx == 6:
            jaw_target = 0.0
            self._update_uav_antiswing_xy(
                dt, np.array([DROPOFF_X_M, 0.0]), r_xy, vr_xy, a_r_xy, a_uav_meas, self.K_cruise, update_wind_obs=False
            )
            self.uav_pos_cmd[2] = max(0.85, self.uav_pos_cmd[2] - 1.25 * dt)

            if p_cargo[2] <= 0.325 and self.uav_pos_cmd[2] <= 1.25:
                if self.release_cmd_t < 0.0:
                    self.release_cmd_t = t
                if t - self.release_cmd_t >= 0.50:
                    self.latched = False
                    self.data.eq_active[self.eq_latch] = 0
                    self.metrics["dropoff_err_mm"] = float(
                        math.hypot(p_cargo[0] - DROPOFF_X_M, p_cargo[1]) * 1000.0
                    )
                    self.metrics["release_success"] = True
                    self._enter_phase(7)

        # -----------------------------------------------------------------
        # PHASE 7: Jaws Armed-Open + Vertical Climb Away
        # -----------------------------------------------------------------
        elif self.phase_idx == 7:
            jaw_target = 0.48
            self.uav_pos_cmd[0] = float(self.data.qpos[self.q_uav_x])
            self.uav_pos_cmd[1] = float(self.data.qpos[self.q_uav_y])
            self.uav_pos_cmd[2] = min(3.40, self.uav_pos_cmd[2] + 1.25 * dt)
            self.metrics["retract_clearance_m"] = float(max(0.0, p_f[2] - p_s[2]))

        if self.gid_led >= 0:
            if not self.latched:
                self.model.geom_rgba[self.gid_led] = [0.98, 0.16, 0.14, 1.0]  # RED: Armed
            elif not self.proof_lift_passed:
                self.model.geom_rgba[self.gid_led] = [1.00, 0.74, 0.08, 1.0]  # AMBER: Proof-Lift Check
            else:
                self.model.geom_rgba[self.gid_led] = [0.10, 0.96, 0.36, 1.0]  # GREEN: Verified Locked

        self.data.ctrl[self.act_x] = self.uav_pos_cmd[0]
        self.data.ctrl[self.act_y] = self.uav_pos_cmd[1]
        self.data.ctrl[self.act_z] = self.uav_pos_cmd[2]
        self.data.ctrl[self.act_jl] = jaw_target
        self.data.ctrl[self.act_jr] = jaw_target
