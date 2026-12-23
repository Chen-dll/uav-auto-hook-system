"""Viewer-thread Dear ImGui dashboard for Route B with Free-Move Focus + Follow + Onboard POV Cameras."""

from __future__ import annotations

import mujoco
from mujoco.studio import messages as studio_messages
from mujoco.studio import plugin
from mujoco.studio import viewer_protocol
from mujoco.studio.app import plugins as app_plugins

from messages import RouteBControlEvent, RouteBTelemetry

imgui = app_plugins.imgui
ux = viewer_protocol.ux


class RouteBViewerPlugin(plugin.ViewerPlugin):
    _tel: RouteBTelemetry = RouteBTelemetry()
    _ui_mass: float = 200.0
    _ui_sway: float = 3.5
    _ui_wind: float = 1.6
    _ui_tilt: float = 0.0
    _ui_tmax: float = 15.0
    _ui_desc: float = 1.05
    _ui_thr: bool = True
    _ui_anti: bool = True
    _ui_loop: bool = True
    _open: bool = True
    _paused: bool = False
    _cam_mode_label: str = "Free Move (Focus Funnel)"

    def _free_focus_body(self, body_name: str, distance: float, azimuth: float, elevation: float, label: str, z_off: float = 0.0) -> None:
        """Jump free camera directly onto a body while keeping left-orbit + right-pan + scroll-zoom 100% unlocked!"""
        bid = mujoco.mj_name2id(self.viewer.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        cam = self.viewer.camera
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.fixedcamid = -1
        cam.trackbodyid = -1
        if bid >= 0:
            pos = self.viewer.data.xpos[bid]
            cam.lookat[0] = float(pos[0])
            cam.lookat[1] = float(pos[1])
            cam.lookat[2] = float(pos[2] + z_off)
        cam.distance = float(distance)
        cam.azimuth = float(azimuth)
        cam.elevation = float(elevation)
        self.viewer.camera_index = ux.TUMBLE_CAMERA_IDX
        self._cam_mode_label = label

    def _track_body(self, body_name: str, distance: float, azimuth: float, elevation: float, label: str) -> None:
        bid = mujoco.mj_name2id(self.viewer.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if bid < 0:
            return
        cam = self.viewer.camera
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = int(bid)
        cam.fixedcamid = -1
        cam.distance = float(distance)
        cam.azimuth = float(azimuth)
        cam.elevation = float(elevation)
        self.viewer.camera_index = ux.TRACKING_CAMERA_IDX
        self._cam_mode_label = label

    def _set_fixed_cam(self, cam_name: str, label: str) -> None:
        cid = mujoco.mj_name2id(self.viewer.model, mujoco.mjtObj.mjOBJ_CAMERA, cam_name)
        if cid < 0:
            return
        cam = self.viewer.camera
        cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        cam.fixedcamid = int(cid)
        cam.trackbodyid = -1
        self.viewer.camera_index = int(cid)
        self._cam_mode_label = label

    def _zoom_camera(self, factor: float) -> None:
        cam = self.viewer.camera
        if cam.type == mujoco.mjtCamera.mjCAMERA_FIXED:
            self._free_focus_body("aerial_funnel_unit", 1.0, 96.0, -16.0, "Free Move (Funnel)")
            cam = self.viewer.camera
        cam.distance = float(max(0.18, min(28.0, cam.distance * factor)))

    def _sync_led_color(self, snap: RouteBTelemetry) -> None:
        gid = mujoco.mj_name2id(self.viewer.model, mujoco.mjtObj.mjOBJ_GEOM, "latch_status_led")
        if gid < 0:
            return
        if not snap.latched:
            self.viewer.model.geom_rgba[gid] = [0.98, 0.16, 0.14, 1.0]
        elif not snap.proof_lift_passed:
            self.viewer.model.geom_rgba[gid] = [1.00, 0.74, 0.08, 1.0]
        else:
            self.viewer.model.geom_rgba[gid] = [0.10, 0.96, 0.36, 1.0]

    @studio_messages.handler
    def on_post_model(self, event: studio_messages.PostModelEvent) -> None:
        del event
        self.viewer.vis_options.geomgroup[3] = 0
        # Default to FREE camera focused on cargo/funnel so left-rotate + right-pan + scroll-zoom all work immediately!
        self._free_focus_body("cargo_load", 1.85, 108.0, -18.0, "Free Move (Unlocked)", z_off=0.65)

    @studio_messages.handler
    def on_telemetry(self, snap: RouteBTelemetry) -> None:
        self._tel = snap
        self._sync_led_color(snap)

    @studio_messages.handler
    def on_build_gui(self, event: studio_messages.BuildGuiEvent) -> None:
        del event
        if not self._open:
            return
        t = self._tel
        expanded, self._open = imgui.Begin("Route B: 4-Micro-Thruster Funnel###RouteBPanel", self._open)
        try:
            if not expanded:
                return

            # --- CAMERA CONTROLS (FREE MOVE UNLOCKED BY DEFAULT!) ---
            imgui.TextUnformatted(f"Camera : {self._cam_mode_label}")
            if imgui.Button("Free: Funnel (可自由平移)"):
                self._free_focus_body("aerial_funnel_unit", 1.05, 105.0, -16.0, "Free: Funnel (Unlocked)")
            imgui.SameLine()
            if imgui.Button("Free: Jaws (特写)"):
                self._free_focus_body("aerial_funnel_unit", 0.48, 95.0, -8.0, "Free: Jaws (Unlocked)", z_off=0.05)
            if imgui.Button("Free: Cargo & Straps"):
                self._free_focus_body("cargo_load", 1.45, 125.0, -22.0, "Free: Cargo (Unlocked)", z_off=0.35)
            imgui.SameLine()
            if imgui.Button("Free: Wide"):
                self._free_focus_body("cargo_load", 7.2, 95.0, -18.0, "Free: Wide (Unlocked)", z_off=0.8)

            if imgui.Button("Track Funnel (自动跟随)"):
                self._track_body("aerial_funnel_unit", 1.10, 105.0, -16.0, "Track Funnel (Locked Pan)")
            imgui.SameLine()
            if imgui.Button("Onboard Rim Cam (POV)"):
                self._set_fixed_cam("cam_onboard_rim", "Onboard Rim Cam (POV - Click Free to Unlock)")

            if imgui.Button("Zoom +"):
                self._zoom_camera(0.72)
            imgui.SameLine()
            if imgui.Button("Zoom -"):
                self._zoom_camera(1.38)
            imgui.SameLine()
            pause_label = "Resume" if self._paused else "Pause"
            if imgui.Button(pause_label):
                self._paused = not self._paused
                pstate = app_plugins.sim.PauseState.PAUSED if self._paused else app_plugins.sim.PauseState.RUNNING
                self.viewer.send_to_sim(studio_messages.RequestPauseEvent(pause_state=pstate))
            imgui.SameLine()
            if imgui.Button("Restart"):
                self.viewer.send_to_sim(RouteBControlEvent(reset_now=True))
            imgui.Separator()

            # --- STATUS & TELEMETRY ---
            imgui.TextUnformatted(f"Mode   : {t.preset_name}")
            imgui.TextUnformatted(f"Phase  : {t.phase_name}")
            if not t.latched:
                led_str = "RED (ARMED)"
            elif not t.proof_lift_passed:
                led_str = f"AMBER (30cm CHECK {t.proof_lift_hold_s:.2f}/1.00s)"
            else:
                led_str = "GREEN (LOCK VERIFIED)"
            imgui.TextUnformatted(f"LED    : {led_str}")
            latch_str = f"YES @ {t.latch_time_s:.2f}s" if t.latch_time_s > 0 else "WAITING"
            imgui.TextUnformatted(f"Time   : {t.sim_time_s:5.2f} s  |  Latch: {latch_str}")
            imgui.Separator()

            imgui.TextUnformatted("Live 30m Alignment & Safety Telemetry")
            imgui.TextUnformatted(f"  Funnel-to-Stem XY Err : {t.rad_err_mm:7.1f} mm")
            imgui.TextUnformatted(f"  Funnel-to-Stem Z Err  : {t.z_err_mm:+7.1f} mm")
            imgui.TextUnformatted(f"  4-Duct Thrust Output  : {t.thruster_n:5.2f} / {t.thruster_max_n:.0f} N (pk {t.peak_thruster_n:.2f} N)")
            imgui.TextUnformatted(f"  Proof-Lift Delta Z    : {t.proof_lift_delta_mm:+6.0f} mm ({'PASS' if t.proof_lift_passed else 'WAIT'})")
            imgui.TextUnformatted(f"  Tripod Tilt Angle     : {t.target_tilt_deg:6.2f} deg")
            imgui.TextUnformatted(f"  Cargo Altitude (Z)    : {t.cargo_z_m:6.2f} m ({t.cargo_mass_kg:.0f} kg)")
            imgui.Separator()

            imgui.TextUnformatted("1-Click Reliability & Gust Tests")
            if imgui.Button("M1: 5m/s Wind (15N Ducts)"):
                self._ui_thr, self._ui_wind, self._ui_tmax, self._ui_tilt = True, 1.6, 15.0, 0.0
                self.viewer.send_to_sim(RouteBControlEvent(preset="M1"))
            if imgui.Button("M2: 8m/s Gust + 6deg Slope"):
                self._ui_thr, self._ui_wind, self._ui_tmax, self._ui_tilt = True, 3.2, 15.0, 6.0
                self.viewer.send_to_sim(RouteBControlEvent(preset="M2"))
            if imgui.Button("M3: 11m/s Level-6 Gust (6.5N Wind!)"):
                self._ui_thr, self._ui_wind, self._ui_tmax, self._ui_tilt = True, 6.5, 15.0, 6.0
                self.viewer.send_to_sim(RouteBControlEvent(preset="M3"))
            if imgui.Button("B1: Ducts OFF (Top-UAV Only)"):
                self._ui_thr, self._ui_wind, self._ui_tilt = False, 1.6, 0.0
                self.viewer.send_to_sim(RouteBControlEvent(preset="B1"))
            imgui.SameLine()
            if imgui.Button("B5: Both OFF"):
                self._ui_thr, self._ui_wind, self._ui_tilt = False, 1.6, 0.0
                self.viewer.send_to_sim(RouteBControlEvent(preset="B5"))

            imgui.Separator()
            imgui.TextUnformatted("Custom Parameters")
            _, self._ui_thr = imgui.Checkbox("4 Horizontal Micro-Thrusters", self._ui_thr)
            _, self._ui_tmax = imgui.SliderFloat("Max Thrust (N)", self._ui_tmax, 4.0, 20.0)
            _, self._ui_mass = imgui.SliderFloat("Cargo Mass (kg)", self._ui_mass, 50.0, 200.0)
            _, self._ui_sway = imgui.SliderFloat("Init Sway (deg)", self._ui_sway, 0.0, 5.0)
            _, self._ui_wind = imgui.SliderFloat("Crosswind (N)", self._ui_wind, 0.0, 8.0)
            _, self._ui_tilt = imgui.SliderFloat("Ground Tilt (deg)", self._ui_tilt, 0.0, 15.0)
            ch_loop, self._ui_loop = imgui.Checkbox("Auto-Loop", self._ui_loop)
            if ch_loop:
                self.viewer.send_to_sim(RouteBControlEvent(auto_loop=self._ui_loop))

            if imgui.Button("Apply & Restart"):
                self.viewer.send_to_sim(
                    RouteBControlEvent(
                        reset_now=True,
                        cargo_mass_kg=self._ui_mass,
                        initial_sway_deg=self._ui_sway,
                        wind_force_n=self._ui_wind,
                        target_tilt_deg=self._ui_tilt,
                        thrusters_on=self._ui_thr,
                        thruster_max_n=self._ui_tmax,
                        antiswing_on=self._ui_anti,
                        descent_mps=self._ui_desc,
                        auto_loop=self._ui_loop,
                    )
                )
        finally:
            imgui.End()
