"""Viewer-thread Dear ImGui dashboard for the Heavy-Lift UAV Auto-Hooking Simulation."""

from __future__ import annotations

from mujoco.studio import messages as studio_messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

from messages import SimParamsEvent, TelemetrySnapshot

imgui = app_plugins.imgui


class AutoHookViewerPlugin(plugin.ViewerPlugin):
    """Interactive parameter controls & live safety telemetry panel."""

    _telemetry: TelemetrySnapshot = TelemetrySnapshot()
    _ui_sway_mm: float = 160.0
    _ui_mass_kg: float = 30.0
    _ui_wind_n: float = 2.0
    _ui_auto: bool = True
    _window_open: bool = True

    @studio_messages.handler
    def on_telemetry(self, snap: TelemetrySnapshot) -> None:
        self._telemetry = snap

    @studio_messages.handler
    def on_build_gui(self, event: studio_messages.BuildGuiEvent) -> None:
        del event
        if not self._window_open:
            return
        t = self._telemetry
        expanded, self._window_open = imgui.Begin(
            "UAV Auto-Hook Control & Telemetry###UavAutoHookPanel", self._window_open
        )
        try:
            if not expanded:
                return
            imgui.TextUnformatted(f"Phase : {t.phase_name}")
            imgui.TextUnformatted(f"Time  : {t.cycle_time_s:5.2f} s   |   Locked: {'YES' if t.locked else 'NO'}")
            imgui.Separator()

            imgui.TextUnformatted("Safety & Alignment Telemetry")
            imgui.TextUnformatted(f"  Disc Sway Offset       : {t.disc_sway_mm:6.2f} mm")
            imgui.TextUnformatted(f"  Hook-to-Ring Error     : {t.hook_ring_err_mm:6.2f} mm")
            imgui.TextUnformatted(f"  Parallel Bypass Slack  : {t.bypass_ext_mm:6.1f} mm")
            imgui.TextUnformatted(f"  Handcuff Jaw Opening   : {t.jaw_open_deg:5.1f} deg")
            imgui.TextUnformatted(f"  Drone Tether Tension   : {t.drone_pull_n:6.1f} N")
            imgui.TextUnformatted(f"  Peak Align Pull Delta  : {t.peak_pull_during_align_n:5.1f} N")
            imgui.TextUnformatted(f"  Cargo Lift Height      : {t.cargo_height_mm:6.1f} mm ({t.cargo_mass_kg:.0f} kg)")
            imgui.Separator()

            imgui.TextUnformatted("Scenario Controls")
            _, self._ui_sway_mm = imgui.SliderFloat("Initial Sway (mm)", self._ui_sway_mm, 0.0, 250.0)
            _, self._ui_mass_kg = imgui.SliderFloat("Cargo Mass (kg)", self._ui_mass_kg, 5.0, 200.0)
            _, self._ui_wind_n = imgui.SliderFloat("Wind Gust (N)", self._ui_wind_n, 0.0, 15.0)
            changed_auto, self._ui_auto = imgui.Checkbox("Auto-Loop Cycle", self._ui_auto)
            if changed_auto:
                self.viewer.send_to_sim(SimParamsEvent(auto_cycle=self._ui_auto))

            if imgui.Button("Apply & Restart"):
                self.viewer.send_to_sim(
                    SimParamsEvent(
                        reset_cycle=True,
                        initial_sway_mm=self._ui_sway_mm,
                        cargo_mass_kg=self._ui_mass_kg,
                        wind_force_n=self._ui_wind_n,
                        auto_cycle=self._ui_auto,
                    )
                )
            imgui.SameLine()
            if imgui.Button("30kg Lab Demo"):
                self._ui_mass_kg = 30.0
                self._ui_sway_mm = 160.0
                self._ui_wind_n = 2.0
                self.viewer.send_to_sim(
                    SimParamsEvent(reset_cycle=True, initial_sway_mm=160.0, cargo_mass_kg=30.0, wind_force_n=2.0)
                )
            imgui.SameLine()
            if imgui.Button("200kg SouthGrid"):
                self._ui_mass_kg = 200.0
                self._ui_sway_mm = 220.0
                self._ui_wind_n = 8.0
                self.viewer.send_to_sim(
                    SimParamsEvent(reset_cycle=True, initial_sway_mm=220.0, cargo_mass_kg=200.0, wind_force_n=8.0)
                )
        finally:
            imgui.End()
