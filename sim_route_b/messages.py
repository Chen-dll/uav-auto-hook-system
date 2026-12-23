"""Shared cross-thread messages for Route B (30 m Funnel + 4 Horizontal Micro-Thrusters)."""

from dataclasses import dataclass
from mujoco.studio import messages as studio_messages


@dataclass(frozen=True)
class RouteBTelemetry(studio_messages.Snapshot):
    phase_idx: int = 0
    phase_name: str = "0. 30m Approach Sway"
    sim_time_s: float = 0.0
    rad_err_mm: float = 0.0
    z_err_mm: float = 0.0
    target_tilt_deg: float = 0.0
    swing_deg: float = 0.0
    thruster_n: float = 0.0
    peak_thruster_n: float = 0.0
    thruster_max_n: float = 15.0
    latch_time_s: float = -1.0
    proof_lift_passed: bool = False
    proof_lift_delta_mm: float = 0.0
    proof_lift_hold_s: float = 0.0
    cargo_z_m: float = 0.30
    cargo_mass_kg: float = 200.0
    wind_force_n: float = 1.6
    antiswing_on: bool = True
    thrusters_on: bool = True
    latched: bool = False
    auto_loop: bool = True
    preset_name: str = "M1: 4 Micro-Thrusters (Stock FC200 + 5m/s Wind)"


@dataclass(frozen=True)
class RouteBControlEvent(studio_messages.Event):
    reset_now: bool = False
    rebuild_model: bool = False
    preset: str | None = None
    cargo_mass_kg: float | None = None
    initial_sway_deg: float | None = None
    wind_force_n: float | None = None
    target_tilt_deg: float | None = None
    antiswing_on: bool | None = None
    thrusters_on: bool | None = None
    thruster_max_n: float | None = None
    descent_mps: float | None = None
    auto_loop: bool | None = None
