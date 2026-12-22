"""Shared cross-thread messages between AutoHookSimPlugin and AutoHookViewerPlugin."""

from dataclasses import dataclass
from mujoco.studio import messages as studio_messages


@dataclass(frozen=True)
class TelemetrySnapshot(studio_messages.Snapshot):
    """Live physics and state-machine telemetry streamed to the Studio UI."""

    phase_idx: int = 0
    phase_name: str = "0: Approach & Pendulum Sway"
    sim_time_s: float = 0.0
    cycle_time_s: float = 0.0
    drone_pull_n: float = 0.0
    peak_pull_during_align_n: float = 0.0
    disc_sway_mm: float = 0.0
    hook_ring_err_mm: float = 0.0
    bypass_ext_mm: float = 0.0
    jaw_open_deg: float = 42.0
    cargo_height_mm: float = 0.0
    cargo_mass_kg: float = 30.0
    initial_sway_mm: float = 160.0
    wind_force_n: float = 0.0
    auto_cycle: bool = True
    locked: bool = False


@dataclass(frozen=True)
class SimParamsEvent(studio_messages.Event):
    """Discrete UI command to adjust scenario parameters or restart a cycle."""

    reset_cycle: bool = False
    rebuild_model: bool = False
    initial_sway_mm: float | None = None
    cargo_mass_kg: float | None = None
    wind_force_n: float | None = None
    auto_cycle: bool | None = None
    jump_phase: int | None = None
