"""MuJoCo 4.2 scene builder for Route B (MJCF XML via MjSpec.from_string):
30 m Long-Line Heavy-Lift UAV (FC100/FC200) + Lightweight Vented Inverted-Cone
Auto-Latching Hook + Passive Folding High-Vis Orange Ground Target.

Coordinate conventions (world frame, meters):
- Ground plane at Z = 0.0
- Pickup cargo crate center at (X = 0.0, Y = 0.0), height 0.60 m (top at Z = 0.60 m)
- Ground folding orange target sits atop cargo: base at Z = 0.60 m, tripod hub at Z = 1.10 m,
  mushroom stem tip at Z = 1.32 m, latch neck center at Z = 1.265 m.
- UAV starts at Z = 31.85 m with L = 30.0 m taut sling -> funnel rim initially ~Z = 1.54 m.
- Drop-off zone at X = +12.0 m, Y = 0.0 m.
"""

from __future__ import annotations

import math
import numpy as np
import mujoco


SLING_LENGTH_M = 30.0
FUNNEL_RIM_RADIUS_M = 0.290       # Ø580 mm outer capture rim
FUNNEL_THROAT_RADIUS_M = 0.025    # Ø50 mm throat guiding Ø30 mm mushroom head
FUNNEL_HEIGHT_M = 0.260           # 260 mm vertical cone depth (~45 deg wall angle)
STEM_TIP_Z_LOCAL = 0.720          # Height of stem tip above cargo top
LATCH_NECK_Z_LOCAL = 0.665        # Height of latch neck center above cargo top
CARGO_HEIGHT_M = 0.600
CARGO_HALF_X = 0.450
CARGO_HALF_Y = 0.350
DROPOFF_X_M = 12.0


def _quat_str(R: np.ndarray) -> str:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R.ravel())
    return f"{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}"


def _build_funnel_xml(n_panels: int = 12) -> str:
    """Generate XML geoms for hollow 3D vented inverted funnel cone (Ø580 mm -> Ø50 mm)."""
    lines: list[str] = []
    z_top = -0.048
    z_bot = -0.308
    r_top = 0.028
    r_bot = FUNNEL_RIM_RADIUS_M
    dz = z_top - z_bot
    dr = r_bot - r_top
    slope_len = math.hypot(dr, dz)
    tilt_rad = math.atan2(dr, dz)
    r_mid = 0.5 * (r_top + r_bot)
    z_mid = 0.5 * (z_top + z_bot)

    col_half_w = 0.052
    col_half_t = 0.008

    # 12 seamless inner guide panels (low-friction real contact with mushroom stem)
    for i in range(n_panels):
        az = 2.0 * math.pi * i / n_panels
        ez = np.array([-math.sin(tilt_rad) * math.cos(az), -math.sin(tilt_rad) * math.sin(az), math.cos(tilt_rad)])
        ey = np.array([-math.sin(az), math.cos(az), 0.0])
        ex = np.cross(ey, ez)
        R = np.column_stack([ex, ey, ez])
        pos = np.array([r_mid * math.cos(az), r_mid * math.sin(az), z_mid]) + ex * col_half_t
        rgba = "0.16 0.20 0.25 0.90" if (i % 2 == 0) else "0.78 0.85 0.92 0.18"
        lines.append(
            f'            <geom name="funnel_col_panel_{i:02d}" type="box" '
            f'size="{col_half_t:.4f} {col_half_w:.4f} {0.5 * slope_len:.4f}" '
            f'pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}" quat="{_quat_str(R)}" '
            f'contype="2" conaffinity="4" friction="0.10 0.002 0.0005" '
            f'solref="0.008 1" solimp="0.92 0.98 0.001" mass="0.035" rgba="{rgba}"/>'
        )

    # 6 structural dark carbon-fiber exterior ribs
    for i in range(6):
        az = 2.0 * math.pi * i / 6
        ez = np.array([-math.sin(tilt_rad) * math.cos(az), -math.sin(tilt_rad) * math.sin(az), math.cos(tilt_rad)])
        ey = np.array([-math.sin(az), math.cos(az), 0.0])
        ex = np.cross(ey, ez)
        R = np.column_stack([ex, ey, ez])
        pos = np.array([r_mid * math.cos(az), r_mid * math.sin(az), z_mid]) + ex * 0.016
        lines.append(
            f'            <geom name="funnel_rib_vis_{i:02d}" type="box" '
            f'size="0.008 0.014 {0.5 * slope_len + 0.006:.4f}" '
            f'pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}" quat="{_quat_str(R)}" '
            f'contype="0" conaffinity="0" mass="0.045" rgba="0.12 0.14 0.18 1"/>'
        )

    # Bottom Ø580 mm safety bumper ring (12 segments)
    n_seg = 12
    for i in range(n_seg):
        a0 = 2.0 * math.pi * i / n_seg
        a1 = 2.0 * math.pi * (i + 1) / n_seg
        x0, y0 = r_bot * math.cos(a0), r_bot * math.sin(a0)
        x1, y1 = r_bot * math.cos(a1), r_bot * math.sin(a1)
        rgba = "0.95 0.62 0.08 1" if (i % 2 == 0) else "0.15 0.18 0.22 1"
        lines.append(
            f'            <geom name="funnel_rim_seg_{i:02d}" type="capsule" '
            f'fromto="{x0:.4f} {y0:.4f} {z_bot:.4f} {x1:.4f} {y1:.4f} {z_bot:.4f}" size="0.013" '
            f'contype="2" conaffinity="4" friction="0.12 0.002 0.0005" mass="0.025" rgba="{rgba}"/>'
        )
    return "\n".join(lines)


def _build_target_tripod_xml() -> str:
    """Generate XML geoms for passive 4-leg folding orange ground target."""
    lines: list[str] = []
    foot_r = 0.340
    hub_z = 0.500
    for i in range(4):
        az = math.radians(45 + 90 * i)
        fx, fy = foot_r * math.cos(az), foot_r * math.sin(az)
        hx, hy = 0.032 * math.cos(az), 0.032 * math.sin(az)
        lines.append(
            f'        <geom name="target_leg_{i}" type="capsule" '
            f'fromto="{fx:.4f} {fy:.4f} 0.015 {hx:.4f} {hy:.4f} {hub_z:.4f}" size="0.010" '
            f'contype="0" conaffinity="0" mass="0.14" rgba="0.18 0.21 0.25 1"/>'
        )
        # Orange high-vis triangular fabric panel
        az_mid = az + math.radians(45)
        px, py, pz = 0.175 * math.cos(az_mid), 0.175 * math.sin(az_mid), 0.245
        tilt_p = math.atan2(foot_r * math.cos(math.radians(45)) - 0.025, hub_z)
        ez = np.array([-math.sin(tilt_p) * math.cos(az_mid), -math.sin(tilt_p) * math.sin(az_mid), math.cos(tilt_p)])
        ey = np.array([-math.sin(az_mid), math.cos(az_mid), 0.0])
        ex = np.cross(ey, ez)
        R = np.column_stack([ex, ey, ez])
        lines.append(
            f'        <geom name="target_orange_panel_{i}" type="box" size="0.003 0.145 0.215" '
            f'pos="{px:.4f} {py:.4f} {pz:.4f}" quat="{_quat_str(R)}" '
            f'contype="0" conaffinity="0" mass="0.05" rgba="0.96 0.40 0.06 0.94"/>'
        )
        # Yellow cargo sling strap tying stem lug down to cargo corners
        sx, sy = 0.30 * math.cos(az), 0.24 * math.sin(az)
        lines.append(
            f'        <geom name="cargo_sling_strap_{i}" type="capsule" '
            f'fromto="0 0 0.45 {sx:.4f} {sy:.4f} 0.0" size="0.007" '
            f'contype="0" conaffinity="0" mass="0.04" rgba="0.90 0.82 0.20 1"/>'
        )
    return "\n".join(lines)


def build_mjcf_xml_route_b(
    cargo_mass_kg: float = 200.0,
    sling_length_m: float = SLING_LENGTH_M,
    target_tilt_deg: float = 0.0,
) -> str:
    uav_hover_z0 = 1.85 + sling_length_m
    tilt_rad = math.radians(target_tilt_deg)
    t_quat = f"{math.cos(0.5 * tilt_rad):.6f} 0 {math.sin(0.5 * tilt_rad):.6f} 0"

    # Build UAV rotor arms XML
    uav_arms = []
    for i, ang_deg in enumerate([45, 135, 225, 315]):
        ang = math.radians(ang_deg)
        ax, ay = 1.15 * math.cos(ang), 1.15 * math.sin(ang)
        uav_arms.append(
            f'      <geom name="uav_arm_{i}" type="capsule" fromto="0 0 0.02 {ax:.3f} {ay:.3f} 0.06" '
            f'size="0.038" contype="0" conaffinity="0" mass="2.0" rgba="0.22 0.25 0.30 1"/>'
        )
        uav_arms.append(
            f'      <geom name="uav_rotor_{i}" type="cylinder" size="0.68 0.012" pos="{ax:.3f} {ay:.3f} 0.12" '
            f'contype="0" conaffinity="0" mass="0.8" rgba="0.14 0.19 0.24 0.42"/>'
        )
    uav_arms_xml = "\n".join(uav_arms)

    return f"""<mujoco model="uav_route_b_funnel_autoloc">
  <compiler angle="radian" coordinate="local" autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" cone="pyramidal" iterations="80"/>

  <visual>
    <global offwidth="1280" offheight="720"/>
    <headlight diffuse="0.34 0.34 0.32" ambient="0.22 0.24 0.26" specular="0.14 0.14 0.14"/>
    <rgba haze="0.72 0.80 0.88 1"/>
    <map zfar="180"/>
    <quality shadowsize="2048"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.46 0.65 0.84" rgb2="0.82 0.88 0.94" width="512" height="512"/>
    <texture name="gnd_tex" type="2d" builtin="checker" rgb1="0.35 0.42 0.34" rgb2="0.30 0.37 0.29" width="512" height="512"/>
    <material name="mat_gnd" texture="gnd_tex" texrepeat="45 45" reflectance="0.03" roughness="0.95"/>
  </asset>

  <worldbody>
    <light name="sun_key" pos="10 -16 36" dir="-0.25 0.40 -0.88" directional="true" diffuse="0.58 0.56 0.52" castshadow="true"/>
    <light name="sky_fill" pos="-10 12 24" dir="0.3 -0.3 -0.9" directional="true" diffuse="0.20 0.22 0.26" castshadow="false"/>

    <geom name="terrain_ground" type="plane" size="65 65 0.1" material="mat_gnd" friction="0.85 0.01 0.001" contype="1" conaffinity="1"/>

    <!-- Pickup pad (X=0) & Drop-off pad (X=+12 m) -->
    <geom name="pickup_pad" type="cylinder" size="1.45 0.006" pos="0 0 0.003" rgba="0.20 0.26 0.32 1" contype="0" conaffinity="0"/>
    <geom name="pickup_ring" type="cylinder" size="1.56 0.003" pos="0 0 0.0015" rgba="0.95 0.65 0.12 1" contype="0" conaffinity="0"/>
    <geom name="dropoff_pad" type="cylinder" size="1.45 0.006" pos="{DROPOFF_X_M:.2f} 0 0.003" rgba="0.14 0.44 0.32 1" contype="0" conaffinity="0"/>
    <geom name="dropoff_ring" type="cylinder" size="1.56 0.003" pos="{DROPOFF_X_M:.2f} 0 0.0015" rgba="0.95 0.65 0.12 1" contype="0" conaffinity="0"/>

    <!-- ==================== 1. HEAVY-LIFT UAV (FC100/FC200, Z = 31.85 m) ==================== -->
    <body name="uav_carrier" pos="0 0 {uav_hover_z0:.3f}">
      <joint name="uav_x" type="slide" axis="1 0 0" range="-6.0 20.0" damping="120"/>
      <joint name="uav_y" type="slide" axis="0 1 0" range="-6.0 6.0" damping="120"/>
      <joint name="uav_z" type="slide" axis="0 0 1" range="-3.0 10.0" damping="140"/>
      <geom name="uav_hub" type="box" size="0.34 0.34 0.16" rgba="0.16 0.18 0.22 1" mass="65.0" contype="0" conaffinity="0"/>
      <geom name="uav_hood" type="box" size="0.26 0.22 0.08" pos="0 0 0.20" rgba="0.92 0.42 0.08 1" mass="2.0" contype="0" conaffinity="0"/>
{uav_arms_xml}
      <site name="uav_sling_anchor" pos="0 0 -0.18" size="0.04" rgba="0.95 0.78 0.15 1"/>

      <!-- ==================== 2. 30 m LONG SLING PENDULUM + LIGHTWEIGHT VENTED FUNNEL ==================== -->
      <body name="long_sling_30m" pos="0 0 -0.18">
        <joint name="sling_swing_y" type="hinge" axis="0 1 0" range="-0.95 0.95" damping="0.8"/>
        <joint name="sling_swing_x" type="hinge" axis="1 0 0" range="-0.95 0.95" damping="0.8"/>
        <geom name="sling_rope_vis" type="capsule" fromto="0 0 0 0 0 -{sling_length_m - 0.18:.3f}" size="0.011"
              rgba="0.96 0.76 0.12 1" mass="0.85" contype="0" conaffinity="0"/>

        <body name="aerial_funnel_unit" pos="0 0 -{sling_length_m - 0.18:.3f}">
          <joint name="funnel_pitch" type="hinge" axis="0 1 0" range="-0.75 0.75" damping="1.4" stiffness="2.8"/>
          <joint name="funnel_roll" type="hinge" axis="1 0 0" range="-0.75 0.75" damping="1.4" stiffness="2.8"/>
          <joint name="funnel_yaw" type="hinge" axis="0 0 1" range="-0.75 0.75" damping="0.6" stiffness="0.8"/>

          <geom name="b04_swivel_clevis" type="cylinder" size="0.022 0.036" pos="0 0 0.105" rgba="0.76 0.79 0.83 1" mass="0.30" contype="0" conaffinity="0"/>
          <geom name="b01_latch_housing" type="box" size="0.044 0.036 0.068" pos="0 0 0.012" rgba="0.16 0.46 0.76 1" mass="0.65" contype="0" conaffinity="0"/>
          <geom name="wireless_release_pod" type="box" size="0.024 0.016 0.032" pos="0 0.050 0.025" rgba="0.92 0.32 0.12 1" mass="0.14" contype="0" conaffinity="0"/>
          <geom name="funnel_top_collar" type="cylinder" size="0.059 0.012" pos="0 0 -0.046" rgba="0.22 0.25 0.30 1" mass="0.15" contype="0" conaffinity="0"/>
{_build_funnel_xml(12)}

          <!-- Dual Opposing 42CrMo Self-Latching Jaws -->
          <body name="b02_latch_jaw_left" pos="-0.028 0 0.015">
            <joint name="latch_jaw_left" type="hinge" axis="0 1 0" range="-0.05 0.65" damping="0.15"/>
            <geom name="b02_jaw_geom_left" type="box" size="0.011 0.016 0.032" pos="0.0118 0 -0.016" rgba="0.88 0.22 0.18 1" mass="0.16" contype="0" conaffinity="0"/>
          </body>
          <body name="b02_latch_jaw_right" pos="0.028 0 0.015">
            <joint name="latch_jaw_right" type="hinge" axis="0 -1 0" range="-0.05 0.65" damping="0.15"/>
            <geom name="b02_jaw_geom_right" type="box" size="0.011 0.016 0.032" pos="-0.0118 0 -0.016" rgba="0.88 0.22 0.18 1" mass="0.16" contype="0" conaffinity="0"/>
          </body>

          <site name="funnel_latch_center" pos="0 0 0" size="0.016" rgba="0.15 0.90 0.35 0.9"/>
          <site name="funnel_clevis_site" pos="0 0 0.12" size="0.015" rgba="0.95 0.85 0.15 0.9"/>
        </body>
      </body>
    </body>

    <!-- ==================== 3. CARGO + PASSIVE FOLDING ORANGE TARGET ==================== -->
    <body name="cargo_load" pos="0 0 {0.5 * CARGO_HEIGHT_M:.3f}">
      <freejoint name="cargo_free"/>
      <geom name="cargo_crate_geom" type="box" size="{CARGO_HALF_X:.3f} {CARGO_HALF_Y:.3f} {0.5 * CARGO_HEIGHT_M:.3f}"
            rgba="0.62 0.46 0.29 1" mass="{cargo_mass_kg:.2f}" friction="0.85 0.01 0.001" contype="1" conaffinity="1"/>
      <geom name="cargo_strap_l" type="box" size="0.025 {CARGO_HALF_Y + 0.004:.3f} {0.5 * CARGO_HEIGHT_M + 0.004:.3f}"
            pos="-0.30 0 0" rgba="0.22 0.24 0.28 1" mass="0.2" contype="0" conaffinity="0"/>
      <geom name="cargo_strap_r" type="box" size="0.025 {CARGO_HALF_Y + 0.004:.3f} {0.5 * CARGO_HEIGHT_M + 0.004:.3f}"
            pos="0.30 0 0" rgba="0.22 0.24 0.28 1" mass="0.2" contype="0" conaffinity="0"/>

      <body name="folding_orange_target" pos="0 0 {0.5 * CARGO_HEIGHT_M:.3f}" quat="{t_quat}">
        <joint name="target_tip_x" type="hinge" axis="1 0 0" range="-0.55 0.55" stiffness="28" damping="3.5"/>
        <joint name="target_tip_y" type="hinge" axis="0 1 0" range="-0.55 0.55" stiffness="28" damping="3.5"/>
{_build_target_tripod_xml()}
        <geom name="b05_stem_hub" type="cylinder" size="0.034 0.025" pos="0 0 0.500" rgba="0.26 0.28 0.32 1" mass="0.18" contype="0" conaffinity="0"/>
        <geom name="b05_stem_neck" type="capsule" fromto="0 0 0.500 0 0 {LATCH_NECK_Z_LOCAL + 0.018:.4f}" size="0.009"
              rgba="0.78 0.82 0.86 1" mass="0.15" contype="4" conaffinity="2" friction="0.10 0.002 0.0005"/>
        <geom name="b05_mushroom_head" type="sphere" size="0.0155" pos="0 0 {STEM_TIP_Z_LOCAL - 0.016:.4f}"
              rgba="0.96 0.84 0.16 1" mass="0.12" contype="4" conaffinity="2" friction="0.08 0.002 0.0005" solref="0.008 1"/>
        <site name="target_latch_neck" pos="0 0 {LATCH_NECK_Z_LOCAL:.4f}" size="0.014" rgba="0.98 0.25 0.15 0.9"/>
      </body>
    </body>

    <!-- Studio Cameras -->
    <camera name="cam_wide" pos="5.5 -14.8 4.8" xyaxes="1 0 0 0 0.18 0.98" fovy="46"/>
    <camera name="cam_dock" pos="0.0 -2.35 1.48" xyaxes="1 0 0 0 0.08 0.997" fovy="42"/>
  </worldbody>

  <equality>
    <connect name="auto_latch_lock" site1="funnel_latch_center" site2="target_latch_neck"
             active="false" solref="0.006 1" solimp="0.96 0.995 0.0005"/>
  </equality>

  <actuator>
    <position name="act_uav_x" joint="uav_x" kp="12000" kv="2200" forcerange="-20000 20000"/>
    <position name="act_uav_y" joint="uav_y" kp="12000" kv="2200" forcerange="-20000 20000"/>
    <position name="act_uav_z" joint="uav_z" kp="14000" kv="2400" forcerange="-24000 24000"/>
    <position name="act_jaw_left" joint="latch_jaw_left" kp="35" kv="3" forcerange="-25 25"/>
    <position name="act_jaw_right" joint="latch_jaw_right" kp="35" kv="3" forcerange="-25 25"/>
  </actuator>
</mujoco>
"""


def build_spec_route_b(
    cargo_mass_kg: float = 200.0,
    sling_length_m: float = SLING_LENGTH_M,
    target_tilt_deg: float = 0.0,
) -> mujoco.MjSpec:
    xml = build_mjcf_xml_route_b(
        cargo_mass_kg=cargo_mass_kg,
        sling_length_m=sling_length_m,
        target_tilt_deg=target_tilt_deg,
    )
    return mujoco.MjSpec.from_string(xml)
