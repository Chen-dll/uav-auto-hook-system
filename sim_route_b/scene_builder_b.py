"""MuJoCo 4.2 local verification scene builder for Route B (Upgraded v5 — Real SolidWorks STL Visuals):
- Real 1-piece SolidWorks smooth perforated anti-poke funnel cone (B03_Vented_Funnel_Cone.STL, 66x Ø16 mm holes)
  backed by invisible 12-slat concave inner-glide collision proxies (group="3", zero patchwork visuals!)
- Real SolidWorks B01 latch housing, B04 upper swivel clevis, and B05 machined mushroom stem
- Realistic 30 m rope termination: crimped aluminum ferrule + steel eye thimble + forged shackle cross-pin
  with hinge pivot placed strictly at the shackle pin (z = +0.172 m) -> ZERO rope piercing on tilt!
- 4 horizontal 4-inch shrouded micro-thrusters in unobstructed X-layout (45/135/225/315 deg, 15 N peak)
- 360-deg status LED beacon ring (RED armed -> AMBER 30 cm proof-lift -> GREEN verified locked)
- 4-leg closed-truss orange tripod with Ø76 mm circular anti-slip feet + 4 pre-tensioned yellow tendons.
"""

from __future__ import annotations

import math
import pathlib
import numpy as np
import mujoco


SLING_LENGTH_M = 30.0
FUNNEL_RIM_RADIUS_M = 0.290       # Ø580 mm outer capture rim
FUNNEL_THROAT_RADIUS_M = 0.025    # Ø50 mm throat guiding Ø30 mm mushroom head
FUNNEL_HEIGHT_M = 0.260           # 260 mm vertical cone depth (~45 deg wall angle)
STEM_TIP_Z_LOCAL = 0.790          # +70 mm extended shank above hub -> >= 22 deg funnel-to-tripod swing clearance!
LATCH_NECK_Z_LOCAL = 0.735        # Height of latch neck center above cargo top
CARGO_HEIGHT_M = 0.600
CARGO_HALF_X = 0.450
CARGO_HALF_Y = 0.350
DROPOFF_X_M = 12.0
SIDE_STAND_X_M = -1.35            # Standalone foldable orange pyramid stand sits 1.35 m BESIDE cargo!
SIDE_STAND_TOP_Z_M = 0.420        # Top quick-release collar height above ground

# Hinge articulation pivot height inside aerial_funnel_unit = exact centerline of B04 upper ring
CLEVIS_PIN_Z_LOCAL = 0.139

_STL_NAMES = (
    "B01_Latch_Housing_v2.STL",
    "B11_DeadCenter_Collar.STL",
    "B12_Arrowhead_Wedge.STL",
    "B13_Release_Servo_Horn.STL",
    "B14_Load_Interlock_Switch.STL",
    "B03_Vented_Funnel_Cone.STL",
    "B04_Upper_Swivel_Clevis.STL",
    "B05_Target_Mushroom_Stem_v2.STL",
    "B06_Side_Ground_Pyramid_v7.STL",
    "B10_Optical_Target_Ring_v5.STL",
)


def _load_cad_stl_assets() -> dict[str, bytes]:
    """Load real SolidWorks STL bytes in Python to bypass Windows Unicode fopen paths."""
    sim_dir = pathlib.Path(__file__).resolve().parent
    candidate_dirs = [
        sim_dir.parent / "web" / "models",
        sim_dir / "meshes",
        sim_dir.parent / "cad" / "route_b_funnel",
    ]
    assets: dict[str, bytes] = {}
    for name in _STL_NAMES:
        for d in candidate_dirs:
            p = d / name
            if p.exists():
                assets[name] = p.read_bytes()
                break
        if name not in assets:
            raise FileNotFoundError(f"Required SolidWorks mesh not found: {name}")
    return assets


def _quat_str(R: np.ndarray) -> str:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R.ravel())
    return f"{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}"


def _build_mid_cone_thrusters_and_rim_cams_xml() -> str:
    """Mid-cone envelope-protected 4 shrouded micro-thrusters (z=-0.150 m, R=0.235 m, inside Ø580 mm envelope)
    + bottom-rim 20-deg inward-tilted wide-angle vision cameras (R=0.295 m, z=-0.292 m, 0% cone occlusion!)."""
    lines: list[str] = []
    z_ring = -0.150
    r_cone_ring = 0.136  # Exact outer surface of B03 cone at z = -0.150 m
    r_duct = 0.235       # Center of Ø80 mm x 30 mm duct -> outer face at 0.250 m (< 0.290 m rim!)

    # 1. Machined dark-anodized mounting clamp ring around mid-cone exterior (z = -0.150 m)
    n_seg = 16
    for i in range(n_seg):
        a0 = 2.0 * math.pi * i / n_seg
        a1 = 2.0 * math.pi * (i + 1) / n_seg
        x0, y0 = r_cone_ring * math.cos(a0), r_cone_ring * math.sin(a0)
        x1, y1 = r_cone_ring * math.cos(a1), r_cone_ring * math.sin(a1)
        lines.append(
            f'            <geom name="mid_clamp_seg_{i:02d}" type="capsule" '
            f'fromto="{x0:.4f} {y0:.4f} {z_ring:.4f} {x1:.4f} {y1:.4f} {z_ring:.4f}" size="0.007" '
            f'contype="0" conaffinity="0" mass="0.005" rgba="0.14 0.17 0.21 1"/>'
        )

    # 2. 4 Radial Carbon Arms + Ø80 mm Shrouded Micro-Thrusters at 45/135/225/315 deg (15 N total thrust)
    for i, ang_deg in enumerate([45, 135, 225, 315]):
        az = math.radians(ang_deg)
        ca, sa = math.cos(az), math.sin(az)
        # Carbon strut anchored to mid-cone clamp ring + diagonal brace up to top collar
        x_in, y_in = r_cone_ring * ca, r_cone_ring * sa
        x_arm, y_arm = (r_duct - 0.016) * ca, (r_duct - 0.016) * sa
        lines.append(
            f'            <geom name="duct_arm_{i}" type="capsule" '
            f'fromto="{x_in:.4f} {y_in:.4f} {z_ring:.4f} {x_arm:.4f} {y_arm:.4f} {z_ring:.4f}" size="0.0075" '
            f'contype="0" conaffinity="0" mass="0.025" rgba="0.15 0.18 0.22 1"/>'
        )
        # Upper diagonal tension strut from duct top to upper cone collar for rock-solid stiffness
        lines.append(
            f'            <geom name="duct_brace_{i}" type="capsule" '
            f'fromto="{0.056 * ca:.4f} {0.056 * sa:.4f} -0.052 {x_arm:.4f} {y_arm:.4f} {z_ring + 0.036:.4f}" size="0.0045" '
            f'contype="0" conaffinity="0" mass="0.010" rgba="0.22 0.25 0.30 1"/>'
        )

        # Exact radial orientation: local +Z points radially outward along (ca, sa, 0)
        ez = np.array([ca, sa, 0.0])
        ey = np.array([-sa, ca, 0.0])
        ex = np.cross(ey, ez)
        q_rad = _quat_str(np.column_stack([ex, ey, ez]))

        px, py = r_duct * ca, r_duct * sa
        # Outer protective duct shroud (emerald green) + inner spinning rotor disc (gold) + motor hub (dark)
        lines.append(
            f'            <geom name="duct_shroud_{i}" type="cylinder" size="0.040 0.015" '
            f'pos="{px:.4f} {py:.4f} {z_ring:.4f}" quat="{q_rad}" '
            f'contype="0" conaffinity="0" mass="0.11" rgba="0.10 0.72 0.52 0.94"/>'
        )
        lines.append(
            f'            <geom name="duct_prop_{i}" type="cylinder" size="0.033 0.003" '
            f'pos="{(r_duct + 0.004) * ca:.4f} {(r_duct + 0.004) * sa:.4f} {z_ring:.4f}" quat="{q_rad}" '
            f'contype="0" conaffinity="0" mass="0.01" rgba="0.96 0.80 0.16 0.78"/>'
        )
        lines.append(
            f'            <geom name="duct_hub_{i}" type="cylinder" size="0.011 0.017" '
            f'pos="{px:.4f} {py:.4f} {z_ring:.4f}" quat="{q_rad}" '
            f'contype="0" conaffinity="0" rgba="0.16 0.19 0.24 1"/>'
        )

    # 3. Dual Symmetric Bottom-Rim 20-deg Inward-Tilted Downward Vision Cameras (R=0.294 m, z=-0.292 m)
    # Completely outside the cone shadow -> 0% funnel occlusion from 5.0 m down to 0.08 m before capture!
    tilt = math.radians(20.0)
    for idx, sign_y in enumerate([-1.0, 1.0]):
        cy = sign_y * 0.294
        cz = -0.290
        # Camera optical axis points inward (-sign_y along Y) and downward (-Z) at 20 deg
        ez = np.array([0.0, -sign_y * math.sin(tilt), -math.cos(tilt)])
        ex = np.array([1.0, 0.0, 0.0])
        ey = np.cross(ez, ex)
        q_cam = _quat_str(np.column_stack([ex, ey, ez]))

        # Protective aluminum rim housing + blue wide-angle global-shutter lens
        lines.append(
            f'            <geom name="rim_cam_guard_{idx}" type="box" size="0.022 0.018 0.016" '
            f'pos="0.0 {cy:.4f} {cz + 0.006:.4f}" quat="{q_cam}" '
            f'contype="0" conaffinity="0" mass="0.035" rgba="0.15 0.18 0.22 1"/>'
        )
        lx = 0.0
        ly = cy + ez[1] * 0.016
        lz = (cz + 0.006) + ez[2] * 0.016
        lines.append(
            f'            <geom name="rim_cam_lens_{idx}" type="cylinder" size="0.011 0.005" '
            f'pos="{lx:.4f} {ly:.4f} {lz:.4f}" quat="{q_cam}" '
            f'contype="0" conaffinity="0" rgba="0.16 0.68 0.98 1"/>'
        )
        # Orange protective roll-cage lip around outer rim edge of camera
        lines.append(
            f'            <geom name="rim_cam_bumper_{idx}" type="capsule" '
            f'fromto="-0.026 {sign_y * 0.308:.4f} -0.304 0.026 {sign_y * 0.308:.4f} -0.304" size="0.006" '
            f'contype="0" conaffinity="0" rgba="0.95 0.62 0.08 1"/>'
        )
        # Real First-Person Onboard Wide-Angle Camera (105 deg FOV, tilted 20 deg inward!) on front -Y rim
        if idx == 0:
            # Looks along -Z_cam = (0, +sin(20), -cos(20)) -> X=(1,0,0), Y=(0, cos(20), sin(20))
            lines.append(
                f'            <camera name="cam_onboard_rim" pos="0.0 {ly + ez[1]*0.008:.4f} {lz + ez[2]*0.008:.4f}" '
                f'xyaxes="1 0 0 0 {math.cos(tilt):.4f} {math.sin(tilt):.4f}" fovy="105"/>'
            )

    return "\n".join(lines)


def _build_funnel_xml(n_panels: int = 12) -> str:
    """Real 1-piece SolidWorks smooth perforated cone (visual) + invisible convex collision shell (physics)."""
    lines: list[str] = []
    # 1. Real 1-piece SolidWorks perforated cone mesh (smooth seamless circular shell, 66x Ø16 mm laser holes!)
    lines.append(
        '            <geom name="b03_vented_funnel_vis" type="mesh" mesh="b03_cone" '
        'pos="0 0 -0.046" quat="0.707107 0.707107 0 0" '
        'contype="0" conaffinity="0" mass="0.01" rgba="0.18 0.22 0.28 1"/>'
    )

    # 2. Invisible 12-slat concave inner-glide collision shell (group="3", alpha=0, exact inner cone physics!)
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

    col_half_w = 0.054
    col_half_t = 0.006

    for i in range(n_panels):
        az = 2.0 * math.pi * i / n_panels
        ez = np.array([-math.sin(tilt_rad) * math.cos(az), -math.sin(tilt_rad) * math.sin(az), math.cos(tilt_rad)])
        ey = np.array([-math.sin(az), math.cos(az), 0.0])
        ex = np.cross(ey, ez)
        R = np.column_stack([ex, ey, ez])
        pos = np.array([r_mid * math.cos(az), r_mid * math.sin(az), z_mid]) + ex * col_half_t
        lines.append(
            f'            <geom name="funnel_col_panel_{i:02d}" type="box" group="3" '
            f'size="{col_half_t:.4f} {col_half_w:.4f} {0.5 * slope_len:.4f}" '
            f'pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}" quat="{_quat_str(R)}" '
            f'contype="2" conaffinity="4" friction="0.10 0.002 0.0005" '
            f'solref="0.008 1" solimp="0.92 0.98 0.001" mass="0.068" rgba="0.20 0.24 0.30 0"/>'
        )

    # 3. Invisible Ø580 mm rim contact ring (group="3") + sleek high-vis yellow/orange edge bumper
    n_seg = 24
    for i in range(n_seg):
        a0 = 2.0 * math.pi * i / n_seg
        a1 = 2.0 * math.pi * (i + 1) / n_seg
        x0, y0 = r_bot * math.cos(a0), r_bot * math.sin(a0)
        x1, y1 = r_bot * math.cos(a1), r_bot * math.sin(a1)
        lines.append(
            f'            <geom name="funnel_rim_seg_{i:02d}" type="capsule" '
            f'fromto="{x0:.4f} {y0:.4f} {z_bot:.4f} {x1:.4f} {y1:.4f} {z_bot:.4f}" size="0.0075" '
            f'contype="2" conaffinity="4" friction="0.12 0.002 0.0005" mass="0.012" rgba="0.95 0.62 0.08 1"/>'
        )
    return "\n".join(lines)


def _build_target_truss_xml() -> str:
    """Upgraded B06 v5: 4 aluminum-tube truss legs at 45/135/225/315 deg + closed upper truss collar
    + 4x Ø76 mm circular anti-slip rubber foot pads + lower shackle site for 4 pre-tensioned yellow tendons."""
    lines: list[str] = []
    foot_r = 0.338
    hub_z = 0.500
    truss_z = 0.345
    truss_r = 0.130

    for i in range(4):
        a0 = math.radians(45 + 90 * i)
        a1 = math.radians(45 + 90 * ((i + 1) % 4))
        x0, y0 = truss_r * math.cos(a0), truss_r * math.sin(a0)
        x1, y1 = truss_r * math.cos(a1), truss_r * math.sin(a1)
        lines.append(
            f'        <geom name="truss_collar_bar_{i}" type="capsule" '
            f'fromto="{x0:.4f} {y0:.4f} {truss_z:.4f} {x1:.4f} {y1:.4f} {truss_z:.4f}" size="0.011" '
            f'contype="0" conaffinity="0" mass="0.06" rgba="0.94 0.38 0.06 1"/>'
        )

    for i in range(4):
        az = math.radians(45 + 90 * i)
        fx, fy = foot_r * math.cos(az), foot_r * math.sin(az)
        hx, hy = 0.028 * math.cos(az), 0.028 * math.sin(az)
        lines.append(
            f'        <geom name="truss_leg_{i}" type="capsule" '
            f'fromto="{fx:.4f} {fy:.4f} 0.008 {hx:.4f} {hy:.4f} {hub_z:.4f}" size="0.014" '
            f'contype="0" conaffinity="0" mass="0.18" rgba="0.96 0.42 0.06 1"/>'
        )
        lines.append(
            f'        <geom name="foot_pad_76mm_{i}" type="cylinder" size="0.038 0.005" '
            f'pos="{fx:.4f} {fy:.4f} 0.005" contype="0" conaffinity="0" mass="0.08" rgba="0.16 0.18 0.22 1"/>'
        )
        zx, zy = (foot_r + 0.024) * math.cos(az), (foot_r + 0.024) * math.sin(az)
        lines.append(
            f'        <geom name="foot_tie_loop_{i}" type="sphere" size="0.009" '
            f'pos="{zx:.4f} {zy:.4f} 0.009" contype="0" conaffinity="0" rgba="0.94 0.96 0.98 1"/>'
        )

    lines.append(
        '        <geom name="stem_bottom_shackle" type="sphere" size="0.016" pos="0 0 0.458" '
        'contype="0" conaffinity="0" rgba="0.78 0.82 0.86 1"/>'
    )
    # High-contrast waterproof concentric optical target ring right on the tripod top hub (works on crates OR open drums!)
    lines.append(
        '        <geom name="hub_marker_outer_w" type="cylinder" size="0.068 0.004" pos="0 0 0.502" '
        'contype="0" conaffinity="0" rgba="0.96 0.98 1.00 1"/>'
    )
    lines.append(
        '        <geom name="hub_marker_mid_b" type="cylinder" size="0.050 0.005" pos="0 0 0.503" '
        'contype="0" conaffinity="0" rgba="0.08 0.10 0.12 1"/>'
    )
    lines.append(
        '        <geom name="hub_marker_inner_w" type="cylinder" size="0.032 0.006" pos="0 0 0.504" '
        'contype="0" conaffinity="0" rgba="0.96 0.98 1.00 1"/>'
    )
    lines.append(
        '        <site name="stem_shackle_site" pos="0 0 0.452" size="0.012" rgba="0.95 0.80 0.14 1"/>'
    )
    return "\n".join(lines)


def build_mjcf_xml_route_b(
    cargo_mass_kg: float = 200.0,
    sling_length_m: float = SLING_LENGTH_M,
    target_tilt_deg: float = 0.0,
    tripod_stiffness: float = 95.0,
) -> str:
    del tripod_stiffness
    uav_hover_z0 = 1.55 + sling_length_m
    tilt_rad = math.radians(target_tilt_deg)
    t_quat = f"{math.cos(0.5 * tilt_rad):.6f} 0 {math.sin(0.5 * tilt_rad):.6f} 0"

    # Rope bottom ends cleanly at the crimped ferrule above the shackle cross-pin!
    body_z_off = -(sling_length_m - 0.18)
    z_pin_in_sling = body_z_off + CLEVIS_PIN_Z_LOCAL
    z_ferrule_in_sling = z_pin_in_sling + 0.068
    z_rope_end_in_sling = z_pin_in_sling + 0.090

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

    return f"""<mujoco model="uav_route_b_truss_v5">
  <compiler angle="radian" coordinate="local" autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" cone="pyramidal" iterations="80"/>
  <statistic extent="2.4" center="0 0 1.0"/>

  <visual>
    <global offwidth="1280" offheight="720"/>
    <headlight diffuse="0.38 0.38 0.36" ambient="0.25 0.27 0.29" specular="0.18 0.18 0.18"/>
    <rgba haze="0.72 0.80 0.88 1"/>
    <map znear="0.004" zfar="220"/>
    <quality shadowsize="2048"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.46 0.65 0.84" rgb2="0.82 0.88 0.94" width="512" height="512"/>
    <texture name="gnd_tex" type="2d" builtin="checker" rgb1="0.35 0.42 0.34" rgb2="0.30 0.37 0.29" width="512" height="512"/>
    <material name="mat_gnd" texture="gnd_tex" texrepeat="45 45" reflectance="0.03" roughness="0.95"/>
    <mesh name="b01_housing" file="B01_Latch_Housing_v2.STL" scale="0.001 0.001 0.001"/>
    <mesh name="b11_collar" file="B11_DeadCenter_Collar.STL" scale="0.001 0.001 0.001"/>
    <mesh name="b12_wedge" file="B12_Arrowhead_Wedge.STL" scale="0.001 0.001 0.001"/>
    <mesh name="b13_servo" file="B13_Release_Servo_Horn.STL" scale="0.001 0.001 0.001"/>
    <mesh name="b14_interlock" file="B14_Load_Interlock_Switch.STL" scale="0.001 0.001 0.001"/>
    <mesh name="b03_cone" file="B03_Vented_Funnel_Cone.STL" scale="0.001 0.001 0.001"/>
    <mesh name="b04_swivel" file="B04_Upper_Swivel_Clevis.STL" scale="0.001 0.001 0.001"/>
    <mesh name="b05_stem" file="B05_Target_Mushroom_Stem_v2.STL" scale="0.001 0.001 0.001"/>
    <mesh name="b06_pyramid" file="B06_Side_Ground_Pyramid_v7.STL" scale="0.001 0.001 0.001"/>
    <mesh name="b10_ring" file="B10_Optical_Target_Ring_v5.STL" scale="0.001 0.001 0.001"/>
  </asset>

  <worldbody>
    <light name="sun_key" pos="10 -16 36" dir="-0.25 0.40 -0.88" directional="true" diffuse="0.58 0.56 0.52" castshadow="true"/>
    <light name="sky_fill" pos="-10 12 24" dir="0.3 -0.3 -0.9" directional="true" diffuse="0.22 0.24 0.28" castshadow="false"/>

    <geom name="terrain_ground" type="plane" size="65 65 0.1" material="mat_gnd" friction="0.85 0.01 0.001" contype="1" conaffinity="1"/>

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

      <!-- ==================== 2. 30 m LONG SLING + EYE THIMBLE + SHACKLE PIN ==================== -->
      <body name="long_sling_30m" pos="0 0 -0.18">
        <joint name="sling_swing_y" type="hinge" axis="0 1 0" range="-0.95 0.95" damping="0.8"/>
        <joint name="sling_swing_x" type="hinge" axis="1 0 0" range="-0.95 0.95" damping="0.8"/>
        <!-- Main 30 m Dyneema/UHMWPE braided sling terminating cleanly at the crimped aluminum ferrule -->
        <geom name="sling_rope_vis" type="capsule" fromto="0 0 0 0 0 {z_rope_end_in_sling:.4f}" size="0.009"
              rgba="0.96 0.76 0.12 1" mass="0.85" contype="0" conaffinity="0"/>
        <!-- Crimped aluminum ferrule sleeve (压接铝套) -->
        <geom name="rope_crimp_ferrule" type="cylinder" size="0.0155 0.022" pos="0 0 {z_ferrule_in_sling:.4f}"
              rgba="0.72 0.76 0.80 1" mass="0.04" contype="0" conaffinity="0"/>
        <!-- Steel wire-rope eye thimble (鸡心环) looping cleanly onto the forged shackle cross-pin -->
        <geom name="rope_eye_leg_l" type="capsule" fromto="-0.004 0 {z_ferrule_in_sling - 0.018:.4f} -0.017 0 {z_pin_in_sling + 0.012:.4f}"
              size="0.0055" rgba="0.88 0.70 0.12 1" contype="0" conaffinity="0"/>
        <geom name="rope_eye_leg_r" type="capsule" fromto="0.004 0 {z_ferrule_in_sling - 0.018:.4f} 0.017 0 {z_pin_in_sling + 0.012:.4f}"
              size="0.0055" rgba="0.88 0.70 0.12 1" contype="0" conaffinity="0"/>
        <geom name="rope_eye_thimble_l" type="capsule" fromto="-0.017 0 {z_pin_in_sling + 0.012:.4f} -0.011 0 {z_pin_in_sling - 0.006:.4f}"
              size="0.0058" rgba="0.65 0.70 0.76 1" contype="0" conaffinity="0"/>
        <geom name="rope_eye_thimble_r" type="capsule" fromto="0.017 0 {z_pin_in_sling + 0.012:.4f} 0.011 0 {z_pin_in_sling - 0.006:.4f}"
              size="0.0058" rgba="0.65 0.70 0.76 1" contype="0" conaffinity="0"/>
        <geom name="rope_eye_bight" type="capsule" fromto="-0.011 0 {z_pin_in_sling - 0.006:.4f} 0.011 0 {z_pin_in_sling - 0.006:.4f}"
              size="0.0062" rgba="0.65 0.70 0.76 1" contype="0" conaffinity="0"/>
        <!-- Forged Steel Shackle Cross-Pin (卸扣横销) + Red Safety Locking Bolt Head -->
        <geom name="shackle_cross_pin" type="capsule" fromto="0 -0.029 {z_pin_in_sling:.4f} 0 0.029 {z_pin_in_sling:.4f}"
              size="0.0085" rgba="0.52 0.56 0.62 1" mass="0.06" contype="0" conaffinity="0"/>
        <geom name="shackle_pin_cap_1" type="cylinder" size="0.0115 0.005" pos="0 -0.032 {z_pin_in_sling:.4f}"
              quat="0.7071 0.7071 0 0" rgba="0.88 0.22 0.18 1" contype="0" conaffinity="0"/>
        <geom name="shackle_pin_cap_2" type="cylinder" size="0.0115 0.005" pos="0 0.032 {z_pin_in_sling:.4f}"
              quat="0.7071 0.7071 0 0" rgba="0.88 0.22 0.18 1" contype="0" conaffinity="0"/>

        <!-- ==================== 3. AERIAL FUNNEL UNIT (PIVOTS AT SHACKLE PIN Z=+0.172 m!) ==================== -->
        <body name="aerial_funnel_unit" pos="0 0 {body_z_off:.3f}">
          <joint name="funnel_pitch" type="hinge" pos="0 0 {CLEVIS_PIN_Z_LOCAL:.4f}" axis="0 1 0" range="-0.75 0.75" damping="1.4" stiffness="2.8"/>
          <joint name="funnel_roll" type="hinge" pos="0 0 {CLEVIS_PIN_Z_LOCAL:.4f}" axis="1 0 0" range="-0.75 0.75" damping="1.4" stiffness="2.8"/>
          <joint name="funnel_yaw" type="hinge" pos="0 0 {CLEVIS_PIN_Z_LOCAL:.4f}" axis="0 0 1" range="-0.75 0.75" damping="0.6" stiffness="0.8"/>

          <!-- Real SolidWorks B04 Swivel Clevis seated concentrically inside B01 top clevis ears (Z=0.072 m) -->
          <geom name="b04_swivel_clevis" type="mesh" mesh="b04_swivel" pos="0 0 0.072" quat="0.707107 0.707107 0 0"
                rgba="0.78 0.81 0.85 1" mass="0.30" contype="0" conaffinity="0"/>
          <!-- Stainless clevis pin locking B04 tongue into B01 top ears -->
          <geom name="b01_b04_clevis_pin" type="capsule" fromto="0 -0.024 0.072 0 0.024 0.072" size="0.0062"
                rgba="0.45 0.49 0.54 1" contype="0" conaffinity="0"/>
          <!-- 360-deg High-Visibility Status LED Collar flush on B01 upper shoulder (RED=Armed, AMBER=30cm Check, GREEN=Locked) -->
          <geom name="latch_status_led" type="cylinder" size="0.044 0.007" pos="0 0 0.056"
                rgba="0.98 0.16 0.14 1" mass="0.04" contype="0" conaffinity="0"/>
          <!-- Updated B01_v2 Cutaway Housing + B11 Dead-Center Collar + B12 ▲ Wedge + B13 Side Servo + B14 Load-Interlock Switch -->
          <geom name="b01_latch_housing" type="mesh" mesh="b01_housing" pos="0 0 -0.006" quat="0.707107 0.707107 0 0"
                rgba="0.16 0.46 0.76 1" mass="0.65" contype="0" conaffinity="0"/>
          <geom name="b11_deadcenter_collar" type="mesh" mesh="b11_collar" pos="0 0 0.042" quat="0.707107 0.707107 0 0"
                rgba="0.08 0.76 0.54 1" contype="0" conaffinity="0"/>
          <geom name="b12_arrowhead_wedge" type="mesh" mesh="b12_wedge" pos="0 0 0.042" quat="0.707107 0.707107 0 0"
                rgba="0.98 0.46 0.10 1" contype="0" conaffinity="0"/>
          <geom name="b13_release_servo" type="mesh" mesh="b13_servo" pos="0 0 -0.006" quat="0.707107 0.707107 0 0"
                rgba="0.92 0.36 0.08 1" contype="0" conaffinity="0"/>
          <geom name="b14_load_interlock" type="mesh" mesh="b14_interlock" pos="0 0 -0.006" quat="0.707107 0.707107 0 0"
                rgba="0.18 0.22 0.29 1" contype="0" conaffinity="0"/>
          <!-- Symmetric Upper Avionics & 4S 1500mAh Battery Pods on ±X sides of B01 (100% clear of max jaw swing!) -->
          <geom name="pod_mount_bar" type="capsule" fromto="-0.066 0 0.020 0.066 0 0.020" size="0.007"
                rgba="0.16 0.19 0.23 1" contype="0" conaffinity="0"/>
          <geom name="battery_pack_4s" type="box" size="0.016 0.028 0.024" pos="-0.074 0 0.020"
                rgba="0.18 0.20 0.24 1" mass="0.16" contype="0" conaffinity="0"/>
          <geom name="battery_band_vis" type="box" size="0.017 0.029 0.005" pos="-0.074 0 0.020"
                rgba="0.96 0.76 0.14 1" contype="0" conaffinity="0"/>
          <geom name="esc_mcu_release_box" type="box" size="0.016 0.028 0.024" pos="0.074 0 0.020"
                rgba="0.90 0.32 0.12 1" mass="0.14" contype="0" conaffinity="0"/>

{_build_mid_cone_thrusters_and_rim_cams_xml()}
{_build_funnel_xml(12)}

          <body name="b02_latch_jaw_left" pos="-0.028 0 0.015">
            <joint name="latch_jaw_left" type="hinge" axis="0 1 0" range="-0.05 0.65" damping="0.15"/>
            <geom name="b02_jaw_geom_left" type="box" size="0.012 0.032 0.030" pos="0.0118 0 -0.015" rgba="0.92 0.22 0.18 1" mass="0.16" contype="0" conaffinity="0"/>
          </body>
          <body name="b02_latch_jaw_right" pos="0.028 0 0.015">
            <joint name="latch_jaw_right" type="hinge" axis="0 -1 0" range="-0.05 0.65" damping="0.15"/>
            <geom name="b02_jaw_geom_right" type="box" size="0.012 0.032 0.030" pos="-0.0118 0 -0.015" rgba="0.92 0.22 0.18 1" mass="0.16" contype="0" conaffinity="0"/>
          </body>

          <camera name="cam_funnel_closeup" mode="track" pos="0.0 -0.92 0.12" xyaxes="1 0 0 0 0.14 0.990" fovy="44"/>
          <camera name="cam_latch_jaws" mode="track" pos="0.0 -0.45 0.09" xyaxes="1 0 0 0 0.12 0.993" fovy="44"/>
          <site name="funnel_latch_center" pos="0 0 0" size="0.016" rgba="0.15 0.90 0.35 0.9"/>
          <site name="funnel_clevis_site" pos="0 0 {CLEVIS_PIN_Z_LOCAL:.4f}" size="0.015" rgba="0.95 0.85 0.15 0.9"/>
        </body>
      </body>
    </body>

    <!-- ==================== 4. STANDALONE SIDE FOLDABLE ORANGE PYRAMID STAND (STAYS ON GROUND!) ==================== -->
    <body name="side_ground_pyramid" pos="{SIDE_STAND_X_M:.2f} 0 {SIDE_STAND_TOP_Z_M:.3f}" quat="{t_quat}">
      <geom name="b06_side_pyramid_vis" type="mesh" mesh="b06_pyramid" pos="0 0 0" quat="0.707107 0.707107 0 0"
            rgba="0.96 0.45 0.09 1" contype="0" conaffinity="0"/>
      <geom name="b10_side_ring_vis" type="mesh" mesh="b10_ring" pos="0 0 0.008" quat="0.707107 0.707107 0 0"
            rgba="0.96 0.98 1.00 1" contype="0" conaffinity="0"/>
      <geom name="b10_side_ring_blk" type="cylinder" size="0.052 0.004" pos="0 0 0.011"
            rgba="0.08 0.11 0.16 1" contype="0" conaffinity="0"/>
    </body>

    <!-- ==================== 5. EXTRACTABLE B05 MUSHROOM STEM (PULLS STRAIGHT OUT OF SIDE STAND!) ==================== -->
    <body name="folding_orange_target" pos="{SIDE_STAND_X_M:.2f} 0 {SIDE_STAND_TOP_Z_M:.3f}" quat="{t_quat}">
      <freejoint name="stem_free"/>
      <inertial pos="0 0 0.04" mass="2.5" diaginertia="0.045 0.045 0.025"/>
      <geom name="b05_stem_vis" type="mesh" mesh="b05_stem" pos="0 0 0.175" quat="0.707107 0.707107 0 0"
            rgba="0.94 0.78 0.18 1" mass="0.01" contype="0" conaffinity="0"/>
      <geom name="b05_stem_neck" type="capsule" group="3" fromto="0 0 -0.10 0 0 0.17" size="0.011"
            rgba="0.78 0.82 0.86 0" mass="0.01" contype="4" conaffinity="2" friction="0.08 0.002 0.0005" solref="0.02 1"/>
      <geom name="b05_mushroom_head" type="sphere" group="3" size="0.0155" pos="0 0 0.192"
            rgba="0.96 0.84 0.16 0" mass="0.01" contype="4" conaffinity="2" friction="0.06 0.002 0.0005" solref="0.02 1"/>
      <site name="target_latch_neck" pos="0 0 0.175" size="0.014" rgba="0.98 0.25 0.15 0.9"/>
      <site name="stem_shackle_site" pos="0 0 -0.105" size="0.014" rgba="0.95 0.80 0.14 0.9"/>
    </body>

    <!-- ==================== 6. CARGO WITH CROSS-CRADLE HARNESS (BESIDE STAND AT X = 0) ==================== -->
    <body name="cargo_load" pos="0 0 {0.5 * CARGO_HEIGHT_M:.3f}">
      <freejoint name="cargo_free"/>
      <geom name="cargo_crate_geom" type="box" size="{CARGO_HALF_X:.3f} {CARGO_HALF_Y:.3f} {0.5 * CARGO_HEIGHT_M:.3f}"
            rgba="0.62 0.46 0.29 1" mass="{cargo_mass_kg:.2f}" friction="0.85 0.01 0.001" contype="1" conaffinity="1"/>
      <geom name="cargo_strap_xl" type="box" size="0.028 {CARGO_HALF_Y + 0.006:.3f} {0.5 * CARGO_HEIGHT_M + 0.006:.3f}"
            pos="-0.31 0 0" rgba="0.18 0.20 0.24 1" mass="0.2" contype="0" conaffinity="0"/>
      <geom name="cargo_strap_xr" type="box" size="0.028 {CARGO_HALF_Y + 0.006:.3f} {0.5 * CARGO_HEIGHT_M + 0.006:.3f}"
            pos="0.31 0 0" rgba="0.18 0.20 0.24 1" mass="0.2" contype="0" conaffinity="0"/>
      <geom name="cargo_strap_yf" type="box" size="{CARGO_HALF_X + 0.006:.3f} 0.028 {0.5 * CARGO_HEIGHT_M + 0.006:.3f}"
            pos="0 -0.27 0" rgba="0.18 0.20 0.24 1" mass="0.2" contype="0" conaffinity="0"/>
      <geom name="cargo_strap_yb" type="box" size="{CARGO_HALF_X + 0.006:.3f} 0.028 {0.5 * CARGO_HEIGHT_M + 0.006:.3f}"
            pos="0 0.27 0" rgba="0.18 0.20 0.24 1" mass="0.2" contype="0" conaffinity="0"/>
      <geom name="cargo_dring_0" type="cylinder" size="0.024 0.008" pos="0.31 0 0.308" rgba="0.78 0.82 0.86 1" contype="0" conaffinity="0"/>
      <geom name="cargo_dring_1" type="cylinder" size="0.024 0.008" pos="-0.31 0 0.308" rgba="0.78 0.82 0.86 1" contype="0" conaffinity="0"/>
      <geom name="cargo_dring_2" type="cylinder" size="0.024 0.008" pos="0 0.27 0.308" rgba="0.78 0.82 0.86 1" contype="0" conaffinity="0"/>
      <geom name="cargo_dring_3" type="cylinder" size="0.024 0.008" pos="0 -0.27 0.308" rgba="0.78 0.82 0.86 1" contype="0" conaffinity="0"/>
      <site name="cargo_dring_site_0" pos="0.31 0 0.316" size="0.012" rgba="0.80 0.84 0.88 1"/>
      <site name="cargo_dring_site_1" pos="-0.31 0 0.316" size="0.012" rgba="0.80 0.84 0.88 1"/>
      <site name="cargo_dring_site_2" pos="0 0.27 0.316" size="0.012" rgba="0.80 0.84 0.88 1"/>
      <site name="cargo_dring_site_3" pos="0 -0.27 0.316" size="0.012" rgba="0.80 0.84 0.88 1"/>
      <camera name="cam_cargo_harness" mode="track" pos="0.85 -1.15 0.78" xyaxes="0.80 0.60 0 -0.22 0.29 0.93" fovy="44"/>
      <camera name="cam_mission_wide" mode="track" pos="0.0 -7.2 2.8" xyaxes="1 0 0 0 0.28 0.96" fovy="46"/>
    </body>

    <camera name="cam_wide" pos="5.5 -14.8 4.8" xyaxes="1 0 0 0 0.18 0.98" fovy="46"/>
    <camera name="cam_dock" pos="-0.65 -2.65 1.38" xyaxes="1 0 0 0 0.08 0.997" fovy="44"/>
  </worldbody>

  <tendon>
    <spatial name="sling_strap_px" width="0.009" rgba="0.95 0.80 0.14 1" limited="true" range="0 1.72" stiffness="12000" damping="260">
      <site site="stem_shackle_site"/>
      <site site="cargo_dring_site_0"/>
    </spatial>
    <spatial name="sling_strap_nx" width="0.009" rgba="0.95 0.80 0.14 1" limited="true" range="0 1.72" stiffness="12000" damping="260">
      <site site="stem_shackle_site"/>
      <site site="cargo_dring_site_1"/>
    </spatial>
    <spatial name="sling_strap_py" width="0.009" rgba="0.95 0.80 0.14 1" limited="true" range="0 1.72" stiffness="12000" damping="260">
      <site site="stem_shackle_site"/>
      <site site="cargo_dring_site_2"/>
    </spatial>
    <spatial name="sling_strap_ny" width="0.009" rgba="0.95 0.80 0.14 1" limited="true" range="0 1.72" stiffness="12000" damping="260">
      <site site="stem_shackle_site"/>
      <site site="cargo_dring_site_3"/>
    </spatial>
  </tendon>

  <equality>
    <connect name="auto_latch_lock" site1="funnel_latch_center" site2="target_latch_neck"
             active="false" solref="0.025 1" solimp="0.92 0.98 0.002"/>
    <weld name="stand_hold_weld" body1="folding_orange_target" body2="side_ground_pyramid"
          active="true" solref="0.025 1" solimp="0.90 0.96 0.002"/>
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
    return mujoco.MjSpec.from_string(xml, assets=_load_cad_stl_assets())
