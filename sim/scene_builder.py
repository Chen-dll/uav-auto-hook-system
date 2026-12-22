"""Parametric MuJoCo MjSpec scene builder for the Heavy-Lift UAV Auto-Hooking System (V2.2).

Key refinements:
  - Single coaxial composite tether (lightweight retractor core inside braided Dyneema load-bearing sling)
    running cleanly from the forged swivel bottom eye to the handcuff hook top carabiner (zero second cord / zero tangle).
  - True 6-DOF Franka-class collaborative arm with horizontal FinRay parallel gripper opening along +-Y_hand
    so the two green fingers clamp flush on the front/back flat stainless faces of the hook's red box (22 mm thick)
    with full articulated pre-grasp, slide-in, finger-close, actuated wrist twist (35 deg -> 0 deg), pull-down, and release.
  - Centered symmetric cargo directly beneath the standing master ring (0 mm CoM eccentricity).
"""

from __future__ import annotations

import pathlib
import mujoco

ASSETS_DIR = pathlib.Path(__file__).resolve().parent / "assets"

SW_SCALE = "0.001 0.001 0.001"
SW_QUAT = "0.7071068 0.7071068 0 0"
SW_QUAT_LEFT = "0 0 0.7071068 0.7071068"


def build_mjcf_xml(cargo_mass_kg: float = 30.0) -> str:
    cargo_mass_kg = max(2.0, min(250.0, float(cargo_mass_kg)))
    z0 = 0.140

    return f"""<mujoco model="uav_heavy_auto_hook_v22">
  <compiler angle="degree" coordinate="local" meshdir="{ASSETS_DIR.as_posix()}" autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" cone="pyramidal" iterations="60"/>

  <visual>
    <global offwidth="1280" offheight="720"/>
    <headlight diffuse="0.26 0.26 0.26" ambient="0.18 0.18 0.18" specular="0.10 0.10 0.10"/>
    <rgba haze="0.14 0.18 0.24 1"/>
    <quality shadowsize="2048"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.72 0.78 0.86" rgb2="0.28 0.36 0.48" width="512" height="512"/>
    <texture name="grid_tex" type="2d" builtin="checker" rgb1="0.46 0.50 0.56" rgb2="0.37 0.41 0.47" width="512" height="512"/>
    <material name="mat_floor" texture="grid_tex" texrepeat="12 12" reflectance="0.05"/>
    <material name="mat_steel" rgba="0.58 0.63 0.69 1" metallic="0.65" roughness="0.32"/>
    <material name="mat_redbox" rgba="0.86 0.20 0.16 1" metallic="0.15" roughness="0.45"/>
    <material name="mat_alu" rgba="0.50 0.56 0.63 1" metallic="0.55" roughness="0.38"/>
    <material name="mat_disc" rgba="0.14 0.44 0.76 1" metallic="0.15" roughness="0.45"/>
    <material name="mat_stand" rgba="0.92 0.48 0.10 0.95" metallic="0.05" roughness="0.50"/>
    <material name="mat_ugv" rgba="0.20 0.23 0.28 1" metallic="0.25" roughness="0.55"/>
    <material name="mat_franka_w" rgba="0.84 0.86 0.89 1" metallic="0.08" roughness="0.38"/>
    <material name="mat_franka_d" rgba="0.18 0.20 0.23 1" metallic="0.2" roughness="0.4"/>
    <material name="mat_finray" rgba="0.12 0.68 0.32 1" metallic="0.05" roughness="0.55"/>
    <material name="mat_cargo" rgba="0.58 0.46 0.32 1" metallic="0.05" roughness="0.75"/>
    <material name="mat_rope" rgba="0.92 0.82 0.18 1" metallic="0.0" roughness="0.6"/>
    <material name="mat_dropzone" rgba="0.16 0.66 0.36 0.9" metallic="0.05" roughness="0.65"/>
    <material name="mat_dropzone_ring" rgba="0.95 0.96 0.97 0.95" metallic="0.05" roughness="0.5"/>

    <!-- Exact SolidWorks-exported STL meshes (centered to true SolidWorks part origins, mm -> m) -->
    <mesh name="m_hook_housing" file="01a_Hook_Housing.STL" scale="{SW_SCALE}"/>
    <mesh name="m_hook_jaw_l" file="01b_Hook_Jaw_Left.STL" scale="{SW_SCALE}"/>
    <mesh name="m_hook_jaw_r" file="01c_Hook_Jaw_Right.STL" scale="{SW_SCALE}"/>
    <mesh name="m_limit_disc" file="02a_LimitDisc_Collar.STL" scale="{SW_SCALE}"/>
    <mesh name="m_swivel" file="02b_Forged_Swivel_Bypass.STL" scale="{SW_SCALE}"/>
    <mesh name="m_v_plate" file="03a_V_ClampPlate_Guide.STL" scale="{SW_SCALE}"/>
    <mesh name="m_l_rod" file="03b_Squeeze_LRod.STL" scale="{SW_SCALE}"/>
    <mesh name="m_column" file="03c_Modular_SupportColumn.STL" scale="{SW_SCALE}"/>
    <mesh name="m_ring_stand" file="04a_Cargo_RingStand_3DP.STL" scale="{SW_SCALE}"/>
    <mesh name="m_master_ring" file="04b_Cargo_MasterRing.STL" scale="{SW_SCALE}"/>
  </asset>

  <default>
    <geom contype="1" conaffinity="1" condim="3" friction="0.7 0.01 0.001" solref="0.012 1" solimp="0.9 0.95 0.001"/>
    <joint damping="0.15"/>
  </default>

  <worldbody>
    <light pos="0 -1.5 2.6" dir="0 0.5 -1" directional="true" diffuse="0.46 0.46 0.46"/>
    <light pos="2.2 -1.2 2.6" dir="0 0.4 -1" directional="true" diffuse="0.22 0.24 0.28"/>
    <geom name="floor" type="plane" size="6 6 0.1" material="mat_floor"/>

    <!-- ==================== DROP-OFF TARGET ZONE (X = +2.20 m, Y = 0.00 m) ==================== -->
    <geom name="dropoff_pad" type="box" pos="2.20 0 0.002" size="0.45 0.60 0.002" material="mat_dropzone" contype="0" conaffinity="0"/>
    <geom name="dropoff_ring_mark" type="cylinder" pos="2.20 0 0.004" size="0.22 0.001" material="mat_dropzone_ring" contype="0" conaffinity="0"/>
    <geom name="dropoff_center_dot" type="cylinder" pos="2.20 0 0.005" size="0.16 0.001" material="mat_dropzone" contype="0" conaffinity="0"/>

    <!-- ==================== 1. CENTERED CARGO + 3D-PRINTED STAND + MASTER RING ==================== -->
    <body name="cargo_assembly" pos="0 0 0">
      <freejoint name="cargo_free"/>
      <!-- Symmetric cargo crate centered strictly under master ring (CoM at X=0, Y=0) -->
      <geom name="cargo_pipe_visual" type="box" pos="0 0 0.070" size="0.14 0.42 0.070" material="mat_cargo" mass="{cargo_mass_kg:.2f}"/>
      <geom name="cargo_ring_stand_vis" type="mesh" mesh="m_ring_stand" pos="0 0 {z0:.3f}" quat="{SW_QUAT}" material="mat_stand" contype="0" conaffinity="0"/>
      <geom name="cargo_stand_col" type="box" pos="0 0 {z0 + 0.006:.3f}" size="0.065 0.085 0.006" rgba="0 0 0 0" mass="0.15" contype="0" conaffinity="0"/>
      <geom name="cargo_master_ring_vis" type="mesh" mesh="m_master_ring" pos="0 0 {z0 + 0.080:.3f}" quat="{SW_QUAT}" material="mat_steel" contype="0" conaffinity="0"/>
      <geom name="cargo_ring_top_col" type="capsule" fromto="0 -0.040 {z0 + 0.122:.3f} 0 0.040 {z0 + 0.122:.3f}" size="0.006" rgba="0.8 0.8 0.8 0" mass="0.35" contype="0" conaffinity="0"/>
      <site name="cargo_ring_target" pos="0 0 {z0 + 0.122:.3f}" size="0.006" rgba="0.1 0.9 0.2 0.8"/>
    </body>

    <!-- ==================== 2. DRONE 3-AXIS HOVER/FLIGHT BODY + PENDULUM TETHER + LIMIT BARREL + COAXIAL BYPASS + HOOK ==================== -->
    <body name="drone_hover_body" pos="0 0 1.650">
      <joint name="drone_x" type="slide" axis="1 0 0" range="-0.50 3.00" damping="60"/>
      <joint name="drone_y" type="slide" axis="0 1 0" range="-0.35 0.35" damping="60"/>
      <joint name="drone_z" type="slide" axis="0 0 1" range="-0.25 1.50" damping="80"/>
      <geom name="drone_chassis" type="cylinder" size="0.28 0.025" rgba="0.15 0.18 0.22 0.85" contype="0" conaffinity="0" mass="25.0"/>
      <geom name="drone_arm1" type="capsule" fromto="-0.45 -0.45 0.02 0.45 0.45 0.02" size="0.015" rgba="0.2 0.2 0.2 0.8" contype="0" conaffinity="0"/>
      <geom name="drone_arm2" type="capsule" fromto="-0.45 0.45 0.02 0.45 -0.45 0.02" size="0.015" rgba="0.2 0.2 0.2 0.8" contype="0" conaffinity="0"/>
      <site name="drone_anchor_site" pos="0 0 -0.030" size="0.010" rgba="1 0.2 0.2 0.8"/>

      <body name="tether_pendulum" pos="0 0 -0.030">
        <joint name="tether_swing_x" type="hinge" axis="0 1 0" range="-35 35" damping="1.2"/>
        <joint name="tether_swing_y" type="hinge" axis="1 0 0" range="-35 35" damping="1.2"/>
        <site name="tether_top_sensor_site" pos="0 0 0" size="0.008" rgba="1 0.2 0.2 0.8"/>
        <geom name="tether_cable_vis" type="capsule" fromto="0 0 0 0 0 -0.94" size="0.005" material="mat_rope" contype="0" conaffinity="0" mass="0.12"/>

        <!-- Height-tolerant smooth tapered limit barrel (Ø120 x 170mm, NO narrow 24mm groove!)
             Tolerates +-80mm vertical drone hover altitude error while clamped by tall vertical V-plates! -->
        <body name="aerial_limit_disc" pos="0 0 -1.010">
          <geom name="swivel_vis" type="mesh" mesh="m_swivel" pos="0 0 0.055" quat="{SW_QUAT}" material="mat_steel" contype="0" conaffinity="0"/>
          <!-- Smooth high-friction cylindrical grip barrel (Ø120mm, height 160mm -> Z=-0.080..+0.080) with tapered anti-snag end caps -->
          <geom name="disc_barrel_col" type="cylinder" size="0.060 0.080" material="mat_disc" friction="0.85 0.01 0.001" mass="1.05"/>
          <geom name="disc_cap_top" type="cylinder" pos="0 0 0.088" size="0.048 0.010" material="mat_disc" contype="0" conaffinity="0"/>
          <geom name="disc_cap_bot" type="cylinder" pos="0 0 -0.088" size="0.048 0.010" material="mat_disc" contype="0" conaffinity="0"/>
          <!-- Visual horizontal reference rings on the barrel -->
          <geom name="disc_band_top" type="cylinder" pos="0 0 0.072" size="0.0615 0.005" material="mat_alu" contype="0" conaffinity="0"/>
          <geom name="disc_band_bot" type="cylinder" pos="0 0 -0.072" size="0.0615 0.005" material="mat_alu" contype="0" conaffinity="0"/>
          <site name="disc_center_site" pos="0 0 0" size="0.005" rgba="0.1 0.6 1 0.5"/>
          <site name="swivel_bot_site" pos="0 0 -0.095" size="0.005" rgba="0.9 0.8 0.1 0.9"/>

          <!-- COAXIAL PARALLEL-BYPASS MECHANISM (True universal-hinge rope exit + axial coaxial tether + carabiner gimbal!)
               - Ground diagonal pull (barrel clamped): lower_swing_x/y bends freely while Franka holds hook vertical via carabiner gimbal.
               - Mid-air heavy lift (barrel free): 300-2000 N tension pulls upper tether, blue barrel, and 24 cm lower tether into ONE STRAIGHT COLLINEAR LINE (zero kink!). -->
          <body name="lower_tether_pivot" pos="0 0 -0.095">
            <inertial pos="0 0 0" mass="0.02" diaginertia="1e-5 1e-5 1e-5"/>
            <joint name="lower_swing_x" type="hinge" axis="0 1 0" range="-55 55" damping="0.8"/>
            <joint name="lower_swing_y" type="hinge" axis="1 0 0" range="-55 55" damping="0.8"/>
            <body name="lower_tether_slider" pos="0 0 0">
              <inertial pos="0 0 0" mass="0.02" diaginertia="1e-5 1e-5 1e-5"/>
              <!-- High-preload axial coaxial retractor (~20 N preload > 8.4 N empty hook weight => ZERO stretch during sway, compact 24 cm max stop) -->
              <joint name="bypass_slide_z" type="slide" axis="0 0 1" range="-0.24 0.0" stiffness="55.0" springref="0.36" damping="10.0"/>
              <!-- Top carabiner gimbal + Z-swivel right at hook_top_site (0,0,0 -> hook bore is -0.156 m below) -->
              <body name="hook_carabiner_gimbal" pos="0 0 0">
                <inertial pos="0 0 0" mass="0.02" diaginertia="1e-5 1e-5 1e-5"/>
                <joint name="hook_yaw" type="hinge" axis="0 0 1" range="-180 180" damping="0.15"/>
                <joint name="hook_pitch" type="hinge" axis="0 1 0" range="-55 55" damping="0.35"/>
                <joint name="hook_roll" type="hinge" axis="1 0 0" range="-55 55" damping="0.35"/>
                <body name="hook_swivel_frame" pos="0 0 -0.156">
                  <geom name="hook_housing_vis" type="mesh" mesh="m_hook_housing" quat="{SW_QUAT}" material="mat_steel" contype="0" conaffinity="0"/>
                  <geom name="hook_redbox_marker" type="box" pos="0 0 0.088" size="0.032 0.0115 0.018" material="mat_redbox" contype="0" conaffinity="0"/>
                  <geom name="hook_housing_col" type="box" pos="0 0 0.078" size="0.036 0.011 0.042" rgba="0 0 0 0" mass="0.58"/>
                  <site name="hook_top_site" pos="0 0 0.156" size="0.005" rgba="0.9 0.8 0.1 0.9"/>
                  <site name="hook_grasp_site" pos="0 0 0.088" size="0.005" rgba="1 0.2 0.1 0.8"/>
                  <site name="hook_bore_site" pos="0 0 0" size="0.005" rgba="1 0.85 0.1 0.8"/>

                  <!-- Left jaw opens OUTWARD to -X on positive angle (+Y right-hand rule swings bottom outward to -X!) -->
                  <body name="hook_jaw_left" pos="-0.038 0 0.034">
                    <joint name="jaw_left_hinge" type="hinge" axis="0 1 0" range="0 60" damping="0.4" springref="0"/>
                    <geom name="jaw_left_vis" type="mesh" mesh="m_hook_jaw_l" quat="{SW_QUAT}" material="mat_steel" contype="0" conaffinity="0"/>
                    <geom name="jaw_left_col" type="capsule" fromto="-0.004 0 -0.020 0.030 0 -0.075" size="0.006" rgba="0 0 0 0" mass="0.14" contype="0" conaffinity="0"/>
                  </body>

                  <!-- Right jaw opens OUTWARD to +X on positive angle (-Y right-hand rule swings bottom outward to +X!) -->
                  <body name="hook_jaw_right" pos="0.038 0 0.034">
                    <joint name="jaw_right_hinge" type="hinge" axis="0 -1 0" range="0 60" damping="0.4" springref="0"/>
                    <geom name="jaw_right_vis" type="mesh" mesh="m_hook_jaw_r" quat="{SW_QUAT}" material="mat_steel" contype="0" conaffinity="0"/>
                    <geom name="jaw_right_col" type="capsule" fromto="0.004 0 -0.020 -0.030 0 -0.075" size="0.006" rgba="0 0 0 0" mass="0.14" contype="0" conaffinity="0"/>
                  </body>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>

    <!-- ==================== 3. DUAL-UGV / MODULAR CAPTURE & SQUEEZE UNITS (+-X AXIS) ==================== -->
    <body name="ugv_right" pos="0 0 0">
      <joint name="ugv_right_x" type="slide" axis="1 0 0" range="0.0 0.55" damping="40"/>
      <geom name="ugv_r_chassis" type="box" pos="0.35 0 0.070" size="0.14 0.18 0.070" material="mat_ugv" mass="18.0"/>
      <geom name="col_r_vis" type="mesh" mesh="m_column" pos="0.350 0 {z0:.3f}" quat="{SW_QUAT}" material="mat_alu" contype="0" conaffinity="0"/>
      <!-- Tall straight vertical clamp plate (Height = 200mm, Z = 535..735mm, Length Y = 330mm) + wide flared lead-in wings -->
      <geom name="vplate_r_main" type="box" pos="0.068 0 {z0 + 0.495:.3f}" size="0.008 0.165 0.100" material="mat_alu" friction="0.85 0.01 0.001"/>
      <geom name="vplate_r_wing1" type="box" pos="0.108 -0.205 {z0 + 0.495:.3f}" euler="0 0 -38" size="0.008 0.068 0.100" material="mat_alu" friction="0.20 0.005 0.001"/>
      <geom name="vplate_r_wing2" type="box" pos="0.108  0.205 {z0 + 0.495:.3f}" euler="0 0  38" size="0.008 0.068 0.100" material="mat_alu" friction="0.20 0.005 0.001"/>
      <geom name="vplate_r_back" type="box" pos="0.145 0 {z0 + 0.495:.3f}" size="0.070 0.068 0.052" material="mat_alu" contype="0" conaffinity="0"/>

      <body name="lrod_right" pos="0 0 {z0 + 0.122:.3f}">
        <joint name="lrod_right_x" type="slide" axis="1 0 0" range="0.0 0.14" damping="12"/>
        <geom name="lrod_r_vis" type="mesh" mesh="m_l_rod" quat="{SW_QUAT}" material="mat_steel" contype="0" conaffinity="0"/>
        <geom name="lrod_r_pad_col" type="box" pos="0.058 0 0" size="0.010 0.014 0.022" rgba="0 0 0 0" mass="0.8"/>
      </body>
    </body>

    <body name="ugv_left" pos="0 0 0">
      <joint name="ugv_left_x" type="slide" axis="-1 0 0" range="0.0 0.55" damping="40"/>
      <geom name="ugv_l_chassis" type="box" pos="-0.35 0 0.070" size="0.14 0.18 0.070" material="mat_ugv" mass="18.0"/>
      <geom name="col_l_vis" type="mesh" mesh="m_column" pos="-0.350 0 {z0:.3f}" quat="{SW_QUAT_LEFT}" material="mat_alu" contype="0" conaffinity="0"/>
      <geom name="vplate_l_main" type="box" pos="-0.068 0 {z0 + 0.495:.3f}" size="0.008 0.165 0.100" material="mat_alu" friction="0.85 0.01 0.001"/>
      <geom name="vplate_l_wing1" type="box" pos="-0.108 -0.205 {z0 + 0.495:.3f}" euler="0 0  38" size="0.008 0.068 0.100" material="mat_alu" friction="0.20 0.005 0.001"/>
      <geom name="vplate_l_wing2" type="box" pos="-0.108  0.205 {z0 + 0.495:.3f}" euler="0 0 -38" size="0.008 0.068 0.100" material="mat_alu" friction="0.20 0.005 0.001"/>
      <geom name="vplate_l_back" type="box" pos="-0.145 0 {z0 + 0.495:.3f}" size="0.070 0.068 0.052" material="mat_alu" contype="0" conaffinity="0"/>

      <body name="lrod_left" pos="0 0 {z0 + 0.122:.3f}">
        <joint name="lrod_left_x" type="slide" axis="-1 0 0" range="0.0 0.14" damping="12"/>
        <geom name="lrod_l_vis" type="mesh" mesh="m_l_rod" quat="{SW_QUAT_LEFT}" material="mat_steel" contype="0" conaffinity="0"/>
        <geom name="lrod_l_pad_col" type="box" pos="-0.058 0 0" size="0.010 0.014 0.022" rgba="0 0 0 0" mass="0.8"/>
      </body>
    </body>

    <!-- ==================== 4. FRANKA 6-DOF ARTICULATED ARM + HORIZONTAL FINRAY GRIPPER (-Y FRONT SIDE) ==================== -->
    <!-- Positioned at Y = -0.56m (140mm clear of cargo front at Y=-0.42m), dead in workspace sweet spot -->
    <body name="franka_base" pos="0 -0.56 0.12">
      <geom name="franka_pedestal" type="cylinder" pos="0 0 -0.06" size="0.095 0.06" material="mat_ugv" contype="0" conaffinity="0"/>
      <geom name="franka_link0" type="cylinder" pos="0 0 0.07" size="0.065 0.07" material="mat_franka_w" contype="0" conaffinity="0"/>
      <body name="franka_link1" pos="0 0 0.18">
        <joint name="fr_j1" type="hinge" axis="0 0 1" range="-165 165" damping="8"/>
        <geom name="fr_g1" type="capsule" fromto="0 0 -0.04 0 0 0.16" size="0.052" material="mat_franka_w" contype="0" conaffinity="0"/>
        <body name="franka_link2" pos="0 0 0.16">
          <joint name="fr_j2" type="hinge" axis="1 0 0" range="-105 105" damping="8"/>
          <geom name="fr_j2_cap" type="cylinder" euler="0 90 0" size="0.056 0.055" material="mat_franka_d" contype="0" conaffinity="0"/>
          <geom name="fr_g2" type="capsule" fromto="0 0 0 0 0 0.34" size="0.048" material="mat_franka_w" contype="0" conaffinity="0"/>
          <body name="franka_link3" pos="0 0 0.34">
            <joint name="fr_j3" type="hinge" axis="1 0 0" range="-150 150" damping="6"/>
            <geom name="fr_j3_cap" type="cylinder" euler="0 90 0" size="0.050 0.050" material="mat_franka_d" contype="0" conaffinity="0"/>
            <geom name="fr_g3" type="capsule" fromto="0 0 0 0 0.38 0" size="0.042" material="mat_franka_w" contype="0" conaffinity="0"/>
            <!-- Wrist pitch (keeps palm horizontal in world Z) -->
            <body name="franka_wrist_pitch" pos="0 0.38 0">
              <joint name="fr_j4" type="hinge" axis="1 0 0" range="-145 145" damping="5"/>
              <geom name="fr_j4_cap" type="cylinder" euler="0 90 0" size="0.038 0.042" material="mat_franka_d" contype="0" conaffinity="0"/>
              <!-- Wrist Z-yaw: clean L-bracket routed cleanly BEHIND palm (ZERO self-intersection with FinRay fingers!) -->
              <body name="franka_wrist" pos="0 0.10 0">
                <joint name="fr_j5" type="hinge" axis="0 0 1" range="-175 175" damping="4"/>
                <!-- Clean rear-routed L-wrist flange entering back of Franka Hand at X=-0.120m -->
                <geom name="fr_wrist_rear1" type="capsule" fromto="0 -0.10 0 -0.135 -0.10 0" size="0.022" material="mat_franka_w" contype="0" conaffinity="0"/>
                <geom name="fr_wrist_rear2" type="capsule" fromto="-0.135 -0.10 0 -0.135 0 0" size="0.022" material="mat_franka_w" contype="0" conaffinity="0"/>
                <geom name="fr_wrist_flange" type="cylinder" pos="-0.118 0 0" euler="0 90 0" size="0.026 0.012" material="mat_franka_d" contype="0" conaffinity="0"/>
                <!-- Franka Hand housing cleanly behind fingers (X = -0.108..-0.072m) -->
                <geom name="fr_hand_body" type="box" pos="-0.090 0 0" size="0.018 0.072 0.024" material="mat_franka_w" contype="0" conaffinity="0"/>
                <!-- Eye-in-hand Intel RealSense D435/455 cleanly on top of hand housing -->
                <geom name="realsense_d435" type="box" pos="-0.084 0 0.036" size="0.012 0.045 0.012" material="mat_alu" contype="0" conaffinity="0"/>

                <!-- Front FinRay finger (-Y face of red box): green base bracket + white FinRay blade + dark grip pad -->
                <body name="finray_front" pos="-0.072 0 0">
                  <joint name="fr_finger_l" type="slide" axis="0 -1 0" range="0.011 0.046" damping="2"/>
                  <geom name="finray_f_mount" type="box" pos="0.014 -0.010 0" size="0.014 0.010 0.016" material="mat_finray" contype="0" conaffinity="0"/>
                  <geom name="finray_f_blade" type="box" pos="0.064 -0.008 0" size="0.042 0.006 0.014" material="mat_franka_w" contype="0" conaffinity="0"/>
                  <geom name="finray_f_pad" type="box" pos="0.064 -0.0015 0" size="0.040 0.0015 0.013" material="mat_franka_d" contype="0" conaffinity="0"/>
                </body>
                <!-- Back FinRay finger (+Y face of red box): symmetric green bracket + white blade + dark grip pad -->
                <body name="finray_back" pos="-0.072 0 0">
                  <joint name="fr_finger_r" type="slide" axis="0 1 0" range="0.011 0.046" damping="2"/>
                  <geom name="finray_b_mount" type="box" pos="0.014 0.010 0" size="0.014 0.010 0.016" material="mat_finray" contype="0" conaffinity="0"/>
                  <geom name="finray_b_blade" type="box" pos="0.064 0.008 0" size="0.042 0.006 0.014" material="mat_franka_w" contype="0" conaffinity="0"/>
                  <geom name="finray_b_pad" type="box" pos="0.064 0.0015 0" size="0.040 0.0015 0.013" material="mat_franka_d" contype="0" conaffinity="0"/>
                </body>
                <!-- Exact grasp center between the two FinRay dark pads -->
                <site name="franka_ee_site" pos="0 0 0" size="0.005" rgba="0.1 0.9 0.3 0.7"/>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>

  <tendon>
    <!-- Single coaxial composite tether: braided Dyneema load-bearing sleeve with coaxial elastic retractor core -->
    <spatial name="dyneema_bypass_cord" width="0.005" rgba="0.95 0.82 0.14 1">
      <site site="swivel_bot_site"/>
      <site site="hook_top_site"/>
    </spatial>
  </tendon>

  <equality>
    <!-- Full 6-DOF weld for Franka red-box grasp; FREE BALL-JOINT (<connect>) for handcuff-to-ring coupling
         so cargo hangs naturally level under gravity and releases cleanly upon touchdown! -->
    <weld name="weld_arm_hook" site1="franka_ee_site" site2="hook_grasp_site" active="false" solref="0.035 1" solimp="0.88 0.95 0.002"/>
    <connect name="weld_hook_cargo" site1="hook_bore_site" site2="cargo_ring_target" active="false" solref="0.030 1" solimp="0.90 0.96 0.002"/>
  </equality>

  <actuator>
    <position name="act_drone_x" joint="drone_x" kp="36000" kv="5200"/>
    <position name="act_drone_y" joint="drone_y" kp="36000" kv="5200"/>
    <position name="act_drone_z" joint="drone_z" kp="60000" kv="6000"/>
    <position name="act_ugv_r" joint="ugv_right_x" kp="5000" kv="420"/>
    <position name="act_ugv_l" joint="ugv_left_x" kp="5000" kv="420"/>
    <position name="act_lrod_r" joint="lrod_right_x" kp="900" kv="80"/>
    <position name="act_lrod_l" joint="lrod_left_x" kp="900" kv="80"/>
    <position name="act_jaw_l" joint="jaw_left_hinge" kp="35" kv="4"/>
    <position name="act_jaw_r" joint="jaw_right_hinge" kp="35" kv="4"/>
    <position name="act_fr_j1" joint="fr_j1" kp="800" kv="65"/>
    <position name="act_fr_j2" joint="fr_j2" kp="800" kv="65"/>
    <position name="act_fr_j3" joint="fr_j3" kp="700" kv="60"/>
    <position name="act_fr_j4" joint="fr_j4" kp="450" kv="40"/>
    <position name="act_fr_j5" joint="fr_j5" kp="350" kv="30"/>
    <position name="act_fr_fl" joint="fr_finger_l" kp="150" kv="15"/>
    <position name="act_fr_fr" joint="fr_finger_r" kp="150" kv="15"/>
  </actuator>

  <sensor>
    <force name="drone_anchor_force" site="tether_top_sensor_site"/>
    <framepos name="disc_pos" objtype="site" objname="disc_center_site"/>
    <framepos name="hook_bore_pos" objtype="site" objname="hook_bore_site"/>
    <framepos name="ring_target_pos" objtype="site" objname="cargo_ring_target"/>
  </sensor>
</mujoco>
"""


def build_spec(cargo_mass_kg: float = 30.0) -> mujoco.MjSpec:
    return mujoco.MjSpec.from_string(build_mjcf_xml(cargo_mass_kg=cargo_mass_kg))
