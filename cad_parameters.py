"""Physical parameters extracted from the Autodesk Fusion 5-bar linkage assembly.

Source Fusion Document:
    Name:    Demo Assembly - Homing Switches
    Project: Evil Arm / Actual Design
    Coords:  Fusion Y-up right-handed frame (X = left/right, Y = vertical up, Z = forward toward wafer)

Unit Conversions Applied (from Fusion API internal units):
    Length: cm  -> mm   (value * 10.0)
    Angle:  rad -> deg  (math.degrees(value))
    Mass:   kg  -> g    (value * 1000.0)

2D Inverse Kinematics (IK) Plane Convention (matching ``five_bar_prober.py``):
    X_ik = X_fusion                              (Left motor at -D/2, Right motor at +D/2)
    Y_ik = Z_fusion - MOTOR_BASELINE_Z_FUSION_MM (Motor shaft baseline at Y_ik = 0; +Y_ik toward wafer)
    theta_ik (deg) = CCW from +X_ik axis         (theta_ik = 90.0 - fusion_revolute_deg)

Note on CAD Masses:
    Mass values are extracted directly from Fusion's ``PhysicalProperties`` using the
    materials currently assigned in the CAD model. Specifically, note that:
      - ``5972K91`` bearing occurrences report 0.0 g in Fusion.
      - ``Silicon_Wafer_300mm`` has material "Steel" assigned (443.901 g in CAD).
      - ``SG90 Micro Servo:1`` reports 57.213 g in CAD (actual SG90 is ~9 g).
"""

# =============================================================================
# 1. CORE 5-BAR LINKAGE KINEMATICS (mm)
# =============================================================================

# Center-to-center spacing between base NEMA 17 stepper motor shafts:
#   Left motor  (Revolute 13): Base:1+Motor Mount:1+Nema 17 Stepper:1+17HS15-1504S:1 at X = -155.0 mm
#   Right motor (Revolute 12): Base:1+Motor Mount:2+Nema 17 Stepper:1+17HS15-1504S:1 at X = +155.0 mm
D_MM: float = 310.0

# Lower (motor-driven) arm center-to-center lengths (motor shaft axis to elbow pivot axis):
#   Measured in CAD extraction reference pose (Revolute 13/12 -> Assembled Arm Revolute 3)
L1_LEFT_MM: float = 258.5
L1_RIGHT_MM: float = 258.5
L1_MM: float = 258.5

# Upper forearm center-to-center lengths (elbow pivot axis to end-effector joint axis):
#   Measured in CAD extraction reference pose (Assembled Arm Revolute 3 -> Revolute 10/11)
L2_LEFT_MM: float = 172.0
L2_RIGHT_MM: float = 172.0
L2_MM: float = 172.0

# Crossed-arm elbow assembly configuration:
#   Left motor (Pipe B Stack:1, upper plane) drives the right-side elbow (Assembled Arm (no raiser):2).
#   Right motor (Pipe A Stack:1, lower plane) drives the left-side elbow (Assembled Arm (no raiser):1).
ELBOW_L: int = -1
ELBOW_R: int = +1

# Derived single-arm radial reach limits from each motor shaft center (mm)
MIN_ARM_REACH_MM: float = abs(L1_MM - L2_MM)  # 86.5 mm
MAX_ARM_REACH_MM: float = L1_MM + L2_MM       # 430.5 mm


# =============================================================================
# 2. FUSION COORDINATE FRAME & VERTICAL PLANE ELEVATIONS (mm, Y-up)
# =============================================================================

# Base motor shaft baseline in Fusion world coordinates (Base:1+Pipe E:1 centerline & Revolute 12/13)
MOTOR_BASELINE_Z_FUSION_MM: float = 7.5
LEFT_MOTOR_SHAFT_FUSION_XYZ_MM: tuple[float, float, float] = (-155.0, 26.0, 7.5)   # Revolute 13 (occ2)
RIGHT_MOTOR_SHAFT_FUSION_XYZ_MM: tuple[float, float, float] = (155.0, 26.0, 7.5)   # Revolute 12 (occ2)

# Stacked horizontal arm plane heights (Y coordinate in Fusion Y-up frame):
#   Right motor chain sits on the lower stack (Pipe A Stack:1 + Assembled Arm (no raiser):1).
#   Left motor chain sits 70.0 mm higher (Pipe B Stack:1 + Assembled Arm (no raiser):2).
LOWER_ARM_RIGHT_PLANE_Y_MM: float = 120.0   # Assembled Arm (no raiser):1+Pipe C:1 centerline (Rigid 14)
LOWER_ARM_LEFT_PLANE_Y_MM: float = 190.0    # Assembled Arm (no raiser):2+Pipe C:1 centerline (Rigid 15)
UPPER_ARM_RIGHT_PLANE_Y_MM: float = 155.0   # Assembled Arm (no raiser):1+Pipe D:1 centerline (Rigid 6/7)
UPPER_ARM_LEFT_PLANE_Y_MM: float = 225.0    # Assembled Arm (no raiser):2+Pipe D:1 centerline (Rigid 6/7)
ARM_STACK_VERTICAL_OFFSET_MM: float = 70.0  # Vertical clearance step between left and right arm stacks

# Elbow and end-effector revolute joint heights (Fusion Y coordinate):
ELBOW_RIGHT_JOINT_Y_MM: float = 132.5       # Assembled Arm (no raiser):1 / Revolute 3
ELBOW_LEFT_JOINT_Y_MM: float = 202.5        # Assembled Arm (no raiser):2 / Revolute 3
END_EFFECTOR_LOWER_JOINT_Y_MM: float = 167.5  # Revolute 10 (End Affector:1 <-> Assembled Arm:1)
END_EFFECTOR_UPPER_JOINT_Y_MM: float = 212.5  # Revolute 11 (End Affector:1 <-> Assembled Arm:2)


# =============================================================================
# 3. STRUCTURAL EXTRUSION DIMENSIONS (mm)
# =============================================================================

EXTRUSION_PROFILE_MM: float = 15.0  # 15 x 15 mm square aluminum extrusion (Pipes A-E)
PIPE_E_LENGTH_MM: float = 250.0     # Base:1+Pipe E:1 (horizontal base tie bar between Motor Mount:1 & :2)
PIPE_A_LENGTH_MM: float = 70.0      # Pipe A Stack:1+Pipe A:1 (right motor vertical riser)
PIPE_B_LENGTH_MM: float = 140.0     # Pipe B Stack:1+Pipe B:1 (left motor vertical riser)
PIPE_C_LENGTH_MM: float = 230.0     # Assembled Arm (no raiser):1 & :2 + Pipe C:1 (lower arm tubes)
PIPE_D_LENGTH_MM: float = 136.0     # Assembled Arm (no raiser):1 & :2 + Pipe D:1 (upper forearm tubes)


# =============================================================================
# 4. STACKED BASE-BAR HOME DATUM & HOMING SWITCH GEOMETRY (deg, mm)
# =============================================================================
# Home datum: both lower arms (Pipe C) stacked directly over the base tie bar (Pipe E),
# aligned with a removable straightedge or clip before setting G92.
# Verified in Fusion CAD (`Demo Assembly - Homing Switches`) with >= 12.0 mm arm/stack
# clearance and >= 17.996 mm elbow-to-riser clearance across the full southern wafer sweep.
# Note: Xurui XV-156 roller switches act as pass-through triggers; GRBL Hard Limits must
# remain disabled ($21=0) because southern wafer pads swing past 0 deg / 180 deg.

# Fusion Revolute joint angles at stacked base-bar home datum (rotation about Fusion +Y; 0 deg = +Z):
FUSION_HOME_ANGLE_LEFT_DEG: float = 90.0    # Revolute 13 (Pipe B Stack:1 <-> Base:1+Motor Mount:1 stepper)
FUSION_HOME_ANGLE_RIGHT_DEG: float = -90.0  # Revolute 12 (Pipe A Stack:1 <-> Base:1+Motor Mount:2 stepper)

# Equivalent 2D IK motor angles at stacked base-bar home datum (CCW from +X_ik; theta_ik = 90 - fusion_deg):
# Positive rotation about Fusion +Y rotates +Z toward +X (clockwise in top-down X_ik/Y_ik view).
FUSION_TO_IK_ANGLE_SIGN: int = -1
FUSION_ZERO_IN_IK_DEG: float = 90.0
IK_HOME_ANGLE_LEFT_DEG: float = 0.0         # Left motor -> Right elbow (+103.5, 0.0 mm) at home datum
IK_HOME_ANGLE_RIGHT_DEG: float = 180.0      # Right motor -> Left elbow (-103.5, 0.0 mm) at home datum

# Passive joint angles and end-effector coordinates at the stacked base-bar home datum:
HOME_ELBOW_RIGHT_CHAIN_DEG: float = 126.9949  # Assembled Arm (no raiser):1 / Revolute 3
HOME_ELBOW_LEFT_CHAIN_DEG: float = 233.0051   # Assembled Arm (no raiser):2 / Revolute 3
HOME_END_EFFECTOR_REV10_DEG: float = 323.0051 # Revolute 10 (End Affector:1 <-> Arm 1)
HOME_END_EFFECTOR_REV11_DEG: float = 323.0051 # Revolute 11 (End Affector:1 <-> Arm 2)
HOME_TRANSMISSION_ANGLE_DEG: float = 73.9898  # Interior angle between forearms at end-effector joint P
HOME_END_EFFECTOR_FUSION_XZ_MM: tuple[float, float] = (0.0, 144.8745)  # Revolute 10 & 11 axis
HOME_END_EFFECTOR_IK_XY_MM: tuple[float, float] = (0.0, 137.3745)      # Z_fusion - 7.5 mm = sqrt(L2^2 - (L1 - D/2)^2)

# Homing switch & actuator screw geometry:
HOMING_SWITCH_ROLLER_DIAMETER_MM: float = 4.8   # Right/Left Xurui XV-156 switch -> Black roller - 4.8 mm
HOMING_SCREW_PROTRUSION_MM: float = 4.5         # Right/Left Shaft screw - 4.5 mm protrusion:1
HOMING_SCREW_HEIGHT_Y_MM: float = 19.4206       # Shaft screw centerline Y (roller center Y = 20.65 mm)
RIGHT_HOMING_ROLLER_FUSION_XYZ_MM: tuple[float, float, float] = (170.9763, 20.65, 6.1217)
LEFT_HOMING_ROLLER_FUSION_XYZ_MM: tuple[float, float, float] = (-170.9763, 20.65, 6.1217)

# Joint limit flags in Fusion:
# None of the 5-bar linkage joints (Revolute 10, 11, 12, 13, or Arm Revolute 3) have CAD joint limits enabled.
FIVE_BAR_CAD_JOINT_LIMITS_ENABLED: bool = False


# =============================================================================
# 5. WAFER, COLD PLATE & END-EFFECTOR / Z-ACTUATOR GEOMETRY (mm, deg)
# =============================================================================

# Wafer and copper cold plate (wafer+plate:1):
WAFER_DIAMETER_MM: float = 300.0            # wafer+plate:1 -> Silicon_Wafer_300mm cylinder
WAFER_THICKNESS_MM: float = 0.8             # Silicon_Wafer_300mm (Y = -31.8 to -31.0 mm)
WAFER_TOP_SURFACE_Y_FUSION_MM: float = -31.0
COLD_PLATE_DIAMETER_MM: float = 320.0       # wafer+plate:1 -> Copper_Cold_Plate cylinder
COLD_PLATE_THICKNESS_MM: float = 5.0        # Copper_Cold_Plate (Y = -36.8 to -31.8 mm)
WAFER_PAD_WIDTH_MM: float = 10.0            # Modeled square die pads on Silicon_Wafer_300mm top face
WAFER_PAD_HEIGHT_MM: float = 10.0

# Wafer position relative to Fusion origin and motor baseline (Y_ik = Z_fusion - 7.5 mm):
WAFER_CENTER_FUSION_XZ_MM: tuple[float, float] = (0.0, 211.8)
WAFER_CENTER_IK_XY_MM: tuple[float, float] = (0.0, 204.3)
BASE_TO_WAFER_GAP_MM: float = 54.3          # Distance from motor baseline (Z=7.5) to wafer edge (Z=61.8)
BASE_TO_COLD_PLATE_GAP_MM: float = 44.3     # Distance from motor baseline (Z=7.5) to cold plate edge (Z=51.8)

# End-effector probe flexure tip & Z-actuator (End Affector:1):
# Note: End Affector:1 is joined to both forearms via coaxial Revolute 10 & Revolute 11 at (0.0, y, 211.8517).
# At the current CAD orientation, the lowest vertex of End Affector:1+Fleuxure:1 is offset from the joint axis.
PROBE_TIP_FUSION_XYZ_AT_HOME_MM: tuple[float, float, float] = (-0.8309, -9.1347, 220.3913)  # Fleuxure:1 lowest vertex
PROBE_TIP_OFFSET_FROM_JOINT_XZ_MM: tuple[float, float] = (-0.8309, 8.5396)                 # (dX, dZ) from Revolute 10/11
PROBE_TIP_CLEARANCE_ABOVE_WAFER_MM: float = 21.8653  # Y_tip (-9.1347) - Y_wafer_top (-31.0) at Slider 8 = 0.0 mm

# Custom Z-Actuator (End Affector:1+Custom Z-Actuator:1):
Z_SERVO_MIN_ANGLE_DEG: float = 0.0          # AsBuiltJoint Revolute 2 (SG90 Micro Servo:1) min limit
Z_SERVO_MAX_ANGLE_DEG: float = 180.0        # AsBuiltJoint Revolute 2 (SG90 Micro Servo:1) max limit
Z_SLIDER_CURRENT_MM: float = 0.0            # AsBuiltJoint Slider 8 (Rack:1 <-> Right Side:1; no CAD limits)

# Base stepper motor model (Base:1+Motor Mount:1/2+Nema 17 Stepper:1+17HS15-1504S:1):
STEPPER_MODEL_NAME: str = "17HS15-1504S"    # NEMA 17, 1.8 deg/step (200 steps/rev) standard motor


# =============================================================================
# 6. COMPONENT & MOVING-LINK MASSES (g, converted from Fusion kg)
# =============================================================================

# Moving lower arms (rigidly coupled to each NEMA 17 shaft):
#   Left lower arm  = Pipe B Stack:1 (106.738) + Left Shaft screw (1.132) + Arm:2 Pipe C (50.301)
#                     + Bearing Endcap:1 (40.214) + Washer (0.675) + M3x50 screw (3.091)
#   Right lower arm = Pipe A Stack:1 (91.429) + Right Shaft screw (1.132) + Arm:1 Pipe C (50.301)
#                     + Bearing Endcap:1 (40.214) + Washer (0.675) + M3x50 screw (3.091)
MASS_PIPE_B_STACK_G: float = 106.738        # Pipe B Stack:1 (Left motor riser + endcaps)
MASS_PIPE_A_STACK_G: float = 91.429         # Pipe A Stack:1 (Right motor riser + endcaps)
MASS_SHAFT_SCREW_G: float = 1.132           # Right/Left Shaft screw - 4.5 mm protrusion:1 (each)
MASS_LOWER_ARM_LEFT_G: float = 202.151      # Total rotating lower-link mass on Left motor (Revolute 13)
MASS_LOWER_ARM_RIGHT_G: float = 186.842     # Total rotating lower-link mass on Right motor (Revolute 12)

# Moving upper forearms (elbow pivot Revolute 3 to end-effector Revolute 10/11):
#   Each forearm = Shaft Endcap:1 (27.081) + Pipe D:1 (29.743) + Bearing Endcap:2 (40.214)
MASS_UPPER_FOREARM_LEFT_G: float = 97.038   # Assembled Arm (no raiser):2 upper link
MASS_UPPER_FOREARM_RIGHT_G: float = 97.038  # Assembled Arm (no raiser):1 upper link
MASS_ASSEMBLED_ARM_SUBASSEMBLY_G: float = 191.318  # Full Assembled Arm (no raiser):1 or :2 (each)

# End effector & Z-actuator payload (End Affector:1):
MASS_END_EFFECTOR_TOTAL_G: float = 136.553  # End Affector:1 total (includes Z-actuator + flexure)
MASS_END_EFFECTOR_SHAFT_AND_FASTENERS_G: float = 13.198  # End Affector shaft, inserts, washers, M3 screws
MASS_CUSTOM_Z_ACTUATOR_G: float = 121.386   # End Affector:1+Custom Z-Actuator:1 (incl. SG90 CAD = 57.213 g)
MASS_FLEXURE_G: float = 1.970               # End Affector:1+Fleuxure:1

# Total moving linkage + payload mass:
MASS_TOTAL_MOVING_G: float = 719.622        # Both lower arms + both forearms + End Affector:1

# Stationary base, motors, homing hardware, and wafer chuck:
MASS_BASE_TOTAL_G: float = 512.117          # Base:1 (Pipe E:1 + Motor Mount:1 + Motor Mount:2)
MASS_PIPE_E_G: float = 54.675               # Base:1+Pipe E:1
MASS_MOTOR_MOUNT_ASSEMBLY_G: float = 228.721  # Base:1+Motor Mount:1 or :2 (each, incl. NEMA 17)
MASS_NEMA17_STEPPER_G: float = 189.622      # Base:1+Motor Mount:1/2+Nema 17 Stepper:1 (each, CAD mass)
MASS_HOMING_HARDWARE_BOTH_SIDES_G: float = 117.522  # Brackets (26.638) + switches (74.642) + fasteners (16.242)
MASS_SILICON_WAFER_CAD_G: float = 443.901   # wafer+plate:1 -> Silicon_Wafer_300mm (Steel material in CAD)
MASS_COPPER_COLD_PLATE_G: float = 3594.987  # wafer+plate:1 -> Copper_Cold_Plate
MASS_WAFER_AND_PLATE_TOTAL_G: float = 4038.888  # wafer+plate:1 total

# Full assembly mass from Fusion root component PhysicalProperties:
MASS_ASSEMBLY_TOTAL_G: float = 5388.148     # Root component total mass (5.388148 kg)
