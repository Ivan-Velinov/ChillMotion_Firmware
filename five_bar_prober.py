"""5-Bar Linkage Chip Prober: Inverse Kinematics, GRBL G-Code Generator & Visualizer.

Matches the wide-base crossed-arm 5-bar CAD layout (imported from cad_parameters.py):
  - Two base NEMA 17 motors spaced apart (D = 310.0 mm) in front of the 300.0 mm wafer
    (54.3 mm base-to-wafer gap; wafer centered at Y = 204.3 mm).
  - Motor-driven arms (L1 = 258.5 mm, ELBOW_L = -1, ELBOW_R = +1) cross in an X on
    stacked vertical planes to the opposite elbow bearings (E_L on right, E_R on left).
  - Upper links (L2 = 172.0 mm) rise cleanly in an inverted V (/\\) to meet at the
    single probe head joint P above the wafer.

Exports GRBL-compatible .gcode (X = Left motor deg, Y = Right motor deg) and
animates the linkage inside a 500 mm circular chamber with a 300 mm wafer
positioned as far up as possible and patterned with 1 cm (10 mm) rectangular chip pads.

One-time GRBL settings (1.8 deg/step NEMA 17 at 1/16 microstepping):
    $1=255      (keep motors locked)
    $100=8.889  (X steps/deg = 200 * 16 / 360)
    $101=8.889  (Y steps/deg = 200 * 16 / 360)
    $110=1200   (X max rate, deg/min)
    $111=1200   (Y max rate, deg/min)
    $120=30     (X accel, deg/s^2)
    $121=30     (Y accel, deg/s^2)
"""

import argparse
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.collections import PatchCollection
from matplotlib.patches import Circle, Rectangle

from cad_parameters import (
    BASE_TO_WAFER_GAP_MM,
    D_MM,
    ELBOW_L,
    ELBOW_R,
    HOME_END_EFFECTOR_IK_XY_MM,
    L1_MM,
    L2_MM,
    WAFER_CENTER_IK_XY_MM,
    WAFER_DIAMETER_MM,
    WAFER_PAD_HEIGHT_MM,
    WAFER_PAD_WIDTH_MM,
)

# ==========================================
# 1. ROBOT, CHAMBER & WAFER PARAMETERS (mm)
# ==========================================
# Exact physical dimensions imported from cad_parameters.py (Autodesk Fusion CAD)
D = D_MM        # Distance between the two NEMA 17 shafts (310.0 mm)
L1 = L1_MM      # Motor-driven arm length (motor to opposite elbow bearing) (258.5 mm)
L2 = L2_MM      # Upper link length (elbow bearing to probe joint P) (172.0 mm)

# Elbow bend direction (+1 or -1), imported from cad_parameters.py:
# (-1, +1) = crossed motor arms (left motor -> right elbow, right motor -> left elbow)
# (+1, -1) = standard "elbows out"

# Chamber & Wafer Geometry (mm)
CHAMBER_DIAMETER = 500.0      # Circular chamber diameter (mm)
WAFER_DIAMETER = WAFER_DIAMETER_MM        # Silicon wafer diameter (300.0 mm)
BASE_TO_WAFER_GAP = BASE_TO_WAFER_GAP_MM  # Distance from motor baseline (y=0) to closest wafer rim (54.3 mm)
WAFER_TOP_CLEARANCE_MM = 0.0  # Gap between top of wafer and top of chamber (0 = as far up as possible)
CHAMBER_CENTER_Y = None       # None = wafer flush at top of chamber; or set explicit Y (mm)
ARM_CLEARANCE_MM = 0.0        # Extra radial margin inside the chamber wall (mm)

# 1 cm (10 mm) Rectangular Chip Pads on the Wafer
PAD_WIDTH_MM = WAFER_PAD_WIDTH_MM    # Chip pad width (10.0 mm)
PAD_HEIGHT_MM = WAFER_PAD_HEIGHT_MM  # Chip pad height (10.0 mm)
PAD_GAP_MM = 0.0                     # Optional kerf/spacing between pads (mm)

# Derived Wafer & Chamber Centers
WAFER_RADIUS = WAFER_DIAMETER / 2.0
WAFER_CENTER_X = WAFER_CENTER_IK_XY_MM[0]
WAFER_CENTER_Y = WAFER_CENTER_IK_XY_MM[1]

CHAMBER_RADIUS = CHAMBER_DIAMETER / 2.0
CHAMBER_CENTER_X = 0.0
CHAMBER_CENTER_Y_RESOLVED = (
    WAFER_CENTER_Y + WAFER_RADIUS - CHAMBER_RADIUS + WAFER_TOP_CLEARANCE_MM
    if CHAMBER_CENTER_Y is None
    else float(CHAMBER_CENTER_Y)
)

# Motion & Probing Parameters
FEED_DEG_PER_MIN = 600.0  # Motor speed in deg/min (600 = 10 deg/s)
SETTLE_TIME_S = 0.15      # Pause after arriving so vibrations die out
PROBE_TIME_S = 2.0        # Hold time while probing a pad (set to 30.0 if needed)
STEP_MM = 2.0             # Path subdivision size for straight-line motion

# Transmission angle warning thresholds (degrees)
GAMMA_MIN_DEG = 30.0
GAMMA_MAX_DEG = 150.0

# Target (x, y) chip pad coordinates in mm (aligned to 10 mm pad centers across the whole wafer)
WAYPOINTS = [
    HOME_END_EFFECTOR_IK_XY_MM,       # Start / Home (0.0, 204.3517 mm; exact CAD homing-switch pose)
    (-80.0, WAFER_CENTER_Y - 110.0),  # Row 1: Bottom-left edge
    (0.0, WAFER_CENTER_Y - 140.0),    # Row 1: Bottom-center edge
    (80.0, WAFER_CENTER_Y - 110.0),   # Row 1: Bottom-right edge
    (130.0, WAFER_CENTER_Y - 50.0),   # Row 2: Lower-far-right edge
    (60.0, WAFER_CENTER_Y - 50.0),    # Row 2: Lower-mid-right
    (0.0, WAFER_CENTER_Y - 50.0),     # Row 2: Lower-center
    (-60.0, WAFER_CENTER_Y - 50.0),   # Row 2: Lower-mid-left
    (-130.0, WAFER_CENTER_Y - 50.0),  # Row 2: Lower-far-left edge
    (-140.0, WAFER_CENTER_Y),         # Row 3: Center-far-left edge
    (-70.0, WAFER_CENTER_Y),          # Row 3: Center-mid-left
    (0.0, WAFER_CENTER_Y),            # Row 3: Wafer center
    (70.0, WAFER_CENTER_Y),           # Row 3: Center-mid-right
    (140.0, WAFER_CENTER_Y),          # Row 3: Center-far-right edge
    (120.0, WAFER_CENTER_Y + 70.0),   # Row 4: Upper-far-right edge
    (50.0, WAFER_CENTER_Y + 70.0),    # Row 4: Upper-mid-right
    (-50.0, WAFER_CENTER_Y + 70.0),   # Row 4: Upper-mid-left
    (-120.0, WAFER_CENTER_Y + 70.0),  # Row 4: Upper-far-left edge
    (-70.0, WAFER_CENTER_Y + 120.0),  # Row 5: Top-left edge
    (0.0, WAFER_CENTER_Y + 140.0),    # Row 5: Top-center edge
    (70.0, WAFER_CENTER_Y + 120.0),   # Row 5: Top-right edge
    HOME_END_EFFECTOR_IK_XY_MM,       # Return to Home (0.0, 204.3517 mm; exact CAD homing-switch pose)
]


# ==========================================
# 2. WAFER PAD LAYOUT & CHAMBER CHECKS
# ==========================================
def generate_wafer_pad_grid():
    """Return list of (ix, iy, cx, cy, x0, y0) for all 1 cm pads inside the 300 mm wafer."""
    pitch_x = PAD_WIDTH_MM + PAD_GAP_MM
    pitch_y = PAD_HEIGHT_MM + PAD_GAP_MM
    max_ix = int(np.ceil(WAFER_RADIUS / pitch_x))
    max_iy = int(np.ceil(WAFER_RADIUS / pitch_y))

    pads = []
    for ix in range(-max_ix, max_ix + 1):
        for iy in range(-max_iy, max_iy + 1):
            cx = WAFER_CENTER_X + ix * pitch_x
            cy = WAFER_CENTER_Y + iy * pitch_y
            x0 = cx - PAD_WIDTH_MM / 2.0
            y0 = cy - PAD_HEIGHT_MM / 2.0
            corners = [
                (x0, y0),
                (x0 + PAD_WIDTH_MM, y0),
                (x0, y0 + PAD_HEIGHT_MM),
                (x0 + PAD_WIDTH_MM, y0 + PAD_HEIGHT_MM),
            ]
            if all(
                np.hypot(px - WAFER_CENTER_X, py - WAFER_CENTER_Y) <= WAFER_RADIUS
                for px, py in corners
            ):
                pads.append((ix, iy, cx, cy, x0, y0))
    return pads


def generate_wafer_pads():
    """Return (x0, y0) bottom-left corners for all 1 cm pads inside the 300 mm wafer."""
    return [(x0, y0) for _, _, _, _, x0, y0 in generate_wafer_pad_grid()]


def get_wafer_edge_waypoints():
    """Return an ordered loop of (cx, cy) centers for all outermost edge chips on the wafer."""
    grid = generate_wafer_pad_grid()
    occupied = {(ix, iy) for ix, iy, _, _, _, _ in grid}
    edge_pads = [
        (cx, cy)
        for ix, iy, cx, cy, _, _ in grid
        if any(
            (ix + dx, iy + dy) not in occupied
            for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1))
        )
    ]
    # Sort counter-clockwise starting from the bottom edge (-pi/2)
    edge_pads.sort(
        key=lambda p: (
            np.arctan2(p[1] - WAFER_CENTER_Y, p[0] - WAFER_CENTER_X) + np.pi / 2.0
        )
        % (2.0 * np.pi)
    )
    if edge_pads:
        edge_pads.append(edge_pads[0])  # Close the perimeter loop
    return edge_pads


def check_chamber_bounds(px: float, py: float, eL: tuple, eR: tuple) -> float:
    """Verify all linkage joints stay inside the circular chamber and return min wall clearance."""
    mL = (-D / 2.0, 0.0)
    mR = (D / 2.0, 0.0)
    max_r = CHAMBER_RADIUS - ARM_CLEARANCE_MM

    # Because the circular chamber is convex, keeping all link endpoints inside
    # guarantees every point along all four straight links stays inside the chamber.
    points = [
        ("Left motor", mL),
        ("Right motor", mR),
        ("Left elbow", eL),
        ("Right elbow", eR),
        ("Probe tip", (px, py)),
    ]
    min_clearance = float("inf")
    for name, (jx, jy) in points:
        dist = float(np.hypot(jx - CHAMBER_CENTER_X, jy - CHAMBER_CENTER_Y_RESOLVED))
        clearance = CHAMBER_RADIUS - dist
        min_clearance = min(min_clearance, clearance)
        if dist > max_r:
            raise ValueError(
                f"{name} at ({jx:.1f}, {jy:.1f}) mm exceeds the "
                f"{CHAMBER_DIAMETER:.0f} mm chamber wall (r={dist:.1f} > {max_r:.1f} mm)."
            )

    return min_clearance


# ==========================================
# 3. INVERSE KINEMATICS & SINGULARITY CHECK
# ==========================================
def unwrap_deg(prev_deg: float, new_deg: float) -> float:
    """Keep motor angles continuous across the +/-180 deg branch cut."""
    delta = (new_deg - prev_deg + 180.0) % 360.0 - 180.0
    return prev_deg + delta


def solve_5bar_ik(x: float, y: float):
    """Solve 5-bar inverse kinematics for probe tip P = (x, y) in mm.

    Returns:
        (thetaL_deg, thetaR_deg, elbowL_xy, elbowR_xy, transmission_deg, wall_clearance_mm)
    """
    motors = [(-D / 2.0, 0.0, ELBOW_L), (D / 2.0, 0.0, ELBOW_R)]
    angles_deg = []
    elbows = []

    for xm, ym, sign in motors:
        dx, dy = x - xm, y - ym
        r = float(np.hypot(dx, dy))

        if r > (L1 + L2) or r < abs(L1 - L2) or r == 0.0:
            raise ValueError(
                f"Target ({x:.1f}, {y:.1f}) is outside workspace (r={r:.1f} mm, "
                f"valid range [{abs(L1 - L2):.1f}, {L1 + L2:.1f}] mm)."
            )

        phi = np.arctan2(dy, dx)
        cos_beta = np.clip((L1**2 + r**2 - L2**2) / (2.0 * L1 * r), -1.0, 1.0)
        theta = phi + sign * np.arccos(cos_beta)

        ex = xm + L1 * np.cos(theta)
        ey = ym + L1 * np.sin(theta)
        angles_deg.append(float(np.degrees(theta)))
        elbows.append((float(ex), float(ey)))

    wall_clearance = check_chamber_bounds(x, y, elbows[0], elbows[1])

    # Check transmission angle between the two upper links at the probe joint P
    vL = np.array([elbows[0][0] - x, elbows[0][1] - y])
    vR = np.array([elbows[1][0] - x, elbows[1][1] - y])
    denom = np.linalg.norm(vL) * np.linalg.norm(vR)
    cos_gamma = np.clip(np.dot(vL, vR) / denom, -1.0, 1.0)
    gamma_deg = float(np.degrees(np.arccos(cos_gamma)))

    return angles_deg[0], angles_deg[1], elbows[0], elbows[1], gamma_deg, wall_clearance


# ==========================================
# 4. PATH INTERPOLATION & G-CODE GENERATION
# ==========================================
def build_trajectory_and_gcode(waypoints, filename: str = "chip_test.gcode"):
    """Interpolate straight-line segments between waypoints and write GRBL G-code."""
    if len(waypoints) < 2:
        raise ValueError("At least 2 waypoints are required.")

    tL0, tR0, eL0, eR0, g0, c0 = solve_5bar_ik(*waypoints[0])
    frames = [(waypoints[0][0], waypoints[0][1], eL0, eR0, tL0, tR0, g0, c0)]
    prev_tL, prev_tR = tL0, tR0

    gcode = [
        "; 5-Bar Linkage Chip Testing G-Code (X=Left deg, Y=Right deg)",
        f"; Geometry: Wide-base crossed lower arms (D={D:.1f}, L1={L1:.1f}, L2={L2:.1f} mm)",
        "; Prerequisite: Set $1=255 (lock motors) and $100/$101=8.889 (1/16 step)",
        "G21 ; Units (mapped to degrees via $100/$101)",
        "G90 ; Absolute positioning",
        f"G92 X{tL0:.3f} Y{tR0:.3f} ; Define current home pose angles",
        "",
    ]

    singularity_warnings = 0

    for i in range(1, len(waypoints)):
        p_start = np.array(waypoints[i - 1], dtype=float)
        p_end = np.array(waypoints[i], dtype=float)
        dist = float(np.linalg.norm(p_end - p_start))
        n_steps = max(1, int(np.ceil(dist / STEP_MM)))

        gcode.append(
            f"; --- Move to Waypoint {i}: ({p_end[0]:.1f}, {p_end[1]:.1f}) mm ---"
        )
        for k in range(1, n_steps + 1):
            px, py = p_start + (p_end - p_start) * (k / n_steps)
            tL, tR, eL, eR, gamma, clearance = solve_5bar_ik(float(px), float(py))

            tL = unwrap_deg(prev_tL, tL)
            tR = unwrap_deg(prev_tR, tR)
            prev_tL, prev_tR = tL, tR

            if gamma < GAMMA_MIN_DEG or gamma > GAMMA_MAX_DEG:
                singularity_warnings += 1
                print(
                    f"WARNING: Near singularity at ({px:.1f}, {py:.1f})! "
                    f"Forearm angle = {gamma:.1f} deg"
                )

            gcode.append(f"G1 X{tL:.3f} Y{tR:.3f} F{FEED_DEG_PER_MIN:.1f}")
            frames.append((float(px), float(py), eL, eR, tL, tR, gamma, clearance))

        # Wait for vibrations to settle, then hold locked while probing
        gcode.append(f"G4 P{SETTLE_TIME_S:.2f} ; Wait for arm to settle")
        gcode.append("; [Insert Z-probe lower command here]")
        gcode.append(f"G4 P{PROBE_TIME_S:.2f} ; Hold probe locked on pad")
        gcode.append("; [Insert Z-probe lift command here]")
        gcode.append("")

    with open(filename, "w", encoding="utf-8") as f:
        f.write("\n".join(gcode))

    gammas = [fr[6] for fr in frames]
    clearances = [fr[7] for fr in frames]
    print(f"Saved {len(gcode)} lines to '{filename}' ({len(frames)} trajectory points).")
    print(
        f"Home pose: Theta_L = {tL0:.3f} deg, Theta_R = {tR0:.3f} deg | "
        f"Upper-link angle: {min(gammas):.1f}..{max(gammas):.1f} deg ({singularity_warnings} warnings) | "
        f"Min chamber wall clearance: {min(clearances):.1f} mm."
    )
    return frames


# ==========================================
# 5. ANIMATE / PLOT THE 5-BAR LINKAGE
# ==========================================
def animate_robot(
    frames,
    waypoints,
    title_suffix: str = "",
    save_plot: str | None = None,
    save_gif: str | None = None,
    gif_stride: int = 4,
    show: bool = True,
):
    """Animate the 5-bar linkage inside the chamber over the patterned wafer."""
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_aspect("equal")
    ax.grid(True, linestyle="--", alpha=0.35)

    pad_margin = 20.0
    ax.set_xlim(
        CHAMBER_CENTER_X - CHAMBER_RADIUS - pad_margin,
        CHAMBER_CENTER_X + CHAMBER_RADIUS + pad_margin,
    )
    ax.set_ylim(
        CHAMBER_CENTER_Y_RESOLVED - CHAMBER_RADIUS - pad_margin,
        CHAMBER_CENTER_Y_RESOLVED + CHAMBER_RADIUS + pad_margin,
    )
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    suffix = f" — {title_suffix}" if title_suffix else ""
    ax.set_title(
        f"5-Bar Prober ({CHAMBER_DIAMETER:.0f} mm Chamber, "
        f"{WAFER_DIAMETER:.0f} mm Wafer, {BASE_TO_WAFER_GAP:.1f} mm Gap){suffix}"
    )

    # 500 mm circular chamber boundary
    chamber_circle = Circle(
        (CHAMBER_CENTER_X, CHAMBER_CENTER_Y_RESOLVED),
        CHAMBER_RADIUS,
        facecolor="#f7f9fc",
        edgecolor="#222222",
        linewidth=2.5,
        zorder=0,
        label=f"Chamber ({CHAMBER_DIAMETER:.0f} mm)",
    )
    ax.add_patch(chamber_circle)

    # 300 mm wafer disc (positioned as far up as possible in the chamber)
    wafer_circle = Circle(
        (WAFER_CENTER_X, WAFER_CENTER_Y),
        WAFER_RADIUS,
        facecolor="#dce8f7",
        edgecolor="#4a6fa5",
        linewidth=1.8,
        zorder=1,
        label=f"Wafer ({WAFER_DIAMETER:.0f} mm)",
    )
    ax.add_patch(wafer_circle)

    # 1 cm (10 mm) rectangular chip pads
    pad_origins = generate_wafer_pads()
    pad_patches = [
        Rectangle((x0, y0), PAD_WIDTH_MM, PAD_HEIGHT_MM) for x0, y0 in pad_origins
    ]
    pad_collection = PatchCollection(
        pad_patches,
        facecolor="#b7d0ec",
        edgecolor="#6d8eb5",
        linewidth=0.6,
        alpha=0.85,
        zorder=2,
    )
    ax.add_collection(pad_collection)

    # Base-to-wafer perimeter gap annotation
    ax.annotate(
        "",
        xy=(0.0, BASE_TO_WAFER_GAP),
        xytext=(0.0, 0.0),
        arrowprops=dict(arrowstyle="<->", color="#555555", lw=1.2),
        zorder=3,
    )
    ax.text(
        4.0,
        BASE_TO_WAFER_GAP / 2.0,
        f"{BASE_TO_WAFER_GAP:.1f} mm",
        fontsize=8,
        color="#333333",
        va="center",
        zorder=3,
    )

    # Wide motor baseline (D = 310.0 mm)
    mL, mR = (-D / 2.0, 0.0), (D / 2.0, 0.0)
    ax.plot([mL[0], mR[0]], [mL[1], mR[1]], "ks--", linewidth=1.8, alpha=0.75, zorder=4, label=f"Motor Baseline ({D:.0f} mm)")

    # Target waypoints / chip pads
    wp_x = [p[0] for p in waypoints]
    wp_y = [p[1] for p in waypoints]
    ax.scatter(wp_x, wp_y, color="#ff7f0e", s=28, zorder=5, label="Target Pads")
    ax.scatter(
        [waypoints[0][0]],
        [waypoints[0][1]],
        color="#9467bd",
        s=75,
        marker="*",
        zorder=6,
        label="Home",
    )

    armL_line, = ax.plot([], [], "o-", color="#1f77b4", lw=3.2, zorder=7, label="Left Motor Chain")
    armR_line, = ax.plot([], [], "o-", color="#d62728", lw=3.2, zorder=7, label="Right Motor Chain")
    probe_dot, = ax.plot([], [], "o", color="#2ca02c", markeredgecolor="black", markersize=7, zorder=9, label="Probe Head P")
    trace_line, = ax.plot([], [], "--", color="#2ca02c", lw=1.6, zorder=6, label="Probe Path")
    info_text = ax.text(
        0.02,
        0.98,
        "",
        transform=ax.transAxes,
        va="top",
        fontsize=9,
        zorder=10,
        bbox=dict(boxstyle="round,pad=0.3", facecolor="white", alpha=0.9),
    )
    ax.legend(loc="lower right", fontsize=7.5, framealpha=0.92)

    all_x = [fr[0] for fr in frames]
    all_y = [fr[1] for fr in frames]

    def update(idx):
        px, py, eL, eR, tL, tR, gamma, clearance = frames[idx]
        armL_line.set_data([mL[0], eL[0], px], [mL[1], eL[1], py])
        armR_line.set_data([mR[0], eR[0], px], [mR[1], eR[1], py])
        probe_dot.set_data([px], [py])
        trace_line.set_data(all_x[: idx + 1], all_y[: idx + 1])

        status = (
            "WARNING: NEAR SINGULARITY"
            if (gamma < GAMMA_MIN_DEG or gamma > GAMMA_MAX_DEG)
            else f"OK (Wall Clearance: {clearance:4.1f} mm)"
        )
        info_text.set_text(
            f"Probe: ({px:5.1f}, {py:5.1f}) mm\n"
            f"Theta L: {tL:6.1f}° | Theta R: {tR:6.1f}°\n"
            f"Transmission Angle: {gamma:5.1f}° | {status}"
        )
        return armL_line, armR_line, probe_dot, trace_line, info_text

    if save_gif:
        indices = list(range(0, len(frames), max(1, gif_stride)))
        if indices[-1] != len(frames) - 1:
            indices.append(len(frames) - 1)
        ani_gif = FuncAnimation(fig, update, frames=indices, interval=40, repeat=False)
        ani_gif.save(save_gif, writer=PillowWriter(fps=25), dpi=110)
        print(f"Saved animation GIF to '{save_gif}' ({len(indices)} frames).")

    if save_plot:
        update(len(frames) - 1)
        fig.savefig(save_plot, dpi=150, bbox_inches="tight")
        print(f"Saved plot snapshot to '{save_plot}'.")

    if show:
        ani = FuncAnimation(fig, update, frames=len(frames), interval=20, repeat=False)
        plt.show()
        return ani

    plt.close(fig)
    return None


def main():
    parser = argparse.ArgumentParser(
        description="5-Bar Linkage G-Code Generator & Visualizer"
    )
    parser.add_argument(
        "--mode",
        choices=["full", "edges", "both"],
        default="both",
        help="Trajectory mode: 'full' wafer grid, 'edges' perimeter test, or 'both' (default: both)",
    )
    parser.add_argument(
        "-o",
        "--output",
        default="chip_test.gcode",
        help="Output G-code filename for full-wafer run (default: chip_test.gcode)",
    )
    parser.add_argument(
        "--save-plot",
        default=None,
        help="Optional path to save a PNG snapshot of the linkage and probe path",
    )
    parser.add_argument(
        "--save-gif",
        default=None,
        help="Optional path to save an animated GIF of the trajectory",
    )
    parser.add_argument(
        "--no-plot",
        action="store_true",
        help="Generate G-code without opening the interactive animation window",
    )
    args = parser.parse_args()

    runs = []
    if args.mode in ("full", "both"):
        runs.append(("Full Wafer Sweep", WAYPOINTS, args.output, args.save_plot, args.save_gif))
    if args.mode in ("edges", "both"):
        edge_out = (
            args.output
            if args.mode == "edges"
            else args.output.replace(".gcode", "_edges.gcode")
            if args.output.endswith(".gcode")
            else f"{args.output}_edges.gcode"
        )
        edge_plot = (
            args.save_plot
            if args.mode == "edges"
            else args.save_plot.replace(".png", "_edges.png")
            if args.save_plot and args.save_plot.endswith(".png")
            else None
        )
        edge_gif = (
            args.save_gif
            if args.mode == "edges"
            else args.save_gif.replace(".gif", "_edges.gif")
            if args.save_gif and args.save_gif.endswith(".gif")
            else None
        )
        runs.append(
            ("Wafer Edge-Case Sweep (80 Edge Chips)", get_wafer_edge_waypoints(), edge_out, edge_plot, edge_gif)
        )

    for label, wps, out_file, plot_file, gif_file in runs:
        print(f"\n=== {label} ===")
        trajectory = build_trajectory_and_gcode(wps, out_file)
        if not args.no_plot or plot_file or gif_file:
            animate_robot(
                trajectory,
                wps,
                title_suffix=label,
                save_plot=plot_file,
                save_gif=gif_file,
                show=not args.no_plot,
            )


if __name__ == "__main__":
    main()
