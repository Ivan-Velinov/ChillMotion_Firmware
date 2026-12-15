# ChillMotion Prober — 5-Bar Linkage G-Code Generator & Visualizer

A single-file Python tool (`five_bar_prober.py`) for a 5-bar parallel linkage chip prober. Given a list of target `(x, y)` pad coordinates in millimeters, it:

1. Solves the **5-bar inverse kinematics (IK)** for the left and right base motor angles.
2. Checks workspace bounds and **forearm transmission angles** to flag near-singularity poses.
3. Subdivides each move into straight-line segments and exports a **GRBL-compatible `.gcode` file** (`chip_test.gcode`).
4. Animates the linkage in **Matplotlib** so you can visually inspect the motion before running on hardware.

![5-Bar Linkage Simulation Preview](linkage_preview.png)

---

## How the Script Works

### 1. Mapping a 5-Bar Linkage to GRBL
Standard GRBL expects linear `X`/`Y` axes in millimeters, whereas a 5-bar linkage is driven by two rotary base motors. `five_bar_prober.py` bridges this without modifying GRBL:

- **Degrees as GRBL units:** `X` in G-code represents the left motor angle $\theta_L$ (deg), and `Y` represents the right motor angle $\theta_R$ (deg).
- **Steps-per-degree calibration:** Configure GRBL `$100` and `$101` using:

  $$\text{steps/deg} = \frac{\text{steps/rev} \times \text{microstepping}}{360^\circ}$$

  For $1.8^\circ$ NEMA 17 motors (`200` steps/rev) at `1/16` microstepping, this is $\frac{200 \times 16}{360} = \mathbf{8.889\text{ steps/deg}}$.
- **Home pose initialization:** A `G92 X<theta_L0> Y<theta_R0>` command is placed at the top of the generated `.gcode` file so GRBL knows the physical starting angles at `WAYPOINTS[0]`.

### 2. Script Structure (`five_bar_prober.py`)
- **Configuration (top of file):**
  - `D`, `L1`, `L2`: Wide motor spacing (`340.0 mm`), crossed lower motor-arm length (`280.0 mm`), and upper forearm length (`200.0 mm`) meeting at the single probe head joint `P`.
  - `ELBOW_L`, `ELBOW_R`: Elbow bend signs (`-1, +1`) so the motor-driven lower arms cross on stacked Z planes to the opposite elbow bearings while the forearms rise in an inverted `V` to meet at `P`.
  - `CHAMBER_DIAMETER`, `WAFER_TOP_CLEARANCE_MM`, `CHAMBER_CENTER_Y`, `ARM_CLEARANCE_MM`: Circular chamber size (`500.0 mm`), top clearance (`0.0 mm` so the wafer sits as far up as possible in the chamber), center override, and radial wall clearance.
  - `WAFER_DIAMETER`, `BASE_TO_WAFER_GAP`: Wafer size (`300.0 mm`) and configurable distance (`21.8 mm`) from the base (`y = 0`) to the closest wafer perimeter.
  - `PAD_WIDTH_MM`, `PAD_HEIGHT_MM`, `PAD_GAP_MM`: `10.0 mm × 10.0 mm` (`1 cm`) rectangular chip pad grid geometry.
  - `FEED_DEG_PER_MIN`, `SETTLE_TIME_S`, `PROBE_TIME_S`, `STEP_MM`: Motion speed, dwell times, and linear interpolation step size.
  - `WAYPOINTS`: Ordered list of `(x, y)` probe coordinates in mm across the wafer (origin `(0, 0)` is halfway between the two motor shafts).
- **Wafer & Chamber Checks (`generate_wafer_pad_grid`, `get_wafer_edge_waypoints`, `check_chamber_and_collisions`):**
  - `generate_wafer_pad_grid` lays out all `10 mm × 10 mm` rectangular pads that fit completely inside the `300 mm` wafer (657 pads).
  - `get_wafer_edge_waypoints` extracts an ordered counter-clockwise loop around all 80 outermost edge chips on the wafer rim for edge-case clipping tests.
  - `check_chamber_and_collisions` verifies that both motors, both elbows, and the probe tip remain inside the `500 mm` chamber and reports live radial wall clearance.
- **Inverse Kinematics (`solve_5bar_ik`):**
  - Solves each 2-link arm independently relative to $M_L = (-D/2, 0)$ and $M_R = (+D/2, 0)$.
  - Raises a `ValueError` if any target falls outside $[|L_1 - L_2|,\; L_1 + L_2]$, exceeds the chamber boundary, or causes an arm crossing.
  - Computes the forearm transmission angle $\gamma$ at the probe holder and warns if $\gamma < 30^\circ$ or $\gamma > 150^\circ$.
- **Trajectory & G-Code (`build_trajectory_and_gcode`):**
  - Subdivides each segment into steps of at most `STEP_MM` so the probe travels in a straight line in Cartesian space.
  - Uses `unwrap_deg` to keep motor angles continuous across the $\pm 180^\circ$ branch cut.
  - Emits `G1` moves followed by `G4` settle/probe dwells and placeholder comments for Z-probe actuation.
- **Visualizer (`animate_robot`):**
  - Plots the base, left/right arms, waypoints, home star marker, traced probe path, and a live readout of `(x, y)`, `Theta L`, `Theta R`, and `Forearm Angle`.

---

## Setup & How to Run

### Prerequisites
- Python 3.10+ with `numpy` and `matplotlib`.

If you are using the workspace virtual environment (`.venv`), dependencies are already installed. Otherwise, install them with:

```powershell
pip install numpy matplotlib
```

### Running the Script

Run with the workspace `.venv` to generate `chip_test.gcode` and open the interactive animation:

```powershell
.venv\Scripts\python.exe five_bar_prober.py
```

### Command-Line Options

| Flag | Description | Default |
| --- | --- | --- |
| `--mode` | `full` (whole-wafer grid), `edges` (80 outermost edge chips), or `both` | `both` |
| `-o`, `--output` | Output G-code file path | `chip_test.gcode` |
| `--save-plot` | Save a PNG snapshot of the linkage and full probe path | `None` |
| `--save-gif` | Save an animated GIF of the trajectory | `None` |
| `--no-plot` | Export G-code without opening the animation window | `False` |

**Examples:**

```powershell
# Run interactive full-wafer and edge-case animations
.venv\Scripts\python.exe five_bar_prober.py --mode both

# Run only the 80-chip wafer-edge clipping test
.venv\Scripts\python.exe five_bar_prober.py --mode edges

# Export G-code, PNG snapshots, and GIF animations headlessly
.venv\Scripts\python.exe five_bar_prober.py --mode both --no-plot --save-plot linkage_preview.png --save-gif wafer_test.gif
```

---

## GRBL Configuration & Hardware Checklist

Before streaming `chip_test.gcode` to your controller (e.g., via Universal Gcode Sender or `pyserial`), apply these one-time GRBL settings (assuming `1/16` microstepping):

| Setting | Value | Purpose |
| --- | --- | --- |
| `$1` | `255` | Keep both motors permanently locked so arms do not drift |
| `$100` | `8.889` | X-axis (Left motor) steps per degree |
| `$101` | `8.889` | Y-axis (Right motor) steps per degree |
| `$110`, `$111` | `1200` | Max rate (`1200 deg/min` = `20 deg/s`) |
| `$120`, `$121` | `30` | Gentle acceleration (`30 deg/s^2`) |

*(For `1/8` microstepping, set `$100=4.444` and `$101=4.444`.)*

**Pre-run checks:**
1. Verify `ELBOW_L` / `ELBOW_R` in the animation match your physical assembly.
2. Confirm the forearm transmission angle stays well away from $0^\circ$ or $180^\circ$ (ideally $45^\circ\text{–}135^\circ$).
3. Confirm positive `X`/`Y` G-code commands rotate both motors counterclockwise; if either spins backward, invert its direction bit in GRBL with `$3`.
4. Position the physical arms at `WAYPOINTS[0]` before starting the job so `G92` matches reality.

---

## Desktop GUI (One-Click Launch & Live GRBL Control)

For interactive wafer probing, speed/timing tuning, JSON presets, live 5-bar arm animation, and direct Arduino Uno GRBL streaming (plus built-in Dry-Run simulation), double-click `launch_prober_gui.bat` or run:

```powershell
.\launch_prober_gui.bat
```

- Launches in **Dry-Run Mode ON** and **`1/16` × `1:1` direct drive (`$100=$101=8.889 steps/deg`)** by default for safe benchtop startup.
- See [docs/gui_quickstart.md](docs/gui_quickstart.md) for the full walkthrough, E-Stop / re-home safeguards, and live COM-port checklist.
