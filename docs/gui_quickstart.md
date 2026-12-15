# ChillMotion Prober — Desktop GUI Quickstart

The desktop GUI provides one-click setup and full live control over the Python GRBL G-code controller (`firmware/gcode_controller.py`), real-time Arduino Uno serial streaming, tuning parameters, and interactive wafer probing patterns.

---

## 1. One-Click Launch (Windows)

Double-click **`launch_prober_gui.bat`** in the repository root (or run it from PowerShell):

```powershell
.\launch_prober_gui.bat
```

The launcher automatically:
1. Creates `.venv` if it does not exist yet (using `uv` or `python -m venv`).
2. Installs any missing packages from `requirements.txt` (`PySide6-Essentials`, `pyserial`, `matplotlib`, `numpy`).
3. Starts `gui/prober_gui.py` in **safe Dry-Run Mode**.

---

## 2. Safe Startup Defaults

At launch, the GUI intentionally enables two benchtop safeguards:
- **Dry-Run Mode = ON:** Uses an in-process GRBL 1.1 simulator (`MockGrblTransport`) so every button, pattern, live 5-bar arm animation, pause, and E-stop flow can be tested without hardware connected.
- **Default Drive Train = `1/16` A4988 × `1:1` Direct Drive (`$100/$101 = 8.889 steps/deg`):** Matches the current physical benchtop rig so you cannot accidentally stream `6:1` commands into `1:1` motors.

---

## 3. Testing in Dry-Run Mode (No Arduino Needed)

1. Leave **Dry-Run Mode** checked at the top bar and click **Connect**.
   - *(Optional)* Enable **Fast-Forward Dwells (10x)** to test `30.0 s` Official dwells rapidly.
2. In **Run & Manual**, pick a pattern from the dropdown (e.g., **Demo Showcase Pattern** or **Full Wafer Serpentine**) and inspect the planned path on the wafer map.
3. Click **Start Job** to watch the live 5-bar arms trace the wafer, see pad completion update after GRBL reports `Idle`, and test **Pause (`!`)**, **Resume (`~`)**, **Stop Safely**, or **EMERGENCY STOP (`0x18`)**.
4. In **Custom / Interactive Selection**, click pads directly on the wafer map to toggle them on/off, or load/save a `x_mm,y_mm` CSV file.
5. Click **Export `.gcode`** anytime to save a standalone GRBL file.

---

## 4. Live Arduino Uno + CNC Shield v3 Checklist

1. Uncheck **Dry-Run Mode**, click **Refresh**, select your Arduino Uno's COM port (`115200` baud), and click **Connect**.
2. Align both lower arms (`Pipe C`) **stacked directly over the base tie bar (`Pipe E`)** (`θ_L = 0.0°`, `θ_R = 180.0°`, probe at `(0.0, 137.37) mm`) using a straightedge or alignment clip, then click **Set Home (G92)** (emits `G92 X0.0000 Y180.0000`).
   - **Important:** **Remove the alignment straightedge/clip before jogging or starting a job.**
3. Open **Tuning & Hardware** to verify:
   - **Gear Ratio** & **Microstepping** match your physical rig (`1:1` direct drive vs. geared reduction) — changing these before a live run triggers a confirmation modal displaying `$100/$101`.
   - **Bench Speed Scale (`25–100%`)** (start at `25–50%` for initial hardware bring-up).
   - **Dwell Mode** (`Demo 2.0 s`, `Official 30.0 s`, or `Custom`).
   - **Wafer Layout** (`Baseline 204.3 mm`, `Fixed -10 mm 194.3 mm`, `Movable-Chamber Optimum 167.5 mm`, or `Custom`).
4. Run an **air-cut** (no wafer) first using **Demo Showcase Pattern** before probing real pads.

---

## 5. Emergency Stop & Safety Guards

- **Real-Time Control Bytes:** **Pause (`!`)**, **Resume (`~`)**, and **EMERGENCY STOP (`\x18`)** write directly to the serial port immediately—even mid-`G4 P30.00` dwell—without waiting for an `ok` response.
- **E-Stop Re-Home Guard:** Pressing **EMERGENCY STOP** sends GRBL soft-reset (`0x18`), which clears `G92` work offsets and locks the controller in `Fault`. You must click **Clear Fault (`$X`)** and then **Set Home (G92)** before any new `Start Job` or manual `Jog to XY` is permitted.
- **Probe-Retract Guard:** Every `G1` move (including manual XY jogs and `Stop Safely`) automatically enforces `PROBE_RETRACT_CMD` (`M3 S0`) before moving.
- **Raw Console Lock:** Manual G-code console input is disabled during active streaming so extra `ok` replies cannot desynchronize the streamer.
- **Pass-Through Microswitches & GRBL Hard Limits (`$21=0`):** If Xurui XV-156 roller microswitches are mounted near `0° / 180°`, **GRBL Hard Limits must remain disabled (`$21=0`)** because probing the southern third of the `300 mm` wafer swings both arms past `0°` and `180°` (`θ_L` down to `-22.5°`, `θ_R` up to `+202.5°`).
