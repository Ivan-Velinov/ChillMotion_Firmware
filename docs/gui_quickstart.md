# ChillMotion Prober — Desktop GUI Quickstart

The desktop GUI provides one-click setup and operator-first control over the ChillMotion 5-bar wafer prober (`chillmotion.gcode`), real-time Arduino Uno GRBL 1.1 streaming, saved hardware profiles, and interactive wafer probing patterns.

---

## 1. One-Click Launch (Windows & macOS)

- **Windows:** Double-click **`launch_prober_gui.bat`** (or run `.\launch_prober_gui.bat`).
- **macOS:** Double-click **`launch_prober_gui.command`** (or run `./launch_prober_gui.command`).

Both launchers automatically:
1. Create `.venv` if it does not exist yet (using `uv` or `python -m venv`).
2. Install missing packages from `requirements.txt` (`PySide6-Essentials`, `pyserial`, `matplotlib`, `numpy`).
3. Install the editable local package (`--no-deps -e .`) if `chillmotion` is not yet installed.
4. Launch `python -m gui.app` in safe **Dry-Run Mode**.

---

## 2. Safe Startup Defaults

At launch, the GUI intentionally enforces two benchtop safeguards:
- **Dry-Run Mode = ON:** Uses an in-process GRBL 1.1 simulator (`MockGrblTransport`) so every workflow step, pattern, live 5-bar arm animation, pause/resume, and E-Stop recovery can be verified without hardware connected.
- **Default Drive Train = `1/16` A4988 × `1:1` Direct Drive (`8.889 steps/deg`):** Matches the benchtop rig so geared parameters cannot accidentally be streamed to direct-drive motors.

---

## 3. Streamlined Operator Workflow (`Operate` Tab)

1. **Connect (Top Bar):** Choose **Dry-Run** (optionally enable **Fast-Forward Dwells (10×)**) or **Live Hardware** (select serial port at `115200` baud) and click **Connect**.
   - On live connect, the controller queries GRBL's current `$$` EEPROM settings once and later writes **only mismatched** parameters to minimize EEPROM wear.
2. **1 · Readiness & Home:** Align both lower arms (`Pipe C`) stacked over the base tie bar (`Pipe E`) (`0.0° / 180.0°`, probe at `(0.0, 137.37) mm`) using the alignment clip, then click **Zero Home**.
   - **Important:** **Remove the alignment straightedge/clip before moving or starting a job.**
3. **2 · Probing Pattern:** Select a pattern (e.g., **Demo Showcase Pattern**, **5-Point Calibration**, **Full Wafer Serpentine**, or **Custom / Interactive Selection** to click pads on the wafer map or import/export CSV). Click **Export** anytime to save a standalone `.gcode` file.
4. **3 · Run Probing:** Click **Start Probing** to trace the wafer live. Use **Pause / Resume**, **Stop & Return Home**, or **E-STOP** at any time.
   - Note: Return-to-home travel automatically keeps the Z-probe retracted (zero probe deploy or dwell at home).

---

## 4. Hardware Setup & Profiles (`Setup` Tab)

Open **Setup** to load/save profiles (`chillmotion/default_presets.json`), switch wafer/chamber layouts (`Baseline 204.3 mm`, `Fixed -10 mm 194.3 mm`, `Movable-Chamber Optimum 167.5 mm`, or `Custom`), select **Gear Ratio** / **Microstepping**, adjust **Max Speed**, **Acceleration**, **Speed Scale (`25–100%`)**, and **Probing Dwell** (`Demo 2 s`, `Official 30 s`, or `Custom`), and inspect the live **Hardware Health** indicators.

---

## 5. Emergency Stop & Safety Guards

- **Real-Time Control Bytes:** **Pause**, **Resume**, and **E-STOP** transmit GRBL real-time control bytes (`!`, `~`, `0x18`) immediately—even mid-`30 s` dwell—without waiting for `ok`.
- **Stopping During a 30 s Dwell:** Because GRBL 1.1 cannot interrupt an active `G4` dwell without a soft-reset, clicking **Stop & Return Home** during a dwell enters **Stopping** state (`"Stopping after current dwell… (use E-STOP for immediate halt)"`) and retracts + returns home cleanly as soon as the dwell finishes (or press **E-STOP** for an immediate halt).
- **E-Stop Re-Home Guard:** Pressing **E-STOP** locks the controller in **Fault** and clears work offsets. Click **Clear Fault** in the top bar and then **Zero Home** before any new probing run, manual XY move, or manual probe deploy is permitted.
- **Unconditional Probe-Retract Guard:** Every XY move (including manual moves and **Stop & Return Home**) unconditionally retracts the Z-probe before traveling.
- **Developer Console Drawer:** Collapsed by default to keep the operator workspace uncluttered; expand **Developer Console** at the bottom to inspect raw GRBL TX/RX traffic or send manual commands while Idle (automatically locked during active runs).
- **Pass-Through Microswitches (`$21=0`):** Keep GRBL Hard Limits disabled (`$21=0`) because southern wafer pads swing past `0° / 180°`.
