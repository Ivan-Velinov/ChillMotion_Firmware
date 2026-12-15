# ChillMotion Prober — 5-Bar Parallel Linkage Wafer Prober

Desktop control application, GRBL 1.1 G-code trajectory controller, and deterministic physics/kinematics validation suite for the ChillMotion 5-bar parallel linkage 300 mm silicon wafer prober.

![ChillMotion 5-Bar Linkage Workspace Preview](docs/assets/linkage_preview.png)

---

## Architecture (Single Source of Truth)

All physical CAD dimensions, kinematics, workspace guards, patterns, and GRBL G-code planning live in one canonical package (`chillmotion/`):

| Directory / File | Responsibility |
| :--- | :--- |
| `chillmotion/cad_parameters.py` | Authoritative Autodesk Fusion 360 dimensions & component masses (`D = 310.0 mm`, `L1 = 258.5 mm`, `L2 = 172.0 mm`, `ELBOW_L = -1`, `ELBOW_R = +1`, `WAFER_CENTER_Y = 204.3 mm`, `BASE_TO_WAFER_GAP = 54.3 mm`, home datum `0° / 180°`). Root `cad_parameters.py` is kept as a thin compatibility shim. |
| `chillmotion/config.py` | Single hardware, chamber (`500 mm`), singularity (`10°–170°`), drive train (`1/16` A4988 × `1:1` direct drive default, `$100=$101=8.889 steps/deg`), motion (`30 deg/s`, `120 deg/s²`), Z-probe (`M3 S0` / `M3 S90`), and dwell/holding-torque (`$1=255`) configuration. |
| `chillmotion/kinematics.py` | Canonical 5-bar IK, FK, Jacobian, chamber bounds, transmission-angle singularity guard, step/GRBL angle conversion, 657-pad wafer grid, and `±0.5`-step quantization math. |
| `chillmotion/gcode.py` | `GrblGcodeController` (explicit `return_to_home` and `probe_waypoints` flags, strict `ProbeSafetyError` guard, zero mid-run `$1=` writes) and non-blocking `GrblNonBlockingStreamer`. |
| `chillmotion/patterns.py` & `presets.py` | Seven probing patterns, CSV import/export, `ProberConfig`, live accuracy/step-rate metrics, and `chillmotion/default_presets.json`. |
| `gui/` | PySide6 desktop GUI with Dry-Run GRBL 1.1 simulator (`MockGrblTransport`) and live Arduino Uno + CNC Shield v3 streaming (`PySerialGrblTransport`), `$$` settings diffing, and real-time `!` / `~` / `0x18` controls. |
| `simulation/` | Trapezoidal motion profile simulator, RK4 dwell-drift physics model, G-code safety auditor, dual-version wafer offset comparison, 2D movable-chamber optimizer, and `validate_prober.py`. |
| `archive/mcu_firmware/` | Archived standalone non-GRBL C++17 MCU firmware prototype (retained for reference; active hardware runs GRBL 1.1). |
| `docs/` | Operator quickstart ([gui_quickstart.md](docs/gui_quickstart.md)) and engineering trade studies ([wafer_offset_justification.md](docs/wafer_offset_justification.md), [optimal_chamber_layout.md](docs/optimal_chamber_layout.md)). |

---

## Quickstart — Desktop GUI

- **Windows:** Double-click `launch_prober_gui.bat` (or run `.\launch_prober_gui.bat`).
- **macOS:** Double-click `launch_prober_gui.command` (or run `./launch_prober_gui.command`).

Both launchers automatically create `.venv`, install `requirements.txt`, perform an editable install (`--no-deps -e .`) if `chillmotion` is not yet installed, and start the GUI in safe **Dry-Run Mode ON** with **`1/16` × `1:1` direct drive (`$100=$101=8.889 steps/deg`)**.

See [docs/gui_quickstart.md](docs/gui_quickstart.md) for the live Arduino Uno + CNC Shield v3 setup checklist, alignment jig procedure, and E-Stop / re-home safeguards.

---

## CLI & Validation Commands

```bash
# Run all Python unit & safety regression tests
.venv/bin/python -m unittest discover -s tests -v

# Run full simulation, dynamics, drift, and GRBL G-code validation suite
.venv/bin/python simulation/validate_prober.py --no-plots

# Generate GRBL G-code from CLI (with dry-run streaming verification)
.venv/bin/python -m chillmotion.gcode --demo --dry-run -o /tmp/demo_job.gcode

# Verify desktop GUI offscreen startup & safe defaults
.venv/bin/python -m gui.prober_gui --check-only
```

---

## GRBL 1.1 Hardware Reference (Arduino Uno + CNC Shield v3 + A4988)

On live connect, the GUI reads GRBL's current `$$` settings and writes **only mismatched** parameters to minimize ATmega328P EEPROM wear:

| Setting | Benchtop `1:1` Default | Geared `6:1` Spec (`≤ 0.25 mm`) | Purpose |
| :--- | ---: | ---: | :--- |
| `$1` | `255` | `255` | Keep stepper coils permanently energized (zero dwell drift) |
| `$21` | `0` | `0` | Hard limits OFF (southern wafer pads swing past `0° / 180°` pass-through switches) |
| `$100`, `$101` | `8.889` | `53.333` | Left / Right motor `steps/deg` at `1/16` microstepping (`200 × 16 × gear / 360`) |
| `$110`, `$111` | `1800.0` | `1800.0` | Max joint speed (`30.0 deg/s`) |
| `$120`, `$121` | `120.0` | `120.0` | Smooth joint acceleration (`120.0 deg/s²`) |
