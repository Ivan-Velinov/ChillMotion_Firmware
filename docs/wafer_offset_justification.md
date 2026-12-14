# Engineering Justification: `-10 mm` Wafer Placement Offset (`WAFER_CENTER_Y = 194.3 mm` vs. Baseline `204.3 mm`)

> **Status — Non-Destructive Analysis Only:** `cad_parameters.py` has **NOT** been modified. All baseline CAD constants (`WAFER_CENTER_IK_XY_MM = (0.0, 204.3)`, `BASE_TO_WAFER_GAP_MM = 54.3`) remain untouched pending team approval.

---

## 1. Executive Summary

Shifting the 300 mm silicon wafer **10.0 mm closer to the NEMA 17 motor baseline** — from **Version A (`WAFER_CENTER_Y = 204.3 mm`, gap `54.3 mm`)** to **Version B (`WAFER_CENTER_Y = 194.3 mm`, gap `44.3 mm`)** — is a strictly dominant kinematic and hardware improvement with zero reachability penalty (`657/657` pads reachable):

1. **Eliminates all high-amplification `gamma < 25 deg` pads:** Minimum transmission angle across the 657 wafer pads increases from **`22.28 deg`** (`7` pads / `1.07%` below `25 deg`) to **`27.47 deg`** (`0` pads / `0.00%` below `25 deg`), and minimum rim transmission angle improves from `17.56 deg` to `23.15 deg`.
2. **Maximizes chamber wall clearance:** Within the existing 500 mm chamber (`CHAMBER_CENTER_Y = 104.3 mm`), minimum radial wall clearance **more than doubles**, peaking at **`18.05 mm`** (up from `8.13 mm`). If the chamber is instead kept flush with the top of the wafer (`CHAMBER_CENTER_Y = 94.3 mm`), wall clearance remains a safe `8.13 mm`.
3. **Unlocks standard, lower-cost off-the-shelf gearing on Arduino Uno + CNC Shield v3 + A4988 (`1/16` max microstepping):**
   - For **100% of all 657 10×10 mm wafer pads** (`<= 0.25 mm` spec), the minimum integer gear ratio drops from **`5:1` (`0.2206 mm`)** to **`4:1` (`0.2362 mm`)** — achievable with an inexpensive **GT2 4:1 belt stage** (e.g., 20T-to-80T pulleys).
   - For **100% of the continuous 300 mm wafer rim** (`<= 0.25 mm` spec), the minimum integer gear ratio drops from **`6:1` (`0.2222 mm`)** to **`5:1` (`0.2162 mm`)** — achievable with a standard off-the-shelf **5:1 NEMA 17 planetary gearbox**.
   - At the current `6:1` firmware configuration, worst-case error improves by **14.3%** on pads (`0.1838 mm -> 0.1575 mm`) and **18.9%** on the full rim (`0.2222 mm -> 0.1801 mm`).
4. **Preserves full speed, torque margin, and zero-drift dwell:** Both versions pass all GRBL G-code safety checks (`--demo` 2 s and `--official` 30 s, zero mid-loop `$1=` EEPROM writes, strict `M3 S0` probe-retract before every `G1`, `>= 35.9 mm/s` on 10 mm moves, `39.23x` torque margin, and `0.0000 mm` energized dwell drift).

---

## 2. Side-by-Side Comparison: Version A (`204.3 mm`) vs. Version B (`194.3 mm`)

All values below are verbatim from `.venv\Scripts\python.exe simulation/validate_prober.py` (15/15 PASS):

| Metric | Version A: Baseline CAD (`204.3 mm`) | Version B: Proposed `-10 mm` (`194.3 mm`) | Delta / Impact |
| --- | ---: | ---: | --- |
| `WAFER_CENTER_Y` (IK plane) | `204.3 mm` | `194.3 mm` | `-10.0 mm` toward motor baseline |
| `BASE_TO_WAFER_GAP_MM` | `54.3 mm` | `44.3 mm` | `-10.0 mm` (plenty of clearance for 320 mm cold plate: `34.3 mm` gap) |
| Reachable 10×10 mm wafer pads | `657 / 657` (100%) | `657 / 657` (100%) | No reachability loss |
| Min transmission angle `gamma` (657 pads) | `22.28 deg` | **`27.47 deg`** | **`+5.19 deg`** (well above `25 deg`) |
| Min transmission angle `gamma` (300 mm rim) | `17.56 deg` | **`23.15 deg`** | **`+5.59 deg`** |
| Pads with `gamma < 25 deg` | `7` (`1.07%`) | **`0` (`0.00%`)** | **100% eliminated** |
| Min wall clearance (fixed chamber `Y=104.3`) | `8.13 mm` | **`18.05 mm`** | **`+9.92 mm` (2.22× clearance, global peak)** |
| Min wall clearance (flush chamber) | `8.13 mm` | `8.13 mm` | Identical safety margin |
| Min gear ratio @ `1/16` A4988 (657 pads `<= 0.25 mm`) | `5:1` (`0.2206 mm`) | **`4:1` (`0.2362 mm`)** | **Unlocks 4:1 GT2 belt** |
| Min gear ratio @ `1/16` A4988 (300 mm rim `<= 0.25 mm`) | `6:1` (`0.2222 mm`) | **`5:1` (`0.2162 mm`)** | **Unlocks standard 5:1 planetary NEMA 17** |
| Max error @ `1/16` + `6:1` (657 pads / 300 mm rim) | `0.1838 mm` / `0.2222 mm` | **`0.1575 mm` / `0.1801 mm`** | `-14.3%` / `-18.9%` error reduction |
| Min `10 mm` move avg speed (`>= 10 mm/s` spec) | `35.92 mm/s` (`0.278 s`) | **`36.07 mm/s` (`0.277 s`)** | Slightly faster; >3.6× spec |
| Min dynamic torque margin (`>= 2.0x` spec) | `39.23x` | `39.23x` | Ample step-skip margin |
| Dwell drift (30 s & 2 s, holding torque ENERGIZED) | `0.0000 mm` | `0.0000 mm` | Zero drift |
| Dwell drift (30 s & 2 s, holding torque DISABLED) | `9.832 mm` | `9.565 mm` | Confirms `$1=255` lock necessity |
| GRBL G-code audit (`--official` 30 s & `--demo` 2 s) | **PASS** (`531` `G1`, `max_q=0.1291 mm`, `0` mid-run `$1=`) | **PASS** (`538` `G1`, `max_q=0.1360 mm`, `0` mid-run `$1=`) | Both 100% safe & verified |

![Side-by-Side Quantization Error and Transmission Angle Heatmaps](../simulation/plots/comparison_wafer_heatmaps.png)

---

## 3. Gear-Ratio & Microstepping Tradeoff (`A4988 1/16` and `1/32` Reference)

Quantization error across all 657 pad centers and the continuous 300 mm wafer rim (including the worst-case top apex `(0, WAFER_CENTER_Y + 150)`):

| Microstepping | Gear Ratio | `steps/deg` | Version A (`204.3 mm`) 657-Pad Max (Mean) | Version A (`204.3 mm`) 300 mm Rim Max (Mean) | Version B (`194.3 mm`) 657-Pad Max (Mean) | Version B (`194.3 mm`) 300 mm Rim Max (Mean) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `1/16` A4988 | `1:1` | `8.889` | `1.1035 mm` (`0.4619`) — 0.0% | `1.3333 mm` (`0.4788`) — 0.6% | `0.9452 mm` (`0.4372`) — 0.3% | `1.0808 mm` (`0.4492`) — 1.3% |
| `1/16` A4988 | `3:1` | `26.667` | `0.3677 mm` (`0.1539`) — 91.8% | `0.4445 mm` (`0.1595`) — 88.9% | `0.3150 mm` (`0.1457`) — 94.7% | `0.3603 mm` (`0.1497`) — 91.9% |
| `1/16` A4988 | `4:1` | `35.556` | `0.2758 mm` (`0.1154`) — 98.9% | `0.3333 mm` (`0.1196`) — 96.0% | **`0.2362 mm` (`0.1093`) — 100.0%** | `0.2702 mm` (`0.1123`) — 98.4% |
| `1/16` A4988 | `5:1` | `44.444` | **`0.2206 mm` (`0.0923`) — 100.0%** | `0.2667 mm` (`0.0957`) — 99.0% | **`0.1890 mm` (`0.0874`) — 100.0%** | **`0.2162 mm` (`0.0898`) — 100.0%** |
| `1/16` A4988 | `6:1` | `53.333` | **`0.1838 mm` (`0.0770`) — 100.0%** | **`0.2222 mm` (`0.0798`) — 100.0%** | **`0.1575 mm` (`0.0728`) — 100.0%** | **`0.1801 mm` (`0.0748`) — 100.0%** |
| `1/32` Ref | `1:1` | `17.778` | `0.5516 mm` (`0.2309`) — 67.6% | `0.6667 mm` (`0.2393`) — 66.2% | `0.4725 mm` (`0.2186`) — 71.7% | `0.5404 mm` (`0.2246`) — 70.0% |
| `1/32` Ref | `3:1` | `53.333` | **`0.1838 mm` (`0.0770`) — 100.0%** | **`0.2222 mm` (`0.0798`) — 100.0%** | **`0.1575 mm` (`0.0728`) — 100.0%** | **`0.1801 mm` (`0.0748`) — 100.0%** |

![Gear Ratio Comparison: Version A vs Version B](../simulation/plots/comparison_gear_ratios.png)

### Hardware & Cost Impact

- **With Baseline Version A (`204.3 mm`):** Meeting `<= 0.25 mm` across the entire 300 mm wafer on an A4988 (`1/16` max) requires a **`6:1`** reduction, which is an uncommon planetary ratio (often requiring custom 2-stage belts or a higher-cost 10:1 gearbox that slows rapid traversal).
- **With Proposed Version B (`194.3 mm`):**
  - A standard off-the-shelf **`5:1` NEMA 17 planetary gearbox** (~$25–$35/motor, readily available as `17HS15-1504S-PG5`) strictly satisfies `<= 0.25 mm` across **100% of the continuous 300 mm wafer rim** (`0.2162 mm` max, `0.1890 mm` on pads) at only `1,333 Hz` peak step rate (`4.4%` of Arduino Uno GRBL's 30 kHz limit).
  - If only the 657 interior chip pad centers are required, an inexpensive **`4:1` GT2 belt stage** (20T motor pulley -> 80T shaft pulley, ~$10/axis, zero planetary backlash) strictly satisfies `<= 0.25 mm` (`0.2362 mm` max, 100.0% of all 657 pads).

---

## 4. Why `-10 mm` Specifically (vs. `0, -20, -30, -40 mm`)

Sweeping `WAFER_CENTER_Y` from `204.3 mm` down to `164.3 mm` in `10 mm` increments reveals a sharp **Pareto optimum at `-10 mm` (`194.3 mm`)**:

| Shift from CAD | `WAFER_CENTER_Y` | Base Gap | Reachable Pads | Min `gamma` (657 Pads) | Pads `gamma < 25 deg` | `1/16` `1:1` Max | `1/16` `6:1` Max | Fixed-Chamber Wall Clr (`Y=104.3`) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `0 mm` (CAD) | `204.3 mm` | `54.3 mm` | `657 / 657` | `22.28 deg` | `7` (`1.1%`) | `1.1035 mm` | `0.1838 mm` | `8.13 mm` |
| **`-10 mm` (Rec.)** | **`194.3 mm`** | **`44.3 mm`** | **`657 / 657`** | **`27.47 deg`** | **`0` (`0.0%`)** | **`0.9452 mm`** | **`0.1575 mm`** | **`18.05 mm` (PEAK)** |
| `-20 mm` | `184.3 mm` | `34.3 mm` | `657 / 657` | `32.19 deg` | `0` (`0.0%`) | `0.8413 mm` | `0.1402 mm` | `12.01 mm` |
| `-30 mm` | `174.3 mm` | `24.3 mm` | `657 / 657` | `36.52 deg` | `0` (`0.0%`) | `0.7660 mm` | `0.1276 mm` | `2.83 mm` (tight) |
| `-40 mm` | `164.3 mm` | `14.3 mm` | `653 / 657` | `40.53 deg` | `0` (`0.0%`) | `0.7076 mm` | `0.1179 mm` | `-6.41 mm` (**DEAD-ZONE**) |

![Wafer Y Offset Sensitivity and Optimum Justification](../simulation/plots/comparison_wafer_y_optimum.png)

- **`0 mm` (`204.3 mm`):** Leaves 7 pads in the `gamma < 25 deg` high-amplification zone, leaves only `8.13 mm` chamber wall clearance, and forces `6:1` gearing for full-rim coverage.
- **`-10 mm` (`194.3 mm`) — Optimal Sweet Spot:** Eliminates 100% of `gamma < 25 deg` pads, **peaks fixed-chamber wall clearance at `18.05 mm`**, drops full-rim A4988 gearing to standard **`5:1`** (and 657-pad gearing to **`4:1`**), and retains a generous `44.3 mm` base-to-wafer gap (`34.3 mm` cold-plate gap) with `657/657` reachability.
- **`-20 mm` (`184.3 mm`):** Diminishing returns on error (`0.1575 -> 0.1402 mm`), while fixed-chamber clearance drops by `6 mm` (`18.05 -> 12.01 mm`) and base-to-cold-plate gap shrinks to `24.3 mm`.
- **`-30 mm` (`174.3 mm`):** Wall clearance collapses to a tight `2.83 mm` (leaving almost no margin for 15 mm aluminum extrusion width + endcap radius).
- **`-40 mm` (`164.3 mm`):** **Infeasible** — 4 bottom-edge pads enter the `r_min = |L1 - L2| = 86.5 mm` inner reach dead-zone (`653/657` reachable) and elbows collide with the 500 mm chamber wall (`-6.41 mm` clearance).

---

## 5. Exact Update Required Once Approved (Not Yet Applied)

`cad_parameters.py` has **not** been modified. Once the `-10 mm` wafer placement is approved in Fusion CAD (moving `wafer+plate:1` by `-10.0 mm` along Fusion `-Z`, from `Z = 211.8 mm` to `Z = 201.8 mm`), apply these exact updates in `cad_parameters.py` (lines 150–153):

```python
WAFER_CENTER_FUSION_XZ_MM: tuple[float, float] = (0.0, 201.8)  # was (0.0, 211.8)
WAFER_CENTER_IK_XY_MM: tuple[float, float] = (0.0, 194.3)      # was (0.0, 204.3)
BASE_TO_WAFER_GAP_MM: float = 44.3                             # was 54.3
BASE_TO_COLD_PLATE_GAP_MM: float = 34.3                        # was 44.3
```

*(Optionally, if pairing Version B with an off-the-shelf `5:1` NEMA 17 planetary gearbox, also update `GEAR_RATIO = 5.0` in `firmware/gcode_config.py`, `firmware/config.h`, and `simulation/config.py`, which sets `$100=$101=44.444` steps/deg and keeps full-rim error `<= 0.2162 mm <= 0.25 mm`.)*

Until approved, you can immediately test Version B non-destructively via:

```powershell
.venv\Scripts\python.exe firmware/gcode_controller.py --wafer-center-y 194.3 --demo --dry-run
.venv\Scripts\python.exe firmware/gcode_controller.py --wafer-center-y 194.3 --official --dry-run --release-at-end
.venv\Scripts\python.exe simulation/validate_prober.py
```
