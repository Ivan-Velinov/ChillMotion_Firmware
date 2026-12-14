# Global Optimal Movable-Chamber Layout (`WAFER_CENTER_Y = 167.5 mm`, `CHAMBER_CENTER_Y = 79.76 mm`)

> **Status — Non-Destructive Optimization Only:** `cad_parameters.py` has **NOT** been modified. All baseline CAD constants remain untouched pending team approval.

---

## 1. Executive Recommendation

When **both the 300 mm wafer AND the 500 mm circular chamber** are allowed to move relative to the base motor baseline (`Y_ik = 0`), a fine-grained 2D optimization over `WAFER_CENTER_Y in [160.0, 204.3] mm` (`0.5 mm` steps, 91 candidates) and `CHAMBER_CENTER_Y` identifies the **global accuracy optimum**:

- **Optimal `WAFER_CENTER_Y`:** **`167.5 mm`** (`BASE_TO_WAFER_GAP = 17.5 mm`, `BASE_TO_COLD_PLATE_GAP = 7.5 mm` in top-down XY; note that the cold plate sits at `Y_fusion = -36.8..-31.8 mm`, `> 50 mm` vertically below `Base:1` motors at `Y_fusion = +26.0 mm`).
- **Optimal `CHAMBER_CENTER_Y`:**
  - **`79.76 mm`** (maximizing real CAD physical-envelope clearance: **`+0.29 mm`** minimum over all elements including `20 mm` Bearing Endcap housings, `320 mm` cold plate, `Base:1`, and `Xurui XV-156` homing switches).
  - **`88.93 mm`** (maximizing kinematic centerline clearance: **`+11.43 mm`** minimum over wafer, cold plate, motors, and swept elbow/probe centerlines).
- **Headline Hardware Breakthrough (Arduino Uno + CNC Shield v3 + A4988 `1/16` max microstepping):**
  - **Unlocks `3:1` gearing** on **100% of all 657 wafer pads** (`0.2416 mm <= 0.25 mm`, PASS!).
  - **Unlocks `4:1` gearing** on **100% of the continuous 300 mm wafer rim** (`0.1959 mm <= 0.25 mm`, PASS!).
  - **Eliminates ALL low-transmission-angle regions:** `min_gamma` jumps from `22.28 deg` (baseline) to **`39.28 deg`** on 657 pads (**`35.73 deg`** on the full 300 mm rim) — **zero pads below `25 deg`** and **zero pads even below `30 deg`**!
  - **Solves the physical endcap wall-graze issue:** At both the `204.3 mm` baseline (`-0.55 mm` max physical clearance) and the `194.3 mm` `-10 mm` shift (`-0.39 mm`), the `20 mm` Bearing Endcap outer housings slightly graze the 500 mm chamber wall; moving to `167.5 / 79.76 mm` brings **every real CAD component strictly inside the 500 mm chamber (`+0.29 mm` min physical clearance)**.

---

## 2. Comparison vs. Baseline (`204.3 / 104.3`) & Fixed-Chamber `-10 mm` (`194.3 / 104.3`)

All values below are verbatim from `.venv\Scripts\python.exe simulation/optimize_chamber_layout.py` and `simulation/validate_prober.py`:

| Metric | Baseline CAD (`204.3 / 104.3`) | Fixed-Chamber `-10 mm` (`194.3 / 104.3`) | **Optimal Movable Chamber (`167.5 / 79.76`)** |
| --- | ---: | ---: | ---: |
| `WAFER_CENTER_Y` | `204.3 mm` | `194.3 mm` | **`167.5 mm`** |
| `BASE_TO_WAFER_GAP_MM` | `54.3 mm` | `44.3 mm` | **`17.5 mm`** |
| `CHAMBER_CENTER_Y` | `104.3 mm` | `104.3 mm` | **`79.76 mm`** (phys) / `88.93 mm` (cl) |
| Reachable 10×10 mm pads | `657 / 657` | `657 / 657` | **`657 / 657`** |
| Min `gamma` (657 pads / 300 mm rim) | `22.28 deg` / `17.56 deg` | `27.47 deg` / `23.15 deg` | **`39.28 deg` / `35.73 deg`** |
| Pads with `gamma < 25 deg` | `7` (`1.07%`) | `0` (`0.00%`) | **`0` (`0.00%`)** |
| Max Centerline Wall Clearance | `10.74 mm` (at `CY=125.04`) / `8.13 mm` (at `104.3`) | `10.86 mm` (at `CY=115.16`) / `18.05 mm` (at `104.3`) | **`11.43 mm` (at `CY=88.93`)** / `2.26 mm` (at `79.76`) |
| Max Physical CAD Envelope Clearance | `-0.55 mm` (endcaps graze) | `-0.39 mm` (endcaps graze) | **`+0.29 mm` (ALL CAD parts inside!)** |
| `1/16` A4988 `3:1` Max Error (657 pads / rim) | `0.3677` / `0.4445 mm` (FAIL) | `0.3150` / `0.3603 mm` (FAIL) | **`0.2416 mm` (PASS)** / `0.2613 mm` |
| `1/16` A4988 `4:1` Max Error (657 pads / rim) | `0.2758` / `0.3333 mm` (FAIL) | `0.2362` (PASS) / `0.2702 mm` (FAIL) | **`0.1812 mm` / `0.1959 mm` (BOTH PASS)** |
| `1/16` A4988 `5:1` Max Error (657 pads / rim) | `0.2206` (PASS) / `0.2667 mm` (FAIL) | `0.1890` / `0.2162 mm` (BOTH PASS) | **`0.1449 mm` / `0.1568 mm` (BOTH PASS)** |
| `1/16` A4988 `6:1` Max Error (657 pads / rim) | `0.1838` / `0.2222 mm` (BOTH PASS) | `0.1575` / `0.1801 mm` (BOTH PASS) | **`0.1208 mm` / `0.1306 mm` (BOTH PASS)** |
| Min integer gear @ `1/16` (657 pads / rim) | `5:1` / `6:1` | `4:1` / `5:1` | **`3:1` / `4:1`** |

![Optimal Movable-Chamber Layout and 2D Sweep](../simulation/plots/optimal_movable_chamber_layout.png)

---

## 3. Why `(167.5 mm, 79.76 mm)` Is the Global Optimum

1. **Hard Inner-Reach Boundary (`r_min = |L1 - L2| = 86.5 mm`):**
   - As `WAFER_CENTER_Y` decreases from `204.3 mm`, forearm transmission angle `gamma` rises monotonically (`22.28 -> 39.28 deg`) and Jacobian error amplification drops monotonically (`1.1035 -> 0.7249 mm` at `1/16` 1:1).
   - At **`WAFER_CENTER_Y = 167.0 mm`**, the 2 bottom-corner pads enter the motor inner-reach dead-zone (`r < 86.5 mm`), dropping reachability from `657/657` to `655/657` (and `653/657` at `166.0 mm`). Thus **`167.5 mm`** is the exact sharpest reachable accuracy optimum for all `657/657` wafer chip pads (note: a tiny sliver of non-pad bare silicon rim at the bottom corners is `< 86.5 mm` from the motors at `167.5 mm`; `168.0–170.0 mm` offer `0.5–2.5 mm` of extra inner-reach buffer while still passing `3:1` on all 657 pads: `0.2425 mm` at `168.0 mm`, `0.2464 mm` at `170.0 mm`).
2. **Real CAD Physical-Envelope Fit Inside `500 mm` Chamber (`CHAMBER_CENTER_Y = 79.76 mm`):**
   - **320 mm Copper Cold Plate (`R = 160 mm`):** `+2.26 mm` wall clearance
   - **`Base:1` (`X = ±182.68 mm`, `Y_ik = -22.54..+22.54 mm`):** `+40.63 mm` wall clearance
   - **`Xurui XV-156` Homing Switches (`X = ±217.30 mm`, `Y_ik = -3.80..+26.03 mm`):** `+17.19 mm` wall clearance
   - **Swept Elbows (`eL`, `eR` + `20 mm` Bearing Endcap housing radius):** `+0.29 mm` wall clearance
   - **Swept Probe (`P` + `20 mm` Bearing Endcap housing radius):** `+0.29 mm` wall clearance
   - **Kinematic Centerline Clearance (at optimal centerline `CY = 88.93 mm`):** `+11.43 mm`

---

## 4. Gear-Ratio & Hardware Cost Impact at Optimal Layout (`167.5 / 79.76 mm`)

| Microstepping | Gear Ratio | `steps/deg` | 657-Pad Max (Mean) | 300 mm Rim Max (Mean) | `<= 0.25 mm` (Pads / Rim) |
| --- | ---: | ---: | ---: | ---: | :---: |
| `1/16` A4988 | `1:1` | `8.889` | `0.7249 (0.3892) mm` | `0.7838 (0.4005) mm` | FAIL / FAIL |
| `1/16` A4988 | **`3:1`** | `26.667` | **`0.2416 (0.1297) mm`** | `0.2613 (0.1335) mm` | **PASS** / FAIL |
| `1/16` A4988 | **`4:1`** | `35.556` | **`0.1812 (0.0973) mm`** | **`0.1959 (0.1001) mm`** | **PASS / PASS** |
| `1/16` A4988 | `5:1` | `44.444` | `0.1449 (0.0778) mm` | `0.1568 (0.0801) mm` | PASS / PASS |
| `1/16` A4988 | `6:1` | `53.333` | `0.1208 (0.0648) mm` | `0.1306 (0.0667) mm` | PASS / PASS |
| `1/32` Ref | `1:1` | `17.778` | `0.3624 (0.1946) mm` | `0.3919 (0.2002) mm` | FAIL / FAIL |
| `1/32` Ref | `3:1` | `53.333` | `0.1208 (0.0648) mm` | `0.1306 (0.0667) mm` | PASS / PASS |

- **Lowest-Cost Pad-Coverage Build (`3:1` GT2 Belt @ `1/16` A4988):** A simple 20T-to-60T GT2 belt stage (~$8/axis, compact 38 mm pulley diameter) achieves **`0.2416 mm <= 0.25 mm`** across **100% of all 657 wafer pads** at only `800 Hz` peak step rate (`2.7%` of Uno GRBL's 30 kHz ceiling).
- **Recommended High-Margin Build (`4:1` GT2 Belt or `5:1` Planetary @ `1/16` A4988):** A 20T-to-80T GT2 belt (`4:1`) achieves **`0.1812 mm` (pads) / `0.1959 mm` (full 300 mm rim)** — over 21% below the `0.25 mm` spec everywhere with zero planetary backlash!

---

## 5. Exact Configuration Values Once Approved (Not Yet Applied)

`cad_parameters.py` has **not** been modified. Once approved in Fusion CAD (moving `wafer+plate:1` by `-36.8 mm` along Fusion `-Z` from `Z = 211.8 mm` to `Z = 175.0 mm`, and centering the `500 mm` chamber at `Y_ik = 79.76 mm` / `Z_fusion = 87.26 mm`):

1. **`cad_parameters.py` (lines 150–153):**
   ```python
   WAFER_CENTER_FUSION_XZ_MM: tuple[float, float] = (0.0, 175.0)  # was (0.0, 211.8)
   WAFER_CENTER_IK_XY_MM: tuple[float, float] = (0.0, 167.5)      # was (0.0, 204.3)
   BASE_TO_WAFER_GAP_MM: float = 17.5                             # was 54.3
   BASE_TO_COLD_PLATE_GAP_MM: float = 7.5                         # was 44.3
   ```
2. **`five_bar_prober.py` (line 63):**
   ```python
   CHAMBER_CENTER_Y = 79.76  # Optimal physical-envelope chamber center (or 88.93 for centerline max)
   ```
3. **`firmware/gcode_config.py`, `firmware/config.h`, `simulation/config.py` (optional gear reduction update):**
   - Set `CHAMBER_CENTER_Y_MM = 79.76` (and optionally `GEAR_RATIO = 4.0` for full-rim `<= 0.1959 mm` or `GEAR_RATIO = 3.0` for 657-pad `<= 0.2416 mm`).
