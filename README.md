# Flying Propeller Replica & Vortex-6 EDF

Parametric `build123d` CAD sources, watertight 3D-printable exports (`.3mf`, `.stl`, `.step`), verification scripts, and visual audits for an **80.0 mm shrouded flying propeller disc** with an exact **3-notch center hub launcher interface** (`10.70 mm` OD / `6.15 mm` bore ID / `3 × 2.80 × 2.40 mm` parallel drive notches at `12°, 132°, 252°`).

Two complete, launcher-compatible rotor designs are included alongside a **5-minute hub fit-test coupon**:

1. **Vortex-6 EDF** — Redesigned 6-blade, straight-underside, support-free ducted rotor (`≤ 60°` overhang everywhere, lighter than the original replica, `+35%` to `+44%` higher simulated climb).
2. **Original 3-Blade Replica** — Exact photogrammetric replica reconstructed from 6 Alvin R590-12 ruler-calibrated reference photos (`25.0°` flat blades, matching handedness).
3. **5-Minute Hub Fit-Test Coupon** — Three test hubs on one plate (`−` `0.00 mm` / `0` `0.15 mm` / `+` `0.30 mm` clearance) to dial in your printer & filament before printing a full disc.

---

## Visual Verification

### Vortex-6 EDF — Studio Comparison, Overhang Audit & Climb Curves
![Vortex-6 EDF studio Z-buffered VTK renders, STL airfoil overhang audit, and BEMT climb comparison](vortex6_edf_showcase.png)

### Original 3-Blade Replica — Photo-vs-CAD Overlay
![Actual exported STL wireframe projected onto Reference Photos 1–4](photo_vs_cad_overlay.png)

### Original 3-Blade Replica — Engineering Views & Fit-Test Coupon
![CAD engineering views, STL Z=6.30 mm section audit, and 5-minute hub fit-test coupon](cad_engineering_views.png)

---

## Side-by-Side Comparison (Exact Exported STLs)

| Metric | Original 3-Blade Replica | **Vortex-6 EDF** |
| --- | :---: | :---: |
| **Outer Diameter** | `80.00 mm` | `80.00 mm` |
| **Shroud / Duct** | `2.20 × 2.30 mm` (open tips) | **`3.50 × 1.20 mm`** (tips enclosed, `3 × 0.40 mm` walls) |
| **Blade Geometry** | 3 flat `25°` blades (`120°`) | **6 straight-radial helical (`60°`)**, `46° → 30°` washout |
| **Airfoil Profile** | `0.95 mm` flat plate | Straight underside + concave-up pressure top (`~3.5%` eff. camber) |
| **Volume** | `2.349 cm³` | **`2.231 cm³`** |
| **Solid Mass (`ASA` / `PLA` / `PETG` / `PP`)** | `2.51` / `2.91` / `2.98` / `2.11 g` | **`2.39` / `2.77` / `2.83` / `2.01 g`** |
| **Rotational Inertia `I_zz` (`1.25 g/cm³`)** | `2.651 × 10⁻⁶ kg·m²` | **`2.537 × 10⁻⁶ kg·m²`** |
| **BEMT Climb @ `7,000 RPM`** | `3.23 m` · `2.83 s` · `T₀/W = 3.19×` | **`4.36 m` · `2.79 s` · `T₀/W = 5.07×`** (`+35%`) |
| **BEMT Climb @ `0.67 J` (fixed energy)** | `2.96 m` · `2.72 s` · `T₀/W = 3.00×` | **`4.27 m` · `2.76 s` · `T₀/W = 4.98×`** (`+44%`) |
| **Max Blade Overhang (STL audit)** | `65°` | **`p99 = 60.0°`**, `0.00% > 61.5°` |
| **Hub Interface (`Z = 6.30 mm`)** | `10.70 / 6.15 / 2.80 mm` | `10.70 / 6.148 / 2.800 mm` (`12°, 132°, 252°`) |
| **STL File Size / Faces** | `8.18 MB` · `171,452` faces | **`4.38 MB` · `91,884` faces** |
| **Supports Required** | Light tip supports @ `0.16 mm` | **Zero supports** |

---

## Quick Start & 5-Minute Launcher Fit Calibration

1. **Print [`hub_fit_test_coupon.stl`](hub_fit_test_coupon.stl)** (`46.0 × 16.5 × 7.5 mm`, ~2.6 g in PLA/PETG, ~2.2 g in ASA). Test your launcher on the three debossed hubs:
   - **`−` (Left, `0.00 mm` clearance):** Bore `6.00 mm`, Notch `2.65 mm` (optical nominal / tightest)
   - **`0` (Center, `0.15 mm` clearance):** Bore `6.15 mm`, Notch `2.80 mm` *(default in exported `.3mf` / `.stl` / `.step`)*
   - **`+` (Right, `0.30 mm` clearance):** Bore `6.30 mm`, Notch `2.95 mm` (good starting point for ASA shrinkage)
2. **Slice your chosen rotor** — `.3mf` is recommended:
   - Vortex-6 EDF: [`flying_propeller_vortex6_edf.3mf`](flying_propeller_vortex6_edf.3mf) / [`.stl`](flying_propeller_vortex6_edf.stl) / [`.step`](flying_propeller_vortex6_edf.step)
   - Original 3B Replica: [`flying_propeller_replica.3mf`](flying_propeller_replica.3mf) / [`.stl`](flying_propeller_replica.stl) / [`.step`](flying_propeller_replica.step)
3. **Optional custom clearance:** edit `FDM_CLEARANCE` at the top of [`propeller_replica.py`](propeller_replica.py) and re-run `python3 propeller_replica.py` and/or `python3 propeller_vortex6_edf.py` (requires `build123d`).

---

## Recommended FDM Slicer Settings

- **Orientation:** Closed hub cap & outer shroud/ring flat on the build plate (`Z = 0`, notched hub facing UP). **Zero brim needed.**
- **Nozzle / Line Width / Layers:** `0.4 mm` nozzle, **`0.40 mm` wall line width** (so the `1.20 mm` Vortex-6 duct prints as 3 exact solid concentric perimeters), **`0.12 mm` layer height**.
- **Walls / Infill:** `3 walls` + `100% infill` (rectilinear or concentric). Place Z-seam on `"Rear / Sharpest Corner"`, away from the 3 notch walls and bore.
- **PLA+ / PETG:** `100%` cooling (PLA+) or `40–60%` cooling (PETG). **Vortex-6 EDF** needs **zero supports**; for the original 3-blade replica at `0.16 mm`, enable light build-plate-only tree supports under the outer trailing tips.
- **ASA (recommended for lightness + crash durability):**
  - `100–105 °C` bed in a closed, ventilated/filtered chamber (`45–60 °C`).
  - **Print 2–3 discs at once** (or set `6–8 s` minimum layer time): above `Z = 3.5 mm`, only the small `10.7 mm` notched hub prints, so extra cooling time keeps the 3 lug walls crisp.
  - Use `15–25%` base fan, **`45–60%` fan on overhangs only**, and `15–25 mm/s` overhang speed.
  - Account for `~0.5–0.7%` ASA shrinkage using `hub_fit_test_coupon.stl` first (`+` hub or ~`+0.05–0.10 mm` XY hole compensation).

---

## Repository Contents

- `flying_propeller_vortex6_edf.{3mf,stl,step}` — Vortex-6 EDF print-ready exports & STEP CAD
- `flying_propeller_replica.{3mf,stl,step}` — Original 80 mm 3-blade replica exports & STEP CAD
- `hub_fit_test_coupon.{stl,step}` — 5-minute launcher fit-test coupon (`−` / `0` / `+`)
- `propeller_replica.py` — Parametric `build123d` generator (replica + shared hub/notch interface + coupon)
- `propeller_vortex6_edf.py` — Parametric `build123d` generator (Vortex-6 EDF)
- `verify_and_render.py` — Mesh/slice audit & photo-vs-CAD overlay generator (replica)
- `verify_vortex6_edf.py` — Mesh/overhang/slice audit, BEMT comparison & PyVista studio renderer (Vortex-6 EDF)
- `vortex6_edf_showcase.png`, `photo_vs_cad_overlay.png`, `cad_engineering_views.png` — Visual verification sheets
