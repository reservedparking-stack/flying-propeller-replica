# Flying Propeller Replica & Vortex-4 Flight Deck (`SCFLTKIT`)

Parametric `build123d` CAD sources, watertight 3D-printable exports (`.3mf`, `.stl`, `.step`), coupled brushed DC motor + BEMT verification scripts, and visual audits for **Elenco Snap Circuits® Flight Deck (`SCFLTKIT`)** — replacing the **`6SCM1FG` 80 mm Glow Fan Blade** on the **`6SCM1` (`M1`) motor** (`3 × AA`, `4.5 V` nominal / `~4.2 V` loaded).

> **Note:** `SCFLTKIT` also includes a separate 4-blade green fan (`6SCM4B`) for the ball-levitation project; these rotors replace the flying saucer disc (`6SCM1FG`).

Two complete, launcher-compatible rotor designs share an **asymmetric one-way Snap Circuits `M1` clutch-release hub** (`10.70 mm` OD / `6.20 mm` bore ID / `3 × 2.85 × 2.40 mm` notches at `12°, 132°, 252°` with a **`90.0°` sharp vertical driven lock wall** and a **`0.55 × 0.70 mm` (`38.2°`) release & drop-on ramp** on the trailing wall), alongside a **`22.0 mm` `M1`-clearing fit-test coupon**:

1. **Vortex-4 Flight Deck** — 4-blade **Clark-Y wedge-camber** ducted rotor tuned specifically for the torque-limited `M1` brushed DC motor (`5.42 MB` STL, `2.30 g` ASA / `2.66 g` PLA, **`+36%` ASA / `+42%` PLA** higher climb on `3×AA` vs. the original 3-blade replica).
2. **Original 3-Blade Replica** — Exact ruler-calibrated replica reconstructed from 6 Alvin R590-12 reference photos (`25.0°` flat blades, matching handedness, flat `Z = 0` top disc for Spin Draw / Hypnotic Pattern cutouts), upgraded with the asymmetric `M1` clutch-release hub.
3. **5-Minute `M1` Hub Fit-Test Coupon** — Three test hubs on a widened `58.0 × 16.5 mm` plate (`22.0 mm` pitch clears the `Ø28 mm` `M1` housing by `+2.65 mm`; `−` `0.10 mm` / `0` `0.20 mm` / `+` `0.35 mm` slip-fit clearance).

---

## Visual Verification

### Snap Circuits `M1` Hub & Asymmetric One-Way Clutch Audit
![Studio 3/4 coupon macro, notch close-up, direct STL axial cross-section, Photo 3 wear forensics, and Ø28 mm M1 housing clearance](hub_clutch_audit.png)

### Vortex-4 Flight Deck — Studio Comparison, Airfoil Audit & `M1` Climb Curves
![Vortex-4 Flight Deck studio Z-buffered VTK renders, STL Clark-Y airfoil audit, and coupled Snap Circuits M1 climb comparison](vortex4_flightdeck_showcase.png)

### Original 3-Blade Replica — Photo-vs-CAD Overlay
![Actual exported STL wireframe projected onto Reference Photos 1–4](photo_vs_cad_overlay.png)

### Original 3-Blade Replica — Engineering Views & `M1` Fit-Test Coupon
![CAD engineering views, STL Z=6.30 mm section audit, and 5-minute M1 hub fit-test coupon](cad_engineering_views.png)

---

## Why We Replaced Vortex-6 EDF with Vortex-4 Flight Deck

Our initial ripcord-assumption redesign (`Vortex-6 EDF`, 6 blades at `46°→30°`) performed great under a fixed-RPM or fixed-energy assumption — **until we coupled it to a real torque-limited Snap Circuits `M1` DC motor** (`R ≈ 5.2 Ω` + `~0.6 Ω` battery/wiring = `5.8 Ω`, `K_t ≈ 3.8 mN·m/A`, `τ_fric ≈ 0.18 mN·m`, `3 × AA ≈ 4.2 V` loaded):

- `Vortex-6 EDF` dragged `M1` down from `5,660 RPM` to **`4,828 RPM`**, dropping peak climb **30–36% *below*** the stock 3-blade replica (`1.26 m` vs `1.80 m` in ASA; `0.97 m` vs `1.51 m` in PLA) with a short coast-down (`τ = 0.83 s`).
- **Vortex-4 Flight Deck** cuts blade count from 6 to **4** and uses a **Clark-Y wedge-camber** airfoil (`25°` underside ramp → **`20.9°` aerodynamic tip pitch**, `+3.3%–3.8%` positive lift camber, tapered `3.60 → 6.20 mm` chord), keeping `M1` spinning near peak power (`5,523 RPM`) while shedding mass (`2.30 g` ASA).

---

## Side-by-Side Comparison (Exact Exported STLs)

| Metric | Original 3-Blade Replica | **Vortex-4 Flight Deck** |
| --- | :---: | :---: |
| **Outer Diameter** | `80.00 mm` | `80.00 mm` |
| **Shroud / Duct** | `2.20 × 2.30 mm` (open tips) | **`3.50 × 1.20 mm`** (tips enclosed, `3 × 0.40 mm` walls) |
| **Blade Geometry** | 3 flat `25.0°` blades (`120°`) | **4 straight-radial (`90°`) Clark-Y wedge**, `35°→25°` ramp (`29.2°→20.9°` aero pitch) |
| **Airfoil Profile** | `0.95 mm` flat plate | Straight underside + flat pressure topside (`+3.3–3.8%` eff. camber) |
| **Volume** | `2.344 cm³` | **`2.147 cm³`** (`−8.4%`) |
| **Solid Mass (`ASA` / `PLA` / `PETG` / `PP`)** | `2.51` / `2.91` / `2.98` / `2.11 g` | **`2.30` / `2.66` / `2.73` / `1.93 g`** |
| **Exact `I_zz` (`ASA` / `PLA`)** | `2.269 / 2.629 × 10⁻⁶ kg·m²` | **`2.141 / 2.481 × 10⁻⁶ kg·m²`** |
| **Flight Deck `3×AA` (`4.2 V, 5.8 Ω`) — ASA** | `5,661 RPM` · `1.75 m` · `2.14 s` · `T₀/W = 2.44×` | **`5,523 RPM` · `2.38 m` · `2.33 s` · `T₀/W = 2.62×` (`+36.1%`)** |
| **Flight Deck `3×AA` (`4.2 V, 5.8 Ω`) — PLA** | `5,661 RPM` · `1.45 m` · `2.02 s` · `T₀/W = 2.10×` | **`5,523 RPM` · `2.07 m` · `2.23 s` · `T₀/W = 2.26×` (`+42.3%`)** |
| **Weak / `2×AA` (`3.0 V, 5.8 Ω`) — ASA** | `4,327 RPM` · `0.20 m` · `0.96 s` · `T₀/W = 1.42×` | **`4,231 RPM` · `0.34 m` · `1.12 s` · `T₀/W = 1.54×` (`+65.3%`)** |
| **Fresh Strong `M1` (`4.2 V, 3.5 Ω`) — ASA** | `6,828 RPM` · `3.15 m` · `2.76 s` · `T₀/W = 3.55×` | **`6,663 RPM` · `3.91 m` · `2.90 s` · `T₀/W = 3.81×` (`+24.2%`)** |
| **Blade Overhang (Direct STL Audit)** | `65.0°` | **`p50 = 63.0°`, `p99 = 65.8°`** (`0.40% > 66.5°`) |
| **`M1` Clutch Hub (`Z = 6.30 / 7.45 mm`)** | `10.70 / 6.199 / 2.850 mm` (`90°` lock `−1.425` · ramp `+1.936` · mouth `3.400 mm`) | `10.70 / 6.198 / 2.850 mm` (`90°` lock `−1.425` · ramp `+1.936` · mouth `3.400 mm`) |
| **STL File Size / Faces** | `8.17 MB` · `171,314` faces | **`5.42 MB` · `113,652` faces** |
| **Containment Above Shroud** | Blade tips rise to `Z ≈ 4.9 mm` | **100% enclosed** (`max Z ≤ 3.42 mm < 3.50 mm`) |

*Physics model includes coupled brushed DC motor torque curve, induced velocity, Prandtl tip-loss factor, shroud skin drag, and Hoerner low-Re thickness (`t/c`) profile drag penalty.*

---

## Quick Start & 5-Minute `M1` Clutch-Release Calibration

The `6SCM1FG` fan has **straight vertical (`~90°`) notch walls**; the dovetail/tapered lip lives on the black 3-prong **`6SCM1T` motor top**. Our asymmetric notch keeps the **`−Y` driven lock wall dead vertical (`90.0°`) all the way to the rim** so the motor-top dovetail hooks cleanly during launch spin-up, while placing a **`0.55 × 0.70 mm` (`38.2°`) release & drop-on ramp** on the `+Y` trailing wall (`1.70 mm` straight drive face remains underneath for reverse Desk Fan / Spin Draw mode).

1. **Print [`hub_fit_test_coupon.stl`](hub_fit_test_coupon.stl)** (`58.0 × 16.5 × 7.5 mm`, `22.0 mm` spacing clearing the `Ø28 mm` `M1` housing by `+2.65 mm`, ~2.51 g ASA / ~2.90 g PLA). Test your `M1` motor top on all three debossed hubs:
   - **`−` (Left, `0.10 mm` clearance):** Bore `6.10 mm`, Notch `2.75 mm`, Mouth `3.30 mm` (snug PLA/PETG)
   - **`0` (Center, `0.20 mm` clearance):** Bore `6.20 mm`, Notch `2.85 mm`, Mouth `3.40 mm` *(default in exported `.3mf` / `.stl` / `.step`)*
   - **`+` (Right, `0.35 mm` clearance):** Bore `6.35 mm`, Notch `3.00 mm`, Mouth `3.55 mm` (loose / ASA shrinkage-compensated)
2. **Slice your chosen rotor** (`.3mf` recommended):
   - Vortex-4 Flight Deck: [`flying_propeller_vortex4_flightdeck.3mf`](flying_propeller_vortex4_flightdeck.3mf) / [`.stl`](flying_propeller_vortex4_flightdeck.stl) / [`.step`](flying_propeller_vortex4_flightdeck.step)
   - Original 3B Replica: [`flying_propeller_replica.3mf`](flying_propeller_replica.3mf) / [`.stl`](flying_propeller_replica.stl) / [`.step`](flying_propeller_replica.step)
3. **Optional custom clearance:** edit `FDM_CLEARANCE` in [`propeller_replica.py`](propeller_replica.py) and re-run `python3 propeller_replica.py` and `python3 propeller_vortex4_flightdeck.py` (requires `build123d`).

---

## Recommended FDM Slicer Settings

- **Orientation:** Closed hub cap & outer shroud/ring flat on build plate (`Z = 0`, notched clutch hub facing UP). **Zero brim required.**
- **Nozzle / Line Width / Layers:** `0.4 mm` nozzle, **`0.40 mm` wall line width** (prints the `1.20 mm` Vortex-4 shroud as 3 exact solid concentric perimeters), **`0.12 mm` layer height** (best overhang adhesion on the `25°` ramp and smooth Clark-Y pressure faces).
- **Walls / Infill:** `3 walls` + `100% infill` (rectilinear or concentric). Place Z-seam on `"Rear / Sharpest Corner"`, away from the 3 notch walls and bore.
- **Supports:** Zero supports needed on `Vortex-4 Flight Deck` at `0.12 mm` with good cooling; on the original 3-blade replica at `0.16 mm`, light build-plate-only tree supports can help the outer trailing tips.
- **ASA (recommended for lightness + ceiling-impact durability):**
  - `100–105 °C` bed in a closed, ventilated/filtered chamber (`45–60 °C`).
  - **Print 2–3 discs at once** (or set `6–8 s` minimum layer time) so the narrow notched hub lugs stay crisp above `Z = 3.5 mm`.
  - Use `15–25%` base fan, **`45–60%` fan on overhangs only**, and `15–25 mm/s` overhang speed.
  - Because ASA shrinks `~0.5–0.7%`, check the `+` (`0.35 mm`) hub on `hub_fit_test_coupon.stl` first so the disc releases effortlessly when `S1`/`S2` is switched off.
- **PLA+ / PETG:** `100%` cooling (PLA+) or `40–60%` cooling (PETG).

---

## Repository Contents

- `flying_propeller_vortex4_flightdeck.{3mf,stl,step}` — Vortex-4 Flight Deck exports & STEP CAD
- `flying_propeller_replica.{3mf,stl,step}` — Original 80 mm 3-blade replica exports & STEP CAD (asymmetric `M1` clutch hub)
- `hub_fit_test_coupon.{stl,step}` — 5-minute `22 mm` `M1`-clearing slip-fit coupon (`− 0.10` / `0 0.20` / `+ 0.35 mm`)
- `propeller_replica.py` — Parametric `build123d` generator (replica + shared asymmetric `M1` clutch hub + coupon)
- `propeller_vortex4_flightdeck.py` — Parametric `build123d` generator (Vortex-4 Flight Deck)
- `verify_and_render.py` — Mesh/slice/asymmetric-clutch audit, photo overlay & PyVista studio `hub_clutch_audit.png` renderer
- `verify_vortex4_flightdeck.py` — Mesh/overhang/clutch audit, coupled `M1` BEMT simulator & PyVista studio renderer
- `hub_clutch_audit.png`, `vortex4_flightdeck_showcase.png`, `photo_vs_cad_overlay.png`, `cad_engineering_views.png` — Visual verification sheets
