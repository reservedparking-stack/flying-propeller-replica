"""
Parametric CAD generator for "Vortex-4 Flight Deck": a 4-blade, Clark-Y
wedge-camber ducted rotor tuned specifically for the Elenco Snap Circuits
Flight Deck (SCFLTKIT) 3xAA (4.5 V nom / ~4.2 V loaded) M1 brushed DC motor.

Key design choices:
  - 4 blades with moderate drag torque keep M1 near its peak power speed
    instead of bogging down like steeper 6-blade ripcord designs.
  - Straight underside ramp: 35.0 deg at hub root -> 25.0 deg at shroud inner
    wall (65.0 deg max overhang over only ~5.3 mm horizontal run).
  - Tapered horizontal chord (3.60 -> 6.20 mm by r = 24.0 mm) + Clark-Y flat
    pressure surface (straight top edge) yields +3.3%..3.8% effective positive
    camber and ~20.9 deg tip aerodynamic pitch while keeping every station
    strictly below the 3.50 mm full-height shroud crest (max Z <= 3.42 mm).
  - Shared asymmetric one-way Snap Circuits M1 clutch-release hub (10.70 OD,
    6.20 ID, 3 x 2.85 x 2.40 mm notches: 20.0 deg helical-dovetail driven lock
    undercut on -Y wall + 0.55 x 0.70 mm 38.2 deg release/drop-on ramp on +Y).

Coordinate System & Handedness (IDENTICAL to propeller_replica.py):
  - Z = 0.0 = build plate (closed hub cap, duct intake lip & blade feet flush).
  - +Z = UP (notched hub side UP).
  - Viewed from +Z: straight radial leading edges lie at theta_k = k * 90 deg
    (CW side, anchored on Z = 0), chord extends CCW (+Y) while rising in +Z.
"""

from __future__ import annotations

import math

from build123d import (
    Align,
    Axis,
    BuildLine,
    BuildPart,
    BuildSketch,
    Cylinder,
    Line,
    Locations,
    Mesher,
    Plane,
    Polyline,
    Solid,
    Spline,
    ThreePointArc,
    Vector,
    Wire,
    export_step,
    export_stl,
    make_face,
    revolve,
)

from propeller_replica import (
    FDM_CLEARANCE,
    HUB_OUTER_DIA,
    OUT_DIR,
    OUTER_DIA,
    _as_solid,
    _make_hub_body,
    _make_hub_cutters,
)

# ---------------------------------------------------------------------------
# Vortex-4 Flight Deck Parametric Dimensions (mm / deg)
# ---------------------------------------------------------------------------
SHROUD_WALL = 1.20              # Exact 3 x 0.40 mm concentric FDM perimeters
SHROUD_HEIGHT = 3.50            # Fully encloses every blade (max blade Z <= 3.42)
SHROUD_BOT_CHAMFER = 0.20       # 0.80 mm flat bed base + clean intake lip

BLADE_COUNT = 4                 # 90 deg spacing; motor-matched for SCFLTKIT M1
BLADE_RAMP_ROOT = 35.0          # deg above XY at R_hub = 5.35 mm (55 deg overhang)
BLADE_RAMP_TIP = 25.0           # deg above XY at R_in = 38.80 mm (65 deg max overhang)
BLADE_C_ROOT = 3.60             # mm horizontal chord at R_hub
BLADE_C_OUTER = 6.20            # mm horizontal chord for r >= 24.0 mm
BLADE_C_RAMP_END = 24.0         # mm end of cubic smoothstep chord/foot taper
BLADE_FOOT_ROOT = 0.65          # mm flat bed-contact anchor at root
BLADE_FOOT_OUTER = 0.90         # mm flat bed-contact anchor for r >= 24.0 mm
Z_LE_TOP = 1.02                 # mm height of rounded leading-edge crown
BLADE_TE_THICKNESS = 0.68       # mm normal trailing-edge thickness
BLADE_R_TRIM = 39.55            # Embeds cleanly inside 38.80..40.00 shroud

R_HUB = HUB_OUTER_DIA / 2.0                         # 5.35 mm
R_OUT = OUTER_DIA / 2.0                             # 40.00 mm
R_IN_SHROUD = R_OUT - SHROUD_WALL                   # 38.80 mm

R_STATIONS = [4.30, 5.35, 8.0, 11.5, 15.5, 20.0, 24.0, 29.0, 34.0, 38.80, 39.45]

# Crisp slicer-friendly export tolerances (clean curves, compact STL < 8 MB)
EDF_EXPORT_TOL = 0.02
EDF_EXPORT_ANG_TOL = 0.10


def _smoothstep_taper(r: float, v_root: float, v_outer: float) -> float:
    if r <= R_HUB:
        return v_root
    if r >= BLADE_C_RAMP_END:
        return v_outer
    t = (r - R_HUB) / (BLADE_C_RAMP_END - R_HUB)
    return v_root + (v_outer - v_root) * (3.0 * t * t - 2.0 * t * t * t)


def chord_horiz_mm(r: float) -> float:
    return _smoothstep_taper(r, BLADE_C_ROOT, BLADE_C_OUTER)


def foot_width_mm(r: float) -> float:
    return _smoothstep_taper(r, BLADE_FOOT_ROOT, BLADE_FOOT_OUTER)


def ramp_deg(r: float) -> float:
    rc = max(R_HUB, min(R_IN_SHROUD, r))
    inv0, inv1 = 1.0 / R_HUB, 1.0 / R_IN_SHROUD
    w = (1.0 / rc - inv1) / (inv0 - inv1)
    return BLADE_RAMP_TIP + (BLADE_RAMP_ROOT - BLADE_RAMP_TIP) * (w ** 0.55)


def _make_ducted_shroud() -> Solid:
    """Revolved thin-wall 1.20 x 3.50 mm aerodynamic ducted shroud flush on Z = 0."""
    r_out = R_OUT
    r_in = R_IN_SHROUD
    r_mid = 0.5 * (r_out + r_in)                 # 39.40
    z_arch = SHROUD_HEIGHT - SHROUD_WALL / 2.0   # 2.90
    ch = SHROUD_BOT_CHAMFER                      # 0.20

    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(
                    (r_in + ch, 0.0),
                    (r_out - ch, 0.0),
                    (r_out, ch),
                    (r_out, z_arch),
                )
                ThreePointArc((r_out, z_arch), (r_mid, SHROUD_HEIGHT), (r_in, z_arch))
                Polyline(
                    (r_in, z_arch),
                    (r_in, ch),
                    (r_in + ch, 0.0),
                )
            make_face()
        revolve(axis=Axis.Z, revolution_arc=360.0)
    return _as_solid(bp.part)


def _blade_section_wire(r: float) -> Wire:
    """
    Build one crisp 5-edge closed planar Clark-Y wedge-camber Wire at radius r.

    Edges (identical topology across all stations for twist-free lofting):
      1. Flat bed anchor (Line): (0.0, 0.0) -> (foot, 0.0)
      2. Straight underside ramp (Line): (foot, 0.0) -> (y_te, z_te_bot)
      3. Rounded trailing edge cap (Spline): p_te_bot -> p_te_mid -> p_te_top
      4. Flat pressure topside (Line): p_te_top -> p_le_top (+3.3..3.8% eff. camber)
      5. Smooth aerodynamic leading-edge nose (Spline): p_le_top -> ... -> (0.0, 0.0)
    """
    c_h = chord_horiz_mm(r)
    foot = foot_width_mm(r)
    th = math.radians(ramp_deg(r))
    cos_t, sin_t = math.cos(th), math.sin(th)

    y_te = c_h
    z_te_bot = (y_te - foot) * math.tan(th)

    # Normal pointing (+Z, -Y) and tangent along straight underside ramp
    ny, nz = -sin_t, cos_t
    ty, tz = cos_t, sin_t

    def P(y: float, z: float) -> Vector:
        return Vector(r, y, z)

    p0 = (0.0, 0.0)
    p1 = (foot, 0.0)
    p2 = (y_te, z_te_bot)

    p_te_top = (y_te + BLADE_TE_THICKNESS * ny, z_te_bot + BLADE_TE_THICKNESS * nz)
    p_te_mid = (
        0.5 * (p2[0] + p_te_top[0]) + 0.30 * ty,
        0.5 * (p2[1] + p_te_top[1]) + 0.30 * tz,
    )
    p_le_top = (foot * 0.50, Z_LE_TOP)

    e1 = Line(P(*p0), P(*p1))
    e2 = Line(P(*p1), P(*p2))
    e3 = Spline(P(*p2), P(*p_te_mid), P(*p_te_top))
    e4 = Line(P(*p_te_top), P(*p_le_top))
    e5 = Spline(P(*p_le_top), P(0.04, 0.58 * Z_LE_TOP), P(-0.02, 0.26 * Z_LE_TOP), P(*p0))
    return Wire([e1, e2, e3, e4, e5])


def _make_single_blade() -> Solid:
    """Loft one crisp Clark-Y wedge-camber helical blade and trim inside shroud."""
    wires = [_blade_section_wire(r) for r in R_STATIONS]
    try:
        blade = _as_solid(Solid.loft(wires, ruled=False))
    except Exception as exc:
        print(f"  Smooth loft failed ({exc}), retrying ruled loft...")
        blade = _as_solid(Solid.loft(wires, ruled=True))

    # Intersect with Z >= 0.0 and R <= BLADE_R_TRIM so tips embed cleanly inside shroud
    with BuildPart() as clip_bp:
        with Locations((0.0, 0.0, 5.0)):
            Cylinder(
                radius=BLADE_R_TRIM,
                height=10.0,
                align=(Align.CENTER, Align.CENTER, Align.CENTER),
            )
    return _as_solid(blade.intersect(_as_solid(clip_bp.part)))


def build_vortex4_flightdeck(fdm_clearance: float = FDM_CLEARANCE) -> Solid:
    """Build the complete Vortex-4 Flight Deck rotor as one valid watertight Solid."""
    hub = _make_hub_body()
    shroud = _make_ducted_shroud()
    base_blade = _make_single_blade()

    # Boolean union: hub + 4 radial blades + ducted shroud FIRST
    body = hub
    for k in range(BLADE_COUNT):
        body = _as_solid(body.fuse(base_blade.rotate(Axis.Z, k * (360.0 / BLADE_COUNT))))
    body = _as_solid(body.fuse(shroud))

    # Boolean subtract: shared blind bore & 3 asymmetric 20 deg helical-lock M1 notches LAST
    bore_cutter, notch_cutters = _make_hub_cutters(fdm_clearance)
    body = _as_solid(body.cut(bore_cutter))
    for nc in notch_cutters:
        body = _as_solid(body.cut(nc))

    return body


def export_vortex4_flightdeck() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print(
        "Building Vortex-4 Flight Deck "
        f"(4 Clark-Y wedge-camber blades, fdm_clearance={FDM_CLEARANCE:.2f} mm)..."
    )
    rotor = build_vortex4_flightdeck(fdm_clearance=FDM_CLEARANCE)

    stl_path = OUT_DIR / "flying_propeller_vortex4_flightdeck.stl"
    step_path = OUT_DIR / "flying_propeller_vortex4_flightdeck.step"
    mf3_path = OUT_DIR / "flying_propeller_vortex4_flightdeck.3mf"

    export_stl(rotor, str(stl_path), tolerance=EDF_EXPORT_TOL, angular_tolerance=EDF_EXPORT_ANG_TOL)
    export_step(rotor, str(step_path))

    mesher = Mesher()
    mesher.add_shape(rotor)
    mesher.write(str(mf3_path))

    for p in (stl_path, step_path, mf3_path):
        sz = p.stat().st_size
        print(f"  Exported {p.name}: {sz:,} bytes")
        if sz == 0:
            raise RuntimeError(f"Exported file is empty: {p}")


if __name__ == "__main__":
    export_vortex4_flightdeck()
