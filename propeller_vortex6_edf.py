"""
Parametric CAD generator for "Vortex-6 EDF": a crisp, industrial, ultralight,
100% support-free (<= 60 deg max overhang everywhere) 6-blade ducted rotor.

Keeps 100% drop-in compatibility with the 80.0 mm outer envelope and 3-notch
center hub launcher interface (including hub_fit_test_coupon.stl).

Coordinate System & Handedness (IDENTICAL to propeller_replica.py):
  - Z = 0.0 = build plate (closed hub cap, duct intake lip & blade feet flush).
  - +Z = UP (notched hub side UP).
  - Viewed from +Z: straight radial leading edges lie at theta_k = k * 60 deg
    (CW side, anchored on Z = 0), chord extends CCW (+Y) while rising in +Z.
  - Straight print-bottom ramp at pitch(r) in [30.0, 46.0] deg guarantees max
    overhang <= 60.0 deg from vertical with zero curved overhang shelf, while
    the upward-facing pressure surface carries a subtle concave scoop + LE/TE
    shaping for ~3.5% effective positive lift camber.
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
# Vortex-6 EDF Parametric Dimensions (mm / deg)
# ---------------------------------------------------------------------------
SHROUD_WALL = 1.20              # Exact 3 x 0.40 mm concentric FDM perimeters
SHROUD_HEIGHT = 3.50            # Fully encloses every blade (max blade Z <= 3.46)
SHROUD_BOT_CHAMFER = 0.20       # 0.80 mm flat bed base + clean intake lip

BLADE_COUNT = 6                 # Exact 2x symmetry with 3-notch hub (60 deg)
BLADE_PITCH_ROOT = 46.0         # deg at R_hub = 5.35 mm (44 deg overhang)
BLADE_PITCH_TIP = 30.0          # deg at R_in_shroud = 38.80 mm (60 deg max overhang)
BLADE_C_ROOT = 3.20             # mm chord at R_hub
BLADE_C_OUTER = 5.20            # mm constant crisp chord for r >= 14.0 mm
BLADE_C_RAMP_END = 14.0         # mm end of smooth root flare
BLADE_FOOT_WIDTH = 0.65         # mm flat bed-contact anchor along LE
BLADE_TE_THICKNESS = 0.80       # mm (2 x 0.40 mm solid perimeters)
BLADE_TE_SCOOP_LIP = 0.14       # mm upward TE pressure lip
BLADE_TOP_SCOOP = 0.14          # mm mid-chord concave scoop into upward face
BLADE_R_TRIM = 39.55            # Embeds cleanly inside 38.80..40.00 shroud

R_HUB = HUB_OUTER_DIA / 2.0                         # 5.35 mm
R_OUT = OUTER_DIA / 2.0                             # 40.00 mm
R_IN_SHROUD = R_OUT - SHROUD_WALL                   # 38.80 mm

R_STATIONS = [4.30, 5.35, 7.5, 10.5, 14.0, 20.0, 26.5, 33.0, 38.80, 39.45]

# Crisp slicer-friendly export tolerances (clean curves, compact STL < 12 MB)
EDF_EXPORT_TOL = 0.02
EDF_EXPORT_ANG_TOL = 0.10


def _chord_mm(r: float) -> float:
    if r <= R_HUB:
        return BLADE_C_ROOT
    if r >= BLADE_C_RAMP_END:
        return BLADE_C_OUTER
    t = (r - R_HUB) / (BLADE_C_RAMP_END - R_HUB)
    return BLADE_C_ROOT + (BLADE_C_OUTER - BLADE_C_ROOT) * (3.0 * t * t - 2.0 * t * t * t)


def _pitch_deg(r: float) -> float:
    rc = max(R_HUB, min(R_IN_SHROUD, r))
    inv0, inv1 = 1.0 / R_HUB, 1.0 / R_IN_SHROUD
    w = (1.0 / rc - inv1) / (inv0 - inv1)
    return BLADE_PITCH_TIP + (BLADE_PITCH_ROOT - BLADE_PITCH_TIP) * (w ** 0.55)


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
    Build one crisp 5-edge closed planar Wire at radius r (zero S-sweep).

    Edges (identical topology across all stations for twist-free lofting):
      1. Flat bed anchor (Line): (0.0, 0.0) -> (foot, 0.0)
      2. Straight underside ramp (Line): (foot, 0.0) -> (y_te, z_te_bot) [<= 60 deg ovh]
      3. Rounded trailing edge cap (Spline): p_te_bot -> p_te_mid -> p_te_top
      4. Concave-up aerodynamic pressure surface (Spline): p_te_top -> ... -> p_le_top
      5. Steep rounded leading-edge nose (Spline): p_le_top -> ... -> (0.0, 0.0)
    """
    c = _chord_mm(r)
    th = math.radians(_pitch_deg(r))
    cos_t, sin_t = math.cos(th), math.sin(th)

    foot = BLADE_FOOT_WIDTH
    y_te = c * cos_t
    dx_ramp = y_te - foot
    z_te_bot = dx_ramp * math.tan(th)

    # Normal pointing (+Z, -Y) and tangent along straight underside ramp
    ny, nz = -sin_t, cos_t
    ty, tz = cos_t, sin_t

    def P(y: float, z: float) -> Vector:
        return Vector(r, y, z)

    p0 = (0.0, 0.0)
    p1 = (foot, 0.0)
    p2 = (y_te, z_te_bot)

    p_te_top = (y_te + BLADE_TE_THICKNESS * ny, z_te_bot + BLADE_TE_THICKNESS * nz + BLADE_TE_SCOOP_LIP)
    p_te_mid = (
        0.5 * (p2[0] + p_te_top[0]) + 0.34 * ty,
        0.5 * (p2[1] + p_te_top[1]) + 0.34 * tz,
    )

    p_le_top = (0.35, 0.95)

    # Monotonic upper pressure surface with smooth concave scoop (faces UP toward nozzle)
    top_pts: list[Vector] = [P(*p_te_top)]
    for u in (0.75, 0.50, 0.25):
        yl = p_le_top[0] + u * (p_te_top[0] - p_le_top[0])
        zl = p_le_top[1] + u * (p_te_top[1] - p_le_top[1])
        scoop = -BLADE_TOP_SCOOP * 4.0 * u * (1.0 - u)
        top_pts.append(P(yl + scoop * ny, zl + scoop * nz))
    top_pts.append(P(*p_le_top))

    e1 = Line(P(*p0), P(*p1))
    e2 = Line(P(*p1), P(*p2))
    e3 = Spline(P(*p2), P(*p_te_mid), P(*p_te_top))
    e4 = Spline(*top_pts)
    e5 = Spline(P(*p_le_top), P(0.05, 0.55), P(-0.02, 0.25), P(*p0))
    return Wire([e1, e2, e3, e4, e5])


def _make_single_blade() -> Solid:
    """Loft one crisp straight-underside helical blade and trim cleanly inside shroud."""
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


def build_vortex6_edf(fdm_clearance: float = FDM_CLEARANCE) -> Solid:
    """Build the complete Vortex-6 EDF rotor as one valid watertight Solid."""
    hub = _make_hub_body()
    shroud = _make_ducted_shroud()
    base_blade = _make_single_blade()

    # Boolean union: hub + 6 radial blades + ducted shroud FIRST
    body = hub
    for k in range(BLADE_COUNT):
        body = _as_solid(body.fuse(base_blade.rotate(Axis.Z, k * (360.0 / BLADE_COUNT))))
    body = _as_solid(body.fuse(shroud))

    # Boolean subtract: identical blind bore & 3 parallel notches LAST
    bore_cutter, notch_cutters = _make_hub_cutters(fdm_clearance)
    body = _as_solid(body.cut(bore_cutter))
    for nc in notch_cutters:
        body = _as_solid(body.cut(nc))

    return body


def export_vortex6_edf() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print(f"Building Vortex-6 EDF (6 straight-underside helical blades, fdm_clearance={FDM_CLEARANCE:.2f} mm)...")
    rotor = build_vortex6_edf(fdm_clearance=FDM_CLEARANCE)

    stl_path = OUT_DIR / "flying_propeller_vortex6_edf.stl"
    step_path = OUT_DIR / "flying_propeller_vortex6_edf.step"
    mf3_path = OUT_DIR / "flying_propeller_vortex6_edf.3mf"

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
    export_vortex6_edf()
