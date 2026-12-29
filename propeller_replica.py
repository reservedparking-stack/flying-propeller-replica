"""
Parametric CAD generator for an exact functional FDM 3D-printable replica of the
80 mm 3-blade shrouded flying propeller disc.

All dimensions are in millimeters (mm), right-handed coordinate system:
  - Build plate is Z = 0.0 (closed hub bottom cap & outer ring bottom sit flush).
  - +Z is UP (notched hub side facing UP, matching reference Photos 1-4).
  - Viewed from +Z (Photo 4): +X = 0 deg (3 o'clock), +Y = +90 deg (12 o'clock),
    angles increase counter-clockwise (CCW).
  - Handedness (CRITICAL): viewed from +Z, each blade's straight leading edge
    lies radially along theta_k = k * 120 deg at the LOW side (Z ~ 0), and the
    flared trailing edge extends CCW (+c > 0) while rising in +Z at +25.0 deg.
"""

from __future__ import annotations

import math
from pathlib import Path

from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Cylinder,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polyline,
    RadiusArc,
    Rectangle,
    RectangleRounded,
    Rot,
    Solid,
    export_step,
    export_stl,
    extrude,
    fillet,
    make_face,
    revolve,
)

# ---------------------------------------------------------------------------
# Parametric Dimensions (mm / deg)
# Adjust FDM_CLEARANCE after printing hub_fit_test_coupon.stl if needed.
# ---------------------------------------------------------------------------
OUTER_DIA = 80.0                # Outer shroud ring diameter (ruler-calibrated)
RING_WIDTH = 2.30               # Outer shroud radial width
RING_HEIGHT = 2.20              # Outer shroud axial height
RING_BOTTOM_CHAMFER = 0.50      # 45 deg lower inner & outer chamfer (DFM)

HUB_OUTER_DIA = 10.70           # Center hub outer diameter
HUB_HEIGHT = 7.50               # Total hub height (Z = 0.0 to 7.50)
HUB_FLOOR_THICKNESS = 1.50      # Closed solid bottom cap (bore depth = 6.00 mm)
HUB_BOTTOM_CHAMFER = 0.40       # 45 deg outer bottom chamfer (elephant-foot guard)
HUB_TOP_CHAMFER = 0.25          # 45 deg lead-in chamfer on top outer & bore rims

FDM_CLEARANCE = 0.20            # Default Snap Circuits M1 slip-fit (+0.20 mm)
HUB_BORE_NOMINAL = 6.00         # Nominal optical inner bore diameter
NOTCH_COUNT = 3                 # 3 launcher drive notches, 120 deg apart
NOTCH_PHASE_DEG = 12.0          # CCW from blade straight leading edge
NOTCH_WIDTH_NOMINAL = 2.65      # Nominal parallel-sided notch width
NOTCH_DEPTH = 2.40              # Depth from top of hub (floor at Z = 5.10 mm)
NOTCH_LOCK_UNDERCUT_DEG = 20.0  # -Y (CW) driven lock wall undercut from vert (positive lock under M1 torque)
NOTCH_RELEASE_RAMP_W = 0.55     # +Y (CCW) release wall flare width at Z = 7.50 mm
NOTCH_RELEASE_RAMP_H = 0.70     # +Y ramp height (Z=6.80..7.50, 38.2 deg from vert)

BLADE_COUNT = 3
BLADE_PITCH_DEG = 25.0          # Aerodynamic pitch angle above XY plane
BLADE_THICKNESS = 0.95          # Perpendicular blade thickness (~2.25 mm horiz slice)
Z_LE_OFFSET = 0.40              # Vertical offset of blade mid-plane along LE (c = 0)
BLADE_R_START = 4.20            # Embedded deep inside hub wall (outside bore R=3.075)
BLADE_R_END = 39.20             # Embedded into outer ring (37.70..40.00)
BLADE_R_TRIM = 39.40            # Hard trim cylinder inside outer ring OD (40.00)
BLADE_KNEE_R = 13.00            # Radial station of trailing-edge flare knee
BLADE_KNEE_C_PROJ = 8.70        # Projected horizontal chord at flare knee
BLADE_ROOT_C_PROJ = 3.05        # Projected horizontal chord at BLADE_R_START (3.80 at hub OD)
BLADE_TIP_C_PROJ = 9.20         # Projected horizontal chord at R = 35.50
BLADE_TIP_REF_R = 35.50
BLADE_KNEE_FILLET = 4.00        # Smooth fillet at flare knee (in projected chord space)
BLADE_TIP_FILLET = 3.50         # Rounded trailing tip corner

EXPORT_TOL = 0.01
EXPORT_ANG_TOL = 0.05

OUT_DIR = Path(__file__).resolve().parent


def _make_shroud_ring() -> Solid:
    """Revolved DFM outer shroud ring sitting flush on Z = 0."""
    r_out = OUTER_DIA / 2.0                      # 40.00
    r_in = r_out - RING_WIDTH                    # 37.70
    r_mid = 0.5 * (r_out + r_in)                 # 38.85
    arch_r = RING_WIDTH / 2.0                    # 1.15
    z_arch = RING_HEIGHT - arch_r                # 1.05
    ch = RING_BOTTOM_CHAMFER                     # 0.50

    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(
                    (r_in + ch, 0.0),
                    (r_out - ch, 0.0),
                    (r_out, ch),
                    (r_out, z_arch),
                )
                RadiusArc((r_out, z_arch), (r_in, z_arch), -arch_r)
                Polyline(
                    (r_in, z_arch),
                    (r_in, ch),
                    (r_in + ch, 0.0),
                )
            make_face()
        revolve(axis=Axis.Z, revolution_arc=360.0)
    return bp.part.solids()[0]


def _make_hub_body() -> Solid:
    """Solid outer hub cylinder with bottom 0.40 mm and top 0.25 mm chamfers."""
    r_hub = HUB_OUTER_DIA / 2.0                  # 5.35
    ch_b = HUB_BOTTOM_CHAMFER                    # 0.40
    ch_t = HUB_TOP_CHAMFER                       # 0.25

    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(
                    (0.0, 0.0),
                    (r_hub - ch_b, 0.0),
                    (r_hub, ch_b),
                    (r_hub, HUB_HEIGHT - ch_t),
                    (r_hub - ch_t, HUB_HEIGHT),
                    (0.0, HUB_HEIGHT),
                    (0.0, 0.0),
                )
            make_face()
        revolve(axis=Axis.Z, revolution_arc=360.0)
    return bp.part.solids()[0]


def _make_hub_cutters(fdm_clearance: float) -> tuple[Solid, list[Solid]]:
    """Return (blind bore cutter with top lead-in chamfer, list of 3 notch cutters)."""
    r_hub = HUB_OUTER_DIA / 2.0
    r_bore = (HUB_BORE_NOMINAL + fdm_clearance) / 2.0
    ch_t = HUB_TOP_CHAMFER
    z_floor = HUB_FLOOR_THICKNESS
    z_top_over = HUB_HEIGHT + 1.0

    # Blind cylindrical bore with 45 deg top lead-in chamfer
    with BuildPart() as bore_bp:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(
                    (0.0, z_floor),
                    (r_bore, z_floor),
                    (r_bore, HUB_HEIGHT - ch_t),
                    (r_bore + ch_t, HUB_HEIGHT),
                    (r_bore + ch_t, z_top_over),
                    (0.0, z_top_over),
                    (0.0, z_floor),
                )
            make_face()
        revolve(axis=Axis.Z, revolution_arc=360.0)
    bore_cutter = bore_bp.part.solids()[0]

    # 3 asymmetric one-way M1 clutch drive notches with 20.0 deg helical-dovetail lock:
    # Plane.YZ axes: x_dir = +Y (CCW / trailing release wall), y_dir = +Z (UP), z_dir = +X (radial).
    # - Driven (-Y / CW) wall undercuts inward 20.0 deg from vertical (-w2-0.874 at Z=5.10 -> -w2 at Z=7.50)
    #   so M1 spin-up torque clamps the rotor DOWN (2.7-4.0x net lift) with zero premature liftoff.
    # - Trailing (+Y / CCW) wall keeps 1.70 mm vertical (Z=5.10..6.80) for reverse Desk Fan / Spin Draw,
    #   then flares outward 0.55 mm over 0.70 mm height (38.2 deg from vert) to cam UP cleanly on release.
    notch_width = NOTCH_WIDTH_NOMINAL + fdm_clearance
    w2 = notch_width / 2.0
    lock_dx = NOTCH_DEPTH * math.tan(math.radians(NOTCH_LOCK_UNDERCUT_DEG))
    ramp_w = NOTCH_RELEASE_RAMP_W
    ramp_h = NOTCH_RELEASE_RAMP_H
    notch_floor_z = HUB_HEIGHT - NOTCH_DEPTH
    z_over = HUB_HEIGHT + 1.5
    cutter_len = r_hub + 2.5

    notch_cutters: list[Solid] = []
    for k in range(NOTCH_COUNT):
        angle_deg = k * (360.0 / NOTCH_COUNT) + NOTCH_PHASE_DEG
        with BuildPart() as n_bp:
            with BuildSketch(Plane.YZ):
                with BuildLine():
                    Polyline(
                        (-w2 - lock_dx, notch_floor_z),    # (-w2-0.874, 5.10) deep lock pocket bottom
                        (w2, notch_floor_z),               # (+w2, 5.10)       release wall bottom
                        (w2, HUB_HEIGHT - ramp_h),         # (+w2, 6.80)       release ramp start (1.70 mm vert)
                        (w2 + ramp_w, HUB_HEIGHT),         # (+w2+0.55, 7.50)  release ramp mouth (38.2 deg)
                        (w2 + ramp_w, z_over),             # (+w2+0.55, 9.00)
                        (-w2, z_over),                     # (-w2, 9.00)       break top cleanly at -w2
                        (-w2, HUB_HEIGHT),                 # (-w2, 7.50)       rim lock lip edge -> closes at 20.0 deg!
                        close=True,
                    )
                make_face()
            extrude(amount=cutter_len)
        notch_cutters.append(_as_solid(n_bp.part).rotate(Axis.Z, angle_deg))

    return bore_cutter, notch_cutters


def _as_solid(shape) -> Solid:
    """Unwrap build123d Solid / Compound / ShapeList boolean result to a single Solid."""
    if isinstance(shape, Solid):
        return shape
    solids = shape.solids() if hasattr(shape, "solids") else list(shape)
    if len(solids) != 1:
        raise RuntimeError(f"Expected 1 solid, got {len(solids)}")
    return solids[0]


def _make_single_blade() -> Solid:
    """
    Build one pitched blade at azimuth 0 deg:
      - Straight leading edge along +X (c = 0), low side (Z ~ 0).
      - Flared trailing edge toward +Y (CCW), rising in +Z at +BLADE_PITCH_DEG.
    """
    cos_p = math.cos(math.radians(BLADE_PITCH_DEG))

    # Linear extrapolation of trailing edge from knee (13.0, 8.7) -> (35.5, 9.2) to r = 39.2
    te_slope = (BLADE_TIP_C_PROJ - BLADE_KNEE_C_PROJ) / (BLADE_TIP_REF_R - BLADE_KNEE_R)
    c_proj_end = BLADE_KNEE_C_PROJ + te_slope * (BLADE_R_END - BLADE_KNEE_R)

    # Scale projected Y chords by 1/cos(pitch) so top-down projection matches measurements
    pts_2d = [
        (BLADE_R_START, 0.0),
        (BLADE_R_END, 0.0),
        (BLADE_R_END, c_proj_end / cos_p),
        (BLADE_KNEE_R, BLADE_KNEE_C_PROJ / cos_p),
        (BLADE_R_START, BLADE_ROOT_C_PROJ / cos_p),
    ]

    with BuildSketch(Plane.XY) as sk:
        with BuildLine():
            Polyline(*pts_2d, close=True)
        make_face()
        # Fillet the flare knee and outer trailing tip corner
        verts = sk.vertices()
        knee_v = min(verts, key=lambda v: math.hypot(v.X - BLADE_KNEE_R, v.Y - BLADE_KNEE_C_PROJ / cos_p))
        fillet(knee_v, radius=BLADE_KNEE_FILLET)
        verts = sk.vertices()
        tip_v = min(verts, key=lambda v: math.hypot(v.X - BLADE_R_END, v.Y - c_proj_end / cos_p))
        fillet(tip_v, radius=BLADE_TIP_FILLET)

    # Extrude symmetrically around mid-plane so thickness is exactly BLADE_THICKNESS
    with BuildPart() as bp:
        extrude(sk.sketch, amount=BLADE_THICKNESS / 2.0, both=True)

    blade = _as_solid(bp.part)
    # Rotate around +X by +BLADE_PITCH_DEG: +Y (CCW trailing edge) lifts to +Z
    blade = blade.rotate(Axis.X, BLADE_PITCH_DEG)
    blade = blade.translate((0.0, 0.0, Z_LE_OFFSET))

    # Intersect with half-space Z >= 0.0 and radial trim cylinder R <= BLADE_R_TRIM
    with BuildPart() as clip_bp:
        with Locations((0.0, 0.0, 10.0)):
            Cylinder(
                radius=BLADE_R_TRIM,
                height=20.0,
                align=(Align.CENTER, Align.CENTER, Align.CENTER),
            )
    blade = _as_solid(blade.intersect(_as_solid(clip_bp.part)))
    return blade


def build_propeller(fdm_clearance: float = FDM_CLEARANCE) -> Solid:
    """Build the complete shrouded flying propeller replica as one valid Solid."""
    ring = _make_shroud_ring()
    hub = _make_hub_body()
    base_blade = _make_single_blade()

    # Boolean union: hub + 3 blades + ring FIRST (keeps a single connected solid at every step)
    body = hub
    for k in range(BLADE_COUNT):
        blade_k = base_blade.rotate(Axis.Z, k * (360.0 / BLADE_COUNT))
        body = _as_solid(body.fuse(blade_k))
    body = _as_solid(body.fuse(ring))

    # Boolean subtract: inner bore & 3 parallel notches LAST
    bore_cutter, notch_cutters = _make_hub_cutters(fdm_clearance)
    body = _as_solid(body.cut(bore_cutter))
    for nc in notch_cutters:
        body = _as_solid(body.cut(nc))

    return body


def _make_label_mark(symbol: str, cx: float, cy: float, z_top: float, depth: float = 0.65) -> Solid:
    """Create crisp geometric deboss cutter for '-', '0', or '+' without system font deps."""
    stroke = 0.65
    size = 3.0
    z_mid = z_top - depth / 2.0 + 0.05
    h = depth + 0.10

    with BuildPart() as mp:
        if symbol == "-":
            with Locations((cx, cy, z_mid)):
                Box(size, stroke, h)
        elif symbol == "+":
            with Locations((cx, cy, z_mid)):
                Box(size, stroke, h)
                Box(stroke, size, h)
        elif symbol == "0":
            with Locations((cx, cy, z_mid)):
                Cylinder(radius=size / 2.0, height=h)
            with Locations((cx, cy, z_mid)):
                Cylinder(radius=size / 2.0 - stroke, height=h + 0.2, mode=Mode.SUBTRACT)
        else:
            raise ValueError(f"Unknown symbol: {symbol}")
    return mp.part


def build_hub_fit_test_coupon() -> Solid:
    """
    5-minute hub fit-test coupon: 3 identical 20.0 deg helical-dovetail M1
    clutch hubs spaced 22.0 mm apart on a chamfered baseplate (58.0 x 16.5 x 1.50 mm)
    so neighboring hubs clear the ~28 mm OD M1 motor housing (+2.65 mm radial gap):
      - Left  (-): 0.10 mm (bore 6.10, mouth 3.30, floor 3.62) [snug PLA/PETG]
      - Center(0): 0.20 mm (bore 6.20, mouth 3.40, floor 3.72) [default rotors]
      - Right (+): 0.35 mm (bore 6.35, mouth 3.55, floor 3.87) [loose / ASA]
    """
    plate_len = 58.0
    plate_wid = 16.5
    plate_h = HUB_FLOOR_THICKNESS  # 1.50 mm matches closed hub bottom cap
    hub_y = 1.6                    # leaves clean front apron for debossed '-', '0', '+'
    label_y = -5.4
    spacing = 22.0                 # 22.0 - 5.35 = 16.65 mm clear radius > ~14 mm M1 housing

    with BuildPart() as plate_bp:
        with BuildSketch(Plane.XY):
            RectangleRounded(plate_len, plate_wid, radius=1.5)
        extrude(amount=plate_h)
        # Subtle bottom edge chamfer against elephant's foot
        bottom_edges = plate_bp.edges().filter_by(lambda e: abs(e.bounding_box().max.Z) < 1e-4)
        try:
            chamfer_val = 0.30
            from build123d import chamfer
            chamfer(bottom_edges, length=chamfer_val)
        except Exception:
            pass

    body = _as_solid(plate_bp.part)

    configs = [
        (-spacing, 0.10, "-"),
        (0.0,      0.20, "0"),
        (+spacing, 0.35, "+"),
    ]

    # Fuse all 3 hub bodies first, then cut bores, notches, and labels
    for x_off, _, _ in configs:
        hb = _make_hub_body().translate((x_off, hub_y, 0.0))
        body = _as_solid(body.fuse(hb))

    for x_off, clr, sym in configs:
        bore_c, notch_cs = _make_hub_cutters(clr)
        body = _as_solid(body.cut(bore_c.translate((x_off, hub_y, 0.0))))
        for nc in notch_cs:
            body = _as_solid(body.cut(nc.translate((x_off, hub_y, 0.0))))
        mark = _make_label_mark(sym, x_off, label_y, plate_h, depth=0.65)
        body = _as_solid(body.cut(mark))

    return body


def export_all() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    print("Building main flying propeller replica (fdm_clearance=%.2f mm, lock=%.1f deg)..." % (FDM_CLEARANCE, NOTCH_LOCK_UNDERCUT_DEG))
    prop = build_propeller(fdm_clearance=FDM_CLEARANCE)

    prop_stl = OUT_DIR / "flying_propeller_replica.stl"
    prop_step = OUT_DIR / "flying_propeller_replica.step"
    prop_3mf = OUT_DIR / "flying_propeller_replica.3mf"

    export_stl(prop, str(prop_stl), tolerance=EXPORT_TOL, angular_tolerance=EXPORT_ANG_TOL)
    export_step(prop, str(prop_step))

    mesher = Mesher()
    mesher.add_shape(prop)
    mesher.write(str(prop_3mf))

    print("Building 5-minute M1 hub fit-test coupon (22 mm spacing, 0.10/0.20/0.35 mm, 20 deg lock + 38.2 deg ramp)...")
    coupon = build_hub_fit_test_coupon()
    coupon_stl = OUT_DIR / "hub_fit_test_coupon.stl"
    coupon_step = OUT_DIR / "hub_fit_test_coupon.step"

    export_stl(coupon, str(coupon_stl), tolerance=EXPORT_TOL, angular_tolerance=EXPORT_ANG_TOL)
    export_step(coupon, str(coupon_step))

    for p in (prop_stl, prop_step, prop_3mf, coupon_stl, coupon_step):
        sz = p.stat().st_size
        print(f"  Exported {p.name}: {sz:,} bytes")
        if sz == 0:
            raise RuntimeError(f"Exported file is empty: {p}")


if __name__ == "__main__":
    export_all()
