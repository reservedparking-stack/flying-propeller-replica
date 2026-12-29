"""
Automated mesh integrity, dimensional cross-section audit, and visual photogrammetry
overlay verification for the exported flying propeller replica STL files.
"""

from __future__ import annotations

import math
import os
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from PIL import Image, ImageDraw, ImageEnhance, ImageFont
import pyvista as pv
import trimesh

WORK_DIR = Path(__file__).resolve().parent
_artifact_env = os.environ.get("ARTIFACT_DIR", "").strip()
ARTIFACT_DIR: Path | None = Path(_artifact_env) if _artifact_env else None
PHOTO_DIR = Path(os.environ.get("PHOTO_DIR", str(WORK_DIR / "photos")))

PROP_STL = WORK_DIR / "flying_propeller_replica.stl"
COUPON_STL = WORK_DIR / "hub_fit_test_coupon.stl"


def verify_mesh(path: Path, name: str) -> trimesh.Trimesh:
    mesh = trimesh.load_mesh(str(path))
    parts = mesh.split(only_watertight=False)
    bb_min, bb_max = mesh.bounds
    vol_cm3 = mesh.volume / 1000.0

    print(f"\n=== Mesh Audit: {name} ({path.name}) ===")
    print(f"  Vertices: {len(mesh.vertices):,} | Faces: {len(mesh.faces):,}")
    print(f"  Watertight: {mesh.is_watertight}")
    print(f"  Winding consistent: {mesh.is_winding_consistent}")
    print(f"  Connected components: {len(parts)}")
    print(f"  BBox X: [{bb_min[0]:.3f}, {bb_max[0]:.3f}] (span {bb_max[0]-bb_min[0]:.3f} mm)")
    print(f"  BBox Y: [{bb_min[1]:.3f}, {bb_max[1]:.3f}] (span {bb_max[1]-bb_min[1]:.3f} mm)")
    print(f"  BBox Z: [{bb_min[2]:.3f}, {bb_max[2]:.3f}] (span {bb_max[2]-bb_min[2]:.3f} mm)")
    print(f"  Volume: {vol_cm3:.3f} cm^3")
    print(
        f"  Est. mass (100% solid): "
        f"ASA={vol_cm3*1.07:.2f} g | PLA={vol_cm3*1.24:.2f} g | PETG={vol_cm3*1.27:.2f} g | PP={vol_cm3*0.90:.2f} g"
    )

    assert mesh.is_watertight, f"{name} is NOT watertight!"
    assert mesh.is_winding_consistent, f"{name} winding is NOT consistent!"
    assert mesh.volume > 0, f"{name} volume must be > 0!"
    assert len(parts) == 1, f"{name} has {len(parts)} components (expected 1)!"
    return mesh


def slice_xy(mesh: trimesh.Trimesh, z: float) -> list[np.ndarray]:
    """Return list of 2D polylines (N, 2) at horizontal plane Z = z."""
    sec = mesh.section(plane_origin=[0.0, 0.0, z], plane_normal=[0.0, 0.0, 1.0])
    if sec is None:
        return []
    return [np.asarray(p)[:, :2] for p in sec.discrete]


def _sample_notch_walls(
    polys: list[np.ndarray],
    ang_deg: float,
    cx: float = 0.0,
    cy: float = 0.0,
    r_sample: float = 4.20,
) -> tuple[float, float]:
    """Return exact (y_neg, y_pos) where the flat notch walls cross x_local = r_sample."""
    ang = math.radians(ang_deg)
    ca, sa = math.cos(-ang), math.sin(-ang)
    ys_neg: list[float] = []
    ys_pos: list[float] = []
    for poly in polys:
        dx = poly[:, 0] - cx
        dy = poly[:, 1] - cy
        xr = dx * ca - dy * sa
        yr = dx * sa + dy * ca
        n = len(xr)
        for i in range(n - 1):
            x0, x1 = float(xr[i]), float(xr[i + 1])
            if (x0 - r_sample) * (x1 - r_sample) <= 0.0 and x1 != x0:
                t = (r_sample - x0) / (x1 - x0)
                if 0.0 <= t <= 1.0:
                    yv = float(yr[i] + t * (yr[i + 1] - yr[i]))
                    if -2.80 < yv < -0.50:
                        ys_neg.append(yv)
                    elif 0.50 < yv < 2.80:
                        ys_pos.append(yv)
    y_neg = max(ys_neg) if ys_neg else float("nan")
    y_pos = min(ys_pos) if ys_pos else float("nan")
    return y_neg, y_pos


def audit_slices(mesh: trimesh.Trimesh) -> dict:
    print("\n=== Cross-Section Dimensional Audit (from exported STL) ===")

    # 1. Z = 0.10 mm: bed-contact footprint
    polys_01 = slice_xy(mesh, 0.10)
    radii_01 = [np.hypot(p[:, 0], p[:, 1]) for p in polys_01]
    ring_loops = sum(1 for r in radii_01 if r.mean() > 30.0)
    hub_loops = sum(1 for r in radii_01 if r.max() < 10.0)
    print(
        f"  Z=0.10 mm (bed contact): {len(polys_01)} closed loops "
        f"(ring loops={ring_loops}, hub loops={hub_loops})"
    )
    for i, r in enumerate(radii_01):
        print(f"    loop {i}: r in [{r.min():.2f}, {r.max():.2f}] mm")

    # 2. Z = 3.50 mm: lower hub OD, ID, blade roots
    polys_35 = slice_xy(mesh, 3.50)
    pts_35 = np.vstack(polys_35)
    r_35 = np.hypot(pts_35[:, 0], pts_35[:, 1])
    bore_pts = r_35[r_35 < 4.0]
    bore_id_meas = 2.0 * float(bore_pts.mean())
    # Hub OD: points in (4.8, 5.6) excluding blade protrusions
    od_pts = r_35[(r_35 > 5.0) & (r_35 < 5.55)]
    hub_od_meas = 2.0 * float(np.median(od_pts)) if len(od_pts) else float("nan")
    print(f"  Z=3.50 mm (lower hub): Bore ID={bore_id_meas:.3f} mm (range [{2*bore_pts.min():.3f}, {2*bore_pts.max():.3f}])")
    print(f"  Z=3.50 mm (lower hub): Hub  OD={hub_od_meas:.3f} mm (median of {len(od_pts)} hub arc pts)")

    # 3. Z = 6.30 mm: 3 lugs + 3 asymmetric 20 deg lock notches
    tan_lock = math.tan(math.radians(20.0))
    exp_yn_63 = -1.425 - 1.20 * tan_lock
    exp_yp_63 = 1.425
    exp_w_63 = exp_yp_63 - exp_yn_63
    polys_63 = slice_xy(mesh, 6.30)
    print(f"  Z=6.30 mm (notch zone): {len(polys_63)} lug islands (expected 3)")
    notch_info = []
    y_neg_63_list: list[float] = []
    if len(polys_63) == 3:
        all_pts = np.vstack(polys_63)
        r_all = np.hypot(all_pts[:, 0], all_pts[:, 1])
        print(
            f"    All lug radii: Bore ID={2*r_all.min():.3f} mm | Hub OD={2*r_all.max():.3f} mm"
        )
        for k in range(3):
            ang_deg = k * 120.0 + 12.0
            y_neg, y_pos = _sample_notch_walls(polys_63, ang_deg)
            y_neg_63_list.append(y_neg)
            w_meas = y_pos - y_neg
            y_center = 0.5 * (y_pos + y_neg)
            notch_info.append((ang_deg, w_meas, y_center))
            print(
                f"    Notch {k} (target {ang_deg:5.1f} deg) @ Z=6.30: width={w_meas:.3f} (exp {exp_w_63:.3f}) "
                f"(walls y=[{y_neg:.3f}, {y_pos:+.3f}], exp=[{exp_yn_63:.3f}, {exp_yp_63:+.3f}])"
            )
            assert abs(y_neg - exp_yn_63) <= 0.04, f"Notch {k} Z=6.30 lock wall mismatch: {y_neg:.3f}"
            assert abs(y_pos - exp_yp_63) <= 0.04, f"Notch {k} Z=6.30 release wall mismatch: {y_pos:.3f}"
            assert abs(w_meas - exp_w_63) <= 0.05, f"Notch {k} width {w_meas:.3f} != {exp_w_63:.3f} ± 0.05 mm!"

    # 3b. Z = 7.45 mm: 20.0 deg helical-dovetail lock wall + 38.2 deg +Y release ramp
    exp_y_neg = -1.425 - 0.05 * tan_lock
    exp_y_pos = 1.425 + 0.55 * (0.65 / 0.70)
    polys_745 = slice_xy(mesh, 7.45)
    assert len(polys_745) == 3, f"Z=7.45 mm expected 3 lug islands, got {len(polys_745)}"
    for k in range(3):
        ang_deg = k * 120.0 + 12.0
        y_neg, y_pos = _sample_notch_walls(polys_745, ang_deg)
        w_flare = y_pos - y_neg
        lock_deg = math.degrees(math.atan2(y_neg - y_neg_63_list[k], 7.45 - 6.30))
        print(
            f"    Notch {k} clutch @ Z=7.45 mm: y_neg={y_neg:.3f} (exp {exp_y_neg:.3f}, lock={lock_deg:.2f}°) | "
            f"y_pos={y_pos:+.3f} (ramp, exp {exp_y_pos:+.3f}) | mouth={w_flare:.3f} mm"
        )
        assert abs(y_neg - exp_y_neg) <= 0.03, f"Notch {k} lock wall mismatch: {y_neg:.3f}"
        assert abs(y_pos - exp_y_pos) <= 0.05, f"Notch {k} release ramp mismatch: {y_pos:.3f}"
        assert abs(lock_deg - 20.0) <= 0.6, f"Notch {k} lock angle {lock_deg:.2f}° != 20.0 ± 0.6°"
        assert w_flare > 3.30, f"Notch {k} flared mouth width {w_flare:.3f} <= 3.30 mm!"

    # 3c. Axial wall profile summary for Notch 0 (12 deg) at Z = 5.70 / 6.30 / 6.80 / 7.45 mm
    print("  Notch 0 axial wall profile (Z=5.70 / 6.30 / 6.80 / 7.45 mm):")
    y_neg_hist = []
    for zc in (5.70, 6.30, 6.80, 7.45):
        yn, yp = _sample_notch_walls(slice_xy(mesh, zc), 12.0)
        y_neg_hist.append(yn)
        print(f"    Z={zc:.2f} mm: y_neg={yn:.3f} | y_pos={yp:+.3f} | width={yp - yn:.3f} mm")
    slope_deg = math.degrees(math.atan2(y_neg_hist[-1] - y_neg_hist[0], 7.45 - 5.70))
    print(f"    Measured Notch 0 lock-wall undercut (Z=5.70..7.45): {slope_deg:.2f}° (exp 20.00°)")
    assert abs(slope_deg - 20.0) <= 0.6, f"Driven lock wall angle {slope_deg:.2f}° != 20.0 ± 0.6°"

    # 4. Z = 4.60 mm: blade trailing tips rising above 2.2 mm ring
    polys_46 = slice_xy(mesh, 4.60)
    pts_46 = np.vstack(polys_46)
    r_46 = np.hypot(pts_46[:, 0], pts_46[:, 1])
    tip_r_46 = r_46[r_46 > 10.0]
    if len(tip_r_46):
        print(
            f"  Z=4.60 mm (above ring): blade tip radii in "
            f"[{tip_r_46.min():.2f}, {tip_r_46.max():.2f}] mm (expected <= 39.50)"
        )
        assert tip_r_46.max() <= 39.50, f"Blade tip radius {tip_r_46.max():.2f} > 39.50 mm!"
    else:
        print("  Z=4.60 mm: NO blade tip geometry found!")

    assert abs(bore_id_meas - 6.20) <= 0.05, f"Bore ID {bore_id_meas:.3f} != 6.20 ± 0.05 mm!"
    assert abs(hub_od_meas - 10.70) <= 0.05, f"Hub OD {hub_od_meas:.3f} != 10.70 ± 0.05 mm!"

    return {
        "bore_id": bore_id_meas,
        "hub_od": hub_od_meas,
        "polys_63": polys_63,
        "notch_info": notch_info,
    }


def audit_coupon_slices(coupon: trimesh.Trimesh) -> None:
    """Verify the 3 hubs on the 22 mm M1-clearing coupon match 0.10 / 0.20 / 0.35 mm + 20.0 deg lock."""
    spacing = 22.0
    clear_r = spacing - 5.35
    assert clear_r > 15.0, f"Coupon hub clear radius {clear_r:.2f} mm <= 15.0 mm!"
    bb_min, bb_max = coupon.bounds
    assert -29.05 <= bb_min[0] <= -28.95 and 28.95 <= bb_max[0] <= 29.05, f"Coupon X bounds failed: {bb_min[0]:.2f}, {bb_max[0]:.2f}"
    print(f"\n=== Hub Fit-Test Coupon Audit (22.0 mm spacing, clear R={clear_r:.2f} mm > Ø28 mm M1 housing) ===")

    polys63 = slice_xy(coupon, 6.30)
    polys745 = slice_xy(coupon, 7.45)
    pts63 = np.vstack(polys63)
    tan_lock = math.tan(math.radians(20.0))
    ramp_dz_ratio = 0.55 * (0.65 / 0.70)

    for label, x_off, exp_id, exp_w in [
        ("- (0.10)", -spacing, 6.10, 2.75),
        ("0 (0.20)",      0.0, 6.20, 2.85),
        ("+ (0.35)", +spacing, 6.35, 3.00),
    ]:
        dx = pts63[:, 0] - x_off
        dy = pts63[:, 1] - 1.6
        r = np.hypot(dx, dy)
        rh = r[r < 6.0]
        id_meas = 2.0 * float(rh.min())
        od_meas = 2.0 * float(rh.max())

        yn63, yp63 = _sample_notch_walls(polys63, 12.0, cx=x_off, cy=1.6)
        yn7, yp7 = _sample_notch_walls(polys745, 12.0, cx=x_off, cy=1.6)
        exp_yn63 = -exp_w / 2.0 - 1.20 * tan_lock
        exp_yp63 = exp_w / 2.0
        exp_yn7 = -exp_w / 2.0 - 0.05 * tan_lock
        exp_yp7 = exp_w / 2.0 + ramp_dz_ratio
        lock_deg = math.degrees(math.atan2(yn7 - yn63, 7.45 - 6.30))

        print(
            f"  Hub {label}: ID={id_meas:.3f} ({exp_id:.2f}) | OD={od_meas:.3f} | "
            f"@6.30 y=[{yn63:.3f},{yp63:+.3f}] | @7.45 y=[{yn7:.3f},{yp7:+.3f}] | lock={lock_deg:.2f}°"
        )
        assert abs(id_meas - exp_id) <= 0.05
        assert abs(yn63 - exp_yn63) <= 0.04, f"Coupon {label} Z=6.30 lock wall mismatch: {yn63:.3f}"
        assert abs(yp63 - exp_yp63) <= 0.04, f"Coupon {label} Z=6.30 release wall mismatch: {yp63:.3f}"
        assert abs(yn7 - exp_yn7) <= 0.03, f"Coupon {label} Z=7.45 lock wall mismatch: {yn7:.3f}"
        assert abs(yp7 - exp_yp7) <= 0.05, f"Coupon {label} Z=7.45 release ramp mismatch: {yp7:.3f}"
        assert abs(lock_deg - 20.0) <= 0.6, f"Coupon {label} lock angle {lock_deg:.2f}° != 20.0 ± 0.6°"


def extract_feature_edges(mesh: trimesh.Trimesh, angle_deg: float = 22.0) -> np.ndarray:
    """Return (M, 2, 3) array of sharp dihedral feature edges for crisp CAD wireframe."""
    angles = mesh.face_adjacency_angles
    edges = mesh.face_adjacency_edges
    sharp = edges[angles > math.radians(angle_deg)]
    return mesh.vertices[sharp]


def plot_mesh_shaded(ax, mesh: trimesh.Trimesh, elev: float, azim: float,
                     color=(0.56, 0.78, 0.36, 1.0), lim=44.0, center=(0, 0, 2.5),
                     edge_alpha=0.0):
    verts = mesh.vertices
    tris = verts[mesh.faces]
    # Simple directional lambert shading for clear 3D readability
    normals = mesh.face_normals
    light = np.array([0.45, -0.55, 0.70])
    light /= np.linalg.norm(light)
    shade = np.clip(np.dot(normals, light), 0.0, 1.0)
    ambient = 0.38
    brightness = ambient + (1.0 - ambient) * shade
    base = np.array(color[:3])
    fcols = np.clip(base[None, :] * brightness[:, None], 0.0, 1.0)
    rgba = np.column_stack([fcols, np.full(len(fcols), color[3])])

    poly = Poly3DCollection(
        tris,
        facecolors=rgba,
        edgecolors=(0.15, 0.25, 0.1, edge_alpha) if edge_alpha > 0 else "none",
        linewidths=0.15 if edge_alpha > 0 else 0.0,
    )
    ax.add_collection3d(poly)
    ax.set_xlim(center[0] - lim, center[0] + lim)
    ax.set_ylim(center[1] - lim, center[1] + lim)
    ax.set_zlim(center[2] - lim * 0.55, center[2] + lim * 0.55)
    try:
        ax.set_box_aspect([1, 1, 0.55])
    except Exception:
        pass
    ax.view_init(elev=elev, azim=azim)


def render_engineering_views(prop: trimesh.Trimesh, coupon: trimesh.Trimesh, audit: dict) -> Path:
    fig = plt.figure(figsize=(18, 11.5), dpi=150, facecolor="#f8f9fa")
    fig.suptitle(
        "Flying Propeller Replica — CAD Verification & Engineering Views (All dims in mm)",
        fontsize=15,
        fontweight="bold",
        y=0.97,
    )

    # Panel 1: Top view (+Z, notched hub side)
    ax1 = fig.add_subplot(2, 3, 1)
    segs = extract_feature_edges(prop, angle_deg=20.0)
    lc1 = LineCollection(segs[:, :, :2], colors="#2d5a1b", linewidths=0.75, alpha=0.9)
    ax1.add_collection(lc1)
    ax1.set_xlim(-43, 43)
    ax1.set_ylim(-43, 43)
    ax1.set_aspect("equal")
    ax1.grid(True, linestyle="--", alpha=0.35)
    ax1.set_title("Top View (+Z: Notched Hub Side)\nOD = 80.0 mm | LE=low CW, TE=high CCW")
    ax1.set_xlabel("X (mm)")
    ax1.set_ylabel("Y (mm)")

    # Panel 2: Bottom view (-Z, closed cap side, X flipped for viewing from -Z)
    ax2 = fig.add_subplot(2, 3, 2)
    bot_segs = segs[:, :, :2].copy()
    bot_segs[:, :, 0] = -bot_segs[:, :, 0]
    lc2 = LineCollection(bot_segs, colors="#3d6b28", linewidths=0.75, alpha=0.9)
    ax2.add_collection(lc2)
    ax2.set_xlim(-43, 43)
    ax2.set_ylim(-43, 43)
    ax2.set_aspect("equal")
    ax2.grid(True, linestyle="--", alpha=0.35)
    ax2.set_title("Bottom View (-Z: Closed Cap / Flight-Top)\nCCW spin pushes air down for lift")
    ax2.set_xlabel("-X (mm)")
    ax2.set_ylabel("Y (mm)")

    # Panel 3: Isometric 3D shaded view
    ax3 = fig.add_subplot(2, 3, 3, projection="3d")
    plot_mesh_shaded(ax3, prop, elev=32, azim=-55, lim=42.0, center=(0, 0, 3.0))
    ax3.set_title("Isometric 3D View (Print Orientation, Z=0)")
    ax3.set_xlabel("X")
    ax3.set_ylabel("Y")
    ax3.set_zlabel("Z")

    # Panel 4: Zoomed Hub / Notch 3D view
    ax4 = fig.add_subplot(2, 3, 4, projection="3d")
    # Subset triangles touching hub area (radius < 14 mm) for crisp closeup
    tri_centers = prop.triangles_center
    mask = np.hypot(tri_centers[:, 0], tri_centers[:, 1]) < 14.0
    sub_faces = prop.faces[mask]
    hub_sub = trimesh.Trimesh(vertices=prop.vertices, faces=sub_faces, process=False)
    plot_mesh_shaded(ax4, hub_sub, elev=30, azim=-65, lim=8.5, center=(0, 0, 3.8))
    ax4.set_zlim(0, 8.2)
    try:
        ax4.set_box_aspect([1, 1, 0.52])
    except Exception:
        pass
    ax4.set_title("Zoomed Hub & 20° Helical-Lock M1 Clutch\nOD=10.7 | ID=6.20 | 20° Lock Undercut + 38° Ramp")
    ax4.set_xlabel("X")
    ax4.set_ylabel("Y")
    ax4.set_zlabel("Z")

    # Panel 5: Section slice at Z = 6.30 mm annotated
    ax5 = fig.add_subplot(2, 3, 5)
    for p in audit["polys_63"]:
        ax5.fill(p[:, 0], p[:, 1], facecolor="#a3d177", edgecolor="#1e4410", linewidth=1.2)
    th = np.linspace(0, 2 * np.pi, 180)
    ax5.plot(3.10 * np.cos(th), 3.10 * np.sin(th), "r--", lw=0.8, label="Bore ID 6.20")
    ax5.plot(5.35 * np.cos(th), 5.35 * np.sin(th), "b:", lw=0.9, label="Hub OD 10.70")
    for ang_deg, w_meas, _ in audit["notch_info"]:
        ar = math.radians(ang_deg)
        ax5.plot([0, 6.2 * math.cos(ar)], [0, 6.2 * math.sin(ar)], "m-.", lw=0.7, alpha=0.8)
        ax5.text(
            6.55 * math.cos(ar),
            6.55 * math.sin(ar),
            f"{ang_deg:.0f}°\nW={w_meas:.2f}",
            ha="center",
            va="center",
            fontsize=8,
            color="#660066",
            fontweight="bold",
        )
    ax5.set_xlim(-8.8, 8.8)
    ax5.set_ylim(-8.8, 8.8)
    ax5.set_aspect("equal")
    ax5.grid(True, linestyle="--", alpha=0.35)
    ax5.legend(loc="lower left", fontsize=7.5)
    ax5.set_title(
        f"STL Section at Z = 6.30 mm (Mid-Undercut)\n"
        f"Meas: OD={audit['hub_od']:.2f} | ID={audit['bore_id']:.2f} mm"
    )
    ax5.set_xlabel("X (mm)")
    ax5.set_ylabel("Y (mm)")

    # Panel 6: Hub Fit-Test Coupon 3D view (22 mm M1-clear spacing)
    ax6 = fig.add_subplot(2, 3, 6, projection="3d")
    plot_mesh_shaded(ax6, coupon, elev=56, azim=-86, lim=31.0, center=(0, 0, 2.5), color=(0.35, 0.65, 0.85, 1.0))
    ax6.set_zlim(0, 12.0)
    try:
        ax6.set_box_aspect([1, 1, 0.30])
    except Exception:
        pass
    ax6.text(-22, -9.8, 1.8, "− (0.10)", ha="center", fontsize=8, fontweight="bold")
    ax6.text(0, -9.8, 1.8, "0 (0.20)", ha="center", fontsize=8, fontweight="bold")
    ax6.text(22, -9.8, 1.8, "+ (0.35)", ha="center", fontsize=8, fontweight="bold")
    ax6.set_title("5-Min M1 Hub Fit-Test Coupon (22 mm Spacing)\n− (0.10) | 0 (0.20) | + (0.35 mm) · 20° Lock Clutch")
    ax6.set_xlabel("X")
    ax6.set_ylabel("Y")
    ax6.set_zlabel("Z")

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_path = WORK_DIR / "cad_engineering_views.png"
    plt.savefig(out_path, dpi=150)
    plt.close(fig)
    print(f"Saved {out_path}")
    return out_path


def project_3d(pts: np.ndarray, cx: float, cy: float, scale: float, elev_deg: float, rot_deg: float) -> np.ndarray:
    """Orthographic projection matching the photogrammetry verification camera model."""
    r = math.radians(rot_deg)
    cr, sr = math.cos(r), math.sin(r)
    xr = pts[:, 0] * cr - pts[:, 1] * sr
    yr = pts[:, 0] * sr + pts[:, 1] * cr
    zr = pts[:, 2]
    e = math.radians(elev_deg)
    sx = cx + scale * xr
    sy = cy - scale * (yr * math.sin(e) + zr * math.cos(e))
    return np.column_stack([sx, sy])


def render_photo_overlays(prop: trimesh.Trimesh) -> Path | None:
    # Tuple: (title, fname, crop_box, ring_cx, ring_cy, ring_scale, elev, rot, hub_cx, hub_cy, hub_scale)
    views = [
        (
            "Photo 1 (Oblique Side, 21.5°)",
            "photo-20261226-194425-hjdjcf.jpg",
            (230, 175, 830, 425),
            533.5, 297.0, 6.76, 21.5, 180.0,
            533.0, 287.0, 6.76,
        ),
        (
            "Photo 2 (Oblique + Ruler, 36.0°)",
            "photo-20261226-194425-wu937y.jpg",
            (260, 155, 765, 460),
            524.0, 307.0, 5.42, 36.0, 91.0,
            526.0, 295.0, 5.42,
        ),
        (
            "Photo 3 (Close Oblique, 35.0°)",
            "photo-20261226-194425-731po8.jpg",
            (175, 110, 835, 515),
            506.0, 308.0, 7.66, 35.0, 178.0,
            510.5, 285.5, 7.66,
        ),
        (
            "Photo 4 (Top-Down + Ruler, 90.0°)",
            "photo-20261226-194425-zk0bl7.jpg",
            (310, 95, 815, 576),
            558.0, 343.0, 5.44, 90.0, 0.0,
            555.0, 342.5, 5.95,
        ),
    ]

    if not PHOTO_DIR.is_dir() or not all((PHOTO_DIR / v[1]).is_file() for v in views):
        print(f"Skipping photo overlay render (reference photos not found in {PHOTO_DIR}); set PHOTO_DIR to enable.")
        return None

    feature_segs = extract_feature_edges(prop, angle_deg=14.0)

    fig, axes = plt.subplots(2, 2, figsize=(15, 11.5), dpi=150, facecolor="#141414")
    fig.suptitle(
        "Actual Exported STL Wireframe Projected onto Reference Photos 1–4\n"
        "(Cyan = Outer ring & blades; Magenta = Hub & 3 notches; Yellow inset = Perspective-centered hub)",
        color="white",
        fontsize=13,
        fontweight="bold",
        y=0.97,
    )

    mids = 0.5 * (feature_segs[:, 0, :] + feature_segs[:, 1, :])
    is_hub = np.hypot(mids[:, 0], mids[:, 1]) < 7.5

    for ax, (title, fname, crop_box, cx, cy, scale, elev, rot, hcx, hcy, hscale) in zip(axes.flat, views):
        img = Image.open(PHOTO_DIR / fname).crop(crop_box)
        ax.imshow(img)
        x0, y0, x1, y1 = crop_box

        p0 = project_3d(feature_segs[:, 0, :], cx, cy, scale, elev, rot) - [x0, y0]
        p1 = project_3d(feature_segs[:, 1, :], cx, cy, scale, elev, rot) - [x0, y0]
        segs_2d = np.stack([p0, p1], axis=1)

        ax.add_collection(LineCollection(segs_2d[~is_hub], colors="#00f0ff", linewidths=0.85, alpha=0.82))
        ax.add_collection(LineCollection(segs_2d[is_hub], colors="#ff2b9c", linewidths=1.05, alpha=0.90))

        ax.set_xlim(0, x1 - x0)
        ax.set_ylim(y1 - y0, 0)
        ax.set_title(title, color="white", fontsize=11)
        ax.axis("off")

        # Add zoomed hub inset centered using the hub's local perspective pose
        inset_ax = ax.inset_axes([0.02, 0.56, 0.34, 0.40])
        inset_ax.imshow(img)
        hp0 = project_3d(feature_segs[:, 0, :], hcx, hcy, hscale, elev, rot) - [x0, y0]
        hp1 = project_3d(feature_segs[:, 1, :], hcx, hcy, hscale, elev, rot) - [x0, y0]
        hsegs_2d = np.stack([hp0, hp1], axis=1)
        inset_ax.add_collection(LineCollection(hsegs_2d[~is_hub], colors="#00f0ff", linewidths=0.8, alpha=0.72))
        inset_ax.add_collection(LineCollection(hsegs_2d[is_hub], colors="#ff2b9c", linewidths=1.15, alpha=0.95))
        hc = project_3d(np.array([[0.0, 0.0, 3.8]]), hcx, hcy, hscale, elev, rot)[0] - [x0, y0]
        hw = hscale * 7.8
        inset_ax.set_xlim(hc[0] - hw, hc[0] + hw)
        inset_ax.set_ylim(hc[1] + hw, hc[1] - hw)
        inset_ax.set_xticks([])
        inset_ax.set_yticks([])
        for sp in inset_ax.spines.values():
            sp.set_edgecolor("#ffdd33")
            sp.set_linewidth(1.5)

    plt.tight_layout(rect=[0, 0, 1, 0.93])
    out_path = WORK_DIR / "photo_vs_cad_overlay.png"
    plt.savefig(out_path, dpi=150, facecolor="#141414")
    plt.close(fig)
    print(f"Saved {out_path}")
    return out_path


def _load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    ]
    for p in candidates:
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def _make_hub_plotter(w: int = 1920, h: int = 1440) -> pv.Plotter:
    pl = pv.Plotter(off_screen=True, window_size=[w, h])
    pl.set_background("#eef3f7", top="#fbfcfe")
    pl.remove_all_lights()
    pl.add_light(pv.Light(position=(65, -80, 95), focal_point=(0, 1.6, 4.5), color="#fffcf5", intensity=1.00))
    pl.add_light(pv.Light(position=(-70, -45, 55), focal_point=(0, 1.6, 4.5), color="#dce9f8", intensity=0.58))
    pl.add_light(pv.Light(position=(-20, 85, 70), focal_point=(0, 1.6, 4.5), color="#ffffff", intensity=0.68))
    return pl


def _fig_to_pil(fig: plt.Figure, out_w: int = 960, out_h: int = 720) -> Image.Image:
    fig.canvas.draw()
    buf = np.asarray(fig.canvas.buffer_rgba())
    im = Image.fromarray(buf[:, :, :3])
    plt.close(fig)
    return im.resize((out_w, out_h), Image.Resampling.LANCZOS)


def render_hub_clutch_audit(prop: trimesh.Trimesh) -> Path:
    """
    Create crisp 2x2 studio diagnostic sheet hub_clutch_audit.png:
      A. PyVista/VTK studio 3/4 macro of widened 22 mm M1-clearing coupon
      B. PyVista/VTK extreme close-up of center '0' hub looking straight down Notch 2 (252 deg)
      C. Direct STL axial cross-section at r = 4.20 mm (Flight-UP) with 6SCM1T prong schematic
      D. Real Photo 3 wear forensics + top-down 22 mm vs old 16 mm M1 housing clearance diagram
    """
    pv_coupon = pv.read(str(COUPON_STL)).compute_normals(split_vertices=True, feature_angle=35.0)
    mat_coupon = dict(color="#2c8cc9", ambient=0.22, diffuse=0.75, specular=0.24, specular_power=28, smooth_shading=True)

    # Panel A: Full coupon 3/4 studio macro (22 mm spacing + -, 0, + marks clearly framed)
    pl_a = _make_hub_plotter(1920, 1440)
    floor = pv.Disc(center=(0.0, 0.0, -0.04), inner=0.0, outer=150.0, normal=(0, 0, 1), r_res=1, c_res=96)
    pl_a.add_mesh(floor, color="#e3e8ee", ambient=0.48, diffuse=0.48, specular=0.0, lighting=True)
    pl_a.add_mesh(pv_coupon, **mat_coupon)
    pl_a.camera_position = [(0.0, -82.0, 56.0), (0.0, 0.0, 2.2), (0.0, 0.0, 1.0)]
    pl_a.camera.zoom(1.0)
    img_a = Image.fromarray(pl_a.screenshot(return_img=True)).resize((960, 720), Image.Resampling.LANCZOS)
    pl_a.close()

    # Panel B: Extreme close-up looking straight down Notch 2 (252 deg) on center '0' hub (0, 1.6)
    # From front (-Y), -Y_local (90 deg lock wall) is LEFT, +Y_local (38.2 deg release ramp) is RIGHT.
    ang2 = math.radians(252.0)
    cam_r = 18.2
    pl_b = _make_hub_plotter(1920, 1440)
    pl_b.add_mesh(pv_coupon, **mat_coupon)
    pl_b.camera_position = [
        (cam_r * math.cos(ang2), 1.6 + cam_r * math.sin(ang2), 11.4),
        (0.0, 1.6, 5.95),
        (0.0, 0.0, 1.0),
    ]
    pl_b.camera.zoom(1.08)
    img_b = Image.fromarray(pl_b.screenshot(return_img=True)).resize((960, 720), Image.Resampling.LANCZOS)
    pl_b.close()

    # Overlay crisp wall callout labels on Panel B
    db = ImageDraw.Draw(img_b)
    fb_sm = _load_font(15, bold=True)
    db.rounded_rectangle([18, 18, 438, 52], radius=6, fill=(255, 255, 255, 240), outline="#b91c1c", width=2)
    db.text((29, 26), "LEFT: 20° Helical Lock Undercut (holds M1 ON)", fill="#991b1b", font=fb_sm)
    db.rounded_rectangle([570, 18, 942, 52], radius=6, fill=(255, 255, 255, 240), outline="#0f766e", width=2)
    db.text((581, 26), "RIGHT: 38.2° Release Ramp (0.55×0.70)", fill="#0f766e", font=fb_sm)

    # Panel C: Direct STL axial cross-section at r = 4.20 mm through Notch 0 (12 deg), Flight-UP
    ang0 = math.radians(12.0)
    u_r = np.array([math.cos(ang0), math.sin(ang0), 0.0])
    u_t = np.array([-math.sin(ang0), math.cos(ang0), 0.0])
    sec = prop.section(plane_origin=4.20 * u_r, plane_normal=u_r)
    fig_c, ax_c = plt.subplots(figsize=(8.0, 6.0), dpi=150, facecolor="#ffffff")
    if sec is not None:
        for lp in sec.discrete:
            pts = np.asarray(lp)
            ts = pts @ u_t
            zs_fl = 7.50 - pts[:, 2]
            if ts.min() > -6.0 and ts.max() < 6.0 and pts[:, 2].max() > 4.0:
                ax_c.fill(ts, zs_fl, facecolor="#8bc34a", edgecolor="#1e4410", linewidth=2.0, alpha=0.88, zorder=2)

    # Schematic of mating black 6SCM1T male dovetail prong seated against the 20 deg female lock pocket
    prong_t = [-1.52, -2.14, 0.25, 0.05]
    prong_z = [0.10, 2.05, 2.05, 0.10]
    ax_c.fill(prong_t, prong_z, facecolor="#262b33", alpha=0.20, edgecolor="#262b33", linestyle="--", linewidth=1.6, zorder=3, label="Mating 6SCM1T prong (schematic)")

    # Highlight left 20.0 deg helical-dovetail lock wall & right 38.2 deg release ramp directly on STL outline
    y_lock_floor = -1.425 - 2.40 * math.tan(math.radians(20.0))  # -2.299 mm
    ax_c.plot([-1.425, y_lock_floor], [0.0, 2.40], color="#b91c1c", linewidth=3.4, zorder=4)
    ax_c.plot([1.425, 1.425, 1.975], [2.40, 0.70, 0.00], color="#0f766e", linewidth=3.4, zorder=4)

    # Annotations & motion arrows
    ax_c.annotate(
        "20.0° Helical Lock Undercut\nM1 torque clamps DOWN\n10.0–14.9 g (2.7–4.0× lift!)",
        xy=(-1.88, 1.25), xytext=(-4.48, 0.70),
        fontsize=7.9, fontweight="bold", color="#991b1b",
        bbox=dict(boxstyle="round,pad=0.26", fc="#fef2f2", ec="#b91c1c", lw=1.2),
        arrowprops=dict(arrowstyle="->", color="#b91c1c", lw=1.6),
    )
    ax_c.annotate(
        "38.2° Release & Drop-On\nRamp (0.55 × 0.70 mm)\nCams UP on M1 OFF",
        xy=(1.70, 0.35), xytext=(2.05, 0.98),
        fontsize=7.9, fontweight="bold", color="#0f766e",
        bbox=dict(boxstyle="round,pad=0.26", fc="#f0fdfa", ec="#0f766e", lw=1.2),
        arrowprops=dict(arrowstyle="->", color="#0f766e", lw=1.6),
    )
    ax_c.annotate(
        "1.70 mm vertical\n(Desk Fan mode)",
        xy=(1.425, 1.75), xytext=(2.08, 2.22),
        fontsize=7.5, color="#1e293b",
        bbox=dict(boxstyle="round,pad=0.22", fc="#f8fafc", ec="#64748b", lw=0.9, alpha=0.95),
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.2),
    )
    # Dimension arrows
    ax_c.annotate("", xy=(-1.425, -0.22), xytext=(1.975, -0.22), arrowprops=dict(arrowstyle="<->", color="#1e293b", lw=1.2))
    ax_c.text(0.275, -0.27, "Rim mouth 3.400 mm (0.20 clr)", ha="center", va="top", fontsize=7.9, fontweight="bold", color="#1e293b")
    ax_c.annotate("", xy=(y_lock_floor, 2.66), xytext=(1.425, 2.66), arrowprops=dict(arrowstyle="<->", color="#1e293b", lw=1.2))
    ax_c.text(-0.437, 2.72, "Floor 3.724 mm  |  Depth 2.40 mm", ha="center", va="bottom", fontsize=7.9, fontweight="bold", color="#1e293b")
    # Torque direction arrows
    ax_c.annotate("", xy=(-1.62, 1.50), xytext=(-0.60, 1.50), arrowprops=dict(arrowstyle="->", color="#b91c1c", lw=1.8))
    ax_c.text(-1.05, 1.60, "M1 ON: Clamp", ha="center", fontsize=7.4, fontweight="bold", color="#991b1b")
    ax_c.annotate("", xy=(1.22, 0.96), xytext=(0.30, 1.24), arrowprops=dict(arrowstyle="->", color="#0f766e", lw=1.8))
    ax_c.text(0.75, 0.78, "OFF: Coast out", ha="center", fontsize=7.4, fontweight="bold", color="#0f766e")

    ax_c.set_xlim(-4.60, 4.55)
    ax_c.set_ylim(-0.55, 3.15)
    ax_c.set_xlabel("Tangential coordinate t at r = 4.20 mm  (−t = CW Lock  |  +t = CCW Release)", fontsize=9)
    ax_c.set_ylabel("Flight-UP height Z_flight (mm)  [0 = open hub rim]", fontsize=9)
    ax_c.set_title("Direct STL Axial Cross-Section — Notch 0 (12°), Flight Orientation UP", fontsize=10.5, fontweight="bold")
    ax_c.grid(True, linestyle="--", alpha=0.35)
    ax_c.set_aspect("equal")
    ax_c.legend(loc="lower left", fontsize=7.4, framealpha=0.92)

    ax_c_r = ax_c.twinx()
    ax_c_r.set_ylabel("Print-bed Z_print (mm)", fontsize=8.5, color="#475569")
    ax_c_r.tick_params(axis="y", colors="#475569", labelsize=8)
    fig_c.tight_layout()
    fig_c.canvas.draw()
    ylo, yhi = ax_c.get_ylim()
    ax_c_r.set_ylim(7.50 - ylo, 7.50 - yhi)
    img_c = _fig_to_pil(fig_c, 960, 720)

    # Panel D: Early disengagement vs full-RPM climb gain (left) + M1 housing clearance schematic (right)
    fig_d = plt.figure(figsize=(8.0, 6.0), dpi=150, facecolor="#ffffff")
    gs = fig_d.add_gridspec(1, 2, width_ratios=[1.08, 1.08], wspace=0.26)

    ax_d1 = fig_d.add_subplot(gs[0, 0])
    rpm_labels = ["4,200\nRPM", "4,600\nRPM", "5,000\nRPM", "5,523\n(Peak)"]
    peaks_m = [0.30, 0.85, 1.54, 2.40]
    bar_colors = ["#cbd5e1", "#94a3b8", "#64748b", "#0f766e"]
    bars = ax_d1.bar(rpm_labels, peaks_m, color=bar_colors, edgecolor="#0f172a", linewidth=1.1, width=0.64, zorder=3)
    for b, h in zip(bars, peaks_m):
        ax_d1.text(b.get_x() + b.get_width() / 2.0, h + 0.06, f"{h:.2f} m", ha="center", va="bottom", fontsize=8.2, fontweight="bold", color="#0f172a")
    ax_d1.annotate(
        "0° wall: friction only\n0.7–1.1× lift (slips early)",
        xy=(1.0, 1.07), xytext=(-0.38, 1.92),
        fontsize=7.3, fontweight="bold", color="#991b1b",
        bbox=dict(boxstyle="round,pad=0.22", fc="#fef2f2", ec="#b91c1c", lw=1.0),
        arrowprops=dict(arrowstyle="->", color="#b91c1c", lw=1.3),
    )
    ax_d1.annotate(
        "20° lock:\n2.7–4.0× lift\n(+55% to +180%)",
        xy=(3.0, 2.63), xytext=(1.55, 2.78),
        fontsize=7.3, fontweight="bold", color="#0f766e",
        bbox=dict(boxstyle="round,pad=0.22", fc="#f0fdfa", ec="#0f766e", lw=1.0),
        arrowprops=dict(arrowstyle="->", color="#0f766e", lw=1.3),
    )
    ax_d1.set_ylim(0.0, 3.40)
    ax_d1.set_ylabel("Peak Climb Height (m)", fontsize=8.8)
    ax_d1.set_title("Vortex-4 ASA (3×AA) vs.\nRelease RPM", fontsize=9.8, fontweight="bold")
    ax_d1.grid(axis="y", linestyle="--", alpha=0.35, zorder=0)
    ax_d1.tick_params(axis="both", labelsize=7.8)

    ax_d2 = fig_d.add_subplot(gs[0, 1])
    from matplotlib.patches import Circle, FancyBboxPatch
    plate = FancyBboxPatch((-29.0, -8.25), 58.0, 16.5, boxstyle="round,pad=0.0,rounding_size=1.5",
                           facecolor="#dbeafe", edgecolor="#1e40af", linewidth=1.6, zorder=1)
    ax_d2.add_patch(plate)
    for hx, lbl in [(-22.0, "−\n0.10"), (0.0, "0\n0.20"), (22.0, "+\n0.35")]:
        ax_d2.add_patch(Circle((hx, 1.6), 5.35, facecolor="#2c8cc9", edgecolor="#0f172a", linewidth=1.3, zorder=3))
        ax_d2.add_patch(Circle((hx, 1.6), 3.10, facecolor="#eef3f7", edgecolor="#0f172a", linewidth=0.9, zorder=4))
        ax_d2.text(hx, -5.95, lbl, ha="center", va="center", fontsize=6.8, fontweight="bold", color="#0f172a", zorder=5)
    m1_ring = Circle((0.0, 1.6), 14.0, facecolor="#fee2e2", alpha=0.28, edgecolor="#dc2626", linestyle="--", linewidth=2.0, zorder=2, label="M1 shroud Ø28 mm")
    ax_d2.add_patch(m1_ring)
    for ox in (-16.0, 16.0):
        old_c = Circle((ox, 1.6), 5.35, facecolor="none", edgecolor="#ea580c", linestyle=":", linewidth=1.5, zorder=5,
                       label="Old 16 mm (collides!)" if ox < 0 else None)
        ax_d2.add_patch(old_c)
    ax_d2.annotate("", xy=(14.0, 10.6), xytext=(16.65, 10.6), arrowprops=dict(arrowstyle="<->", color="#15803d", lw=1.4))
    ax_d2.text(15.3, 12.2, "+2.65 mm\ngap", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#15803d")
    ax_d2.annotate("", xy=(0.0, 17.8), xytext=(22.0, 17.8), arrowprops=dict(arrowstyle="<->", color="#0f172a", lw=1.3))
    ax_d2.text(11.0, 18.6, "22.0 mm spacing", ha="center", va="bottom", fontsize=7.8, fontweight="bold", color="#0f172a")
    ax_d2.set_xlim(-32.0, 32.0)
    ax_d2.set_ylim(-15.5, 22.8)
    ax_d2.set_aspect("equal")
    ax_d2.legend(loc="lower center", fontsize=7.2, ncol=2, frameon=True, framealpha=0.95)
    ax_d2.set_title("Coupon M1 Housing Clearance\n58 × 16.5 mm (22 mm pitch)", fontsize=9.8, fontweight="bold")
    ax_d2.set_xlabel("X (mm)", fontsize=8.5)
    ax_d2.set_ylabel("Y (mm)", fontsize=8.5)
    ax_d2.grid(True, linestyle="--", alpha=0.3)

    fig_d.subplots_adjust(left=0.08, right=0.97, top=0.88, bottom=0.12, wspace=0.26)
    img_d = _fig_to_pil(fig_d, 960, 720)

    # Assemble 2x2 final showcase PNG
    pw, ph, pad, header_h, cap_h = 960, 720, 24, 84, 34
    W = pad * 3 + pw * 2
    H = header_h + pad * 3 + (ph + cap_h) * 2
    canvas = Image.new("RGB", (W, H), "#ffffff")
    draw = ImageDraw.Draw(canvas)
    f_title = _load_font(29, bold=True)
    f_sub = _load_font(16, bold=False)
    f_cap = _load_font(15, bold=True)

    draw.text((pad, 14), "Snap Circuits M1 Hub & 20° Helical-Dovetail Lock Clutch Audit", fill="#0c2833", font=f_title)
    draw.text(
        (pad, 52),
        "Shared across 3B Replica, Vortex-4 Flight Deck & Coupon  ·  20° Helical Lock Undercut + 38.2° Release Ramp  ·  22 mm M1-Clear Spacing",
        fill="#41606e",
        font=f_sub,
    )
    panels = [
        (pad, header_h + pad, img_a, "A.  Studio 3/4 Macro — 5-Min M1 Fit-Test Coupon (58 × 16.5 mm, 22 mm pitch, − / 0 / +)"),
        (pad * 2 + pw, header_h + pad, img_b, "B.  Extreme Close-Up — Center '0' Hub Looking Into Notch 2 (252°)"),
        (pad, header_h + pad * 2 + ph + cap_h, img_c, "C.  Direct STL Axial Cross-Section at r = 4.20 mm (Flight Orientation UP)"),
        (pad * 2 + pw, header_h + pad * 2 + ph + cap_h, img_d, "D.  Early-Release Altitude Loss vs. 20° Lock & Ø28 mm M1 Housing Clearance"),
    ]
    for x, y, im, cap in panels:
        draw.rectangle([x - 1, y - 1, x + pw, y + cap_h + ph], outline="#d0d8e0", width=2)
        draw.rectangle([x, y, x + pw, y + cap_h], fill="#f0f4f8")
        draw.text((x + 12, y + 8), cap, fill="#163645", font=f_cap)
        canvas.paste(im, (x, y + cap_h))

    out_path = WORK_DIR / "hub_clutch_audit.png"
    canvas.save(out_path, optimize=True)
    print(f"Saved {out_path} ({canvas.size[0]}x{canvas.size[1]})")
    return out_path


def main() -> None:
    prop = verify_mesh(PROP_STL, "Main Propeller Replica")
    coupon = verify_mesh(COUPON_STL, "Hub Fit-Test Coupon")

    # Plan bounding-box assertions for main propeller
    bb_min, bb_max = prop.bounds
    assert -40.05 <= bb_min[0] <= -39.95 and 39.95 <= bb_max[0] <= 40.05, f"X bounds failed: {bb_min[0]}, {bb_max[0]}"
    assert -40.05 <= bb_min[1] <= -39.95 and 39.95 <= bb_max[1] <= 40.05, f"Y bounds failed: {bb_min[1]}, {bb_max[1]}"
    assert abs(bb_min[2] - 0.0) <= 0.01, f"Z_min failed: {bb_min[2]}"
    assert abs(bb_max[2] - 7.50) <= 0.05, f"Z_max failed: {bb_max[2]}"
    print("\nALL MESH BOUNDING-BOX ASSERTIONS PASSED!")

    audit = audit_slices(prop)
    audit_coupon_slices(coupon)
    eng_png = render_engineering_views(prop, coupon, audit)
    ov_png = render_photo_overlays(prop)
    hub_png = render_hub_clutch_audit(prop)

    if ARTIFACT_DIR is not None:
        ARTIFACT_DIR.mkdir(parents=True, exist_ok=True)
        for src in (eng_png, ov_png, hub_png):
            if src is not None:
                dst = ARTIFACT_DIR / src.name
                shutil.copy2(src, dst)
                print(f"Copied {src.name} -> {dst}")


if __name__ == "__main__":
    main()
