"""
Automated mesh integrity, dimensional cross-section audit, and visual photogrammetry
overlay verification for the exported flying propeller replica STL files.
"""

from __future__ import annotations

import math
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from PIL import Image, ImageDraw
import trimesh

WORK_DIR = Path(__file__).resolve().parent
ARTIFACT_DIR = Path(
    "/home/antigravity/.gemini/jetski/brain/v1/default/"
    "jetski_remote_agents_3p_devbox/b601f24a-392f-473a-92d1-8151fb1fb177"
)
PHOTO_DIR = Path("/home/antigravity/upload/1e1c30dd-cfe4-4661-a599-211f9555323a")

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

    # 3. Z = 6.30 mm: 3 lugs + 3 parallel notches
    polys_63 = slice_xy(mesh, 6.30)
    print(f"  Z=6.30 mm (notch zone): {len(polys_63)} lug islands (expected 3)")
    notch_info = []
    if len(polys_63) == 3:
        # Compute each lug's angular span in [0, 360) and wall endpoints
        all_pts = np.vstack(polys_63)
        r_all = np.hypot(all_pts[:, 0], all_pts[:, 1])
        print(
            f"    All lug radii: Bore ID={2*r_all.min():.3f} mm | Hub OD={2*r_all.max():.3f} mm"
        )
        # For each notch centered at theta_k = k*120 + 12 deg, rotate slice points into
        # local frame where notch points along +X and measure vertical gap (y spacing)
        # strictly on the flat parallel walls (excluding curved bore & outer hub arcs!)
        for k in range(3):
            ang = math.radians(k * 120.0 + 12.0)
            ca, sa = math.cos(-ang), math.sin(-ang)
            xr = all_pts[:, 0] * ca - all_pts[:, 1] * sa
            yr = all_pts[:, 0] * sa + all_pts[:, 1] * ca
            rr = np.hypot(xr, yr)
            on_wall = (rr > 3.12) & (rr < 5.30) & (xr > 2.5) & (np.abs(yr) < 1.8)
            mask_pos = on_wall & (yr > 0.5)
            mask_neg = on_wall & (yr < -0.5)
            y_pos = float(np.median(yr[mask_pos])) if np.any(mask_pos) else float("nan")
            y_neg = float(np.median(yr[mask_neg])) if np.any(mask_neg) else float("nan")
            w_meas = y_pos - y_neg
            y_center = 0.5 * (y_pos + y_neg)
            notch_info.append((k * 120.0 + 12.0, w_meas, y_center))
            print(
                f"    Notch {k} (target {k*120+12:5.1f} deg): width={w_meas:.3f} mm "
                f"(center offset={y_center:+.3f} mm, walls y=[{y_neg:.3f}, {y_pos:.3f}], "
                f"pts={int(mask_neg.sum())}/{int(mask_pos.sum())})"
            )
            assert abs(w_meas - 2.85) <= 0.05, f"Notch {k} width {w_meas:.3f} != 2.85 ± 0.05 mm!"

    # 3b. Z = 7.45 mm: flared notch mouth check (0.35 mm x 45 deg top entry bevel)
    polys_745 = slice_xy(mesh, 7.45)
    assert len(polys_745) == 3, f"Z=7.45 mm expected 3 lug islands, got {len(polys_745)}"
    pts_745 = np.vstack(polys_745)
    for k in range(3):
        ang = math.radians(k * 120.0 + 12.0)
        ca, sa = math.cos(-ang), math.sin(-ang)
        xr = pts_745[:, 0] * ca - pts_745[:, 1] * sa
        yr = pts_745[:, 0] * sa + pts_745[:, 1] * ca
        rr = np.hypot(xr, yr)
        # Exclude bore rim chamfer (r_bore_top = 3.10 + 0.25 = 3.35) and outer rim chamfer (5.35 - 0.25 = 5.10)
        on_wall = (rr > 3.55) & (rr < 5.00) & (xr > 2.8) & (np.abs(yr) < 2.2)
        mask_pos = on_wall & (yr > 0.5)
        mask_neg = on_wall & (yr < -0.5)
        y_pos = float(np.median(yr[mask_pos])) if np.any(mask_pos) else float("nan")
        y_neg = float(np.median(yr[mask_neg])) if np.any(mask_neg) else float("nan")
        w_flare = y_pos - y_neg
        print(
            f"    Notch {k} flare @ Z=7.45 mm: mouth width={w_flare:.3f} mm "
            f"(exp ~3.45 mm, must be > 3.30 mm, pts={int(mask_neg.sum())}/{int(mask_pos.sum())})"
        )
        assert w_flare > 3.30, f"Notch {k} flared mouth width {w_flare:.3f} <= 3.30 mm!"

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
    """Verify the 3 hubs on the fit-test coupon match 0.10 / 0.20 / 0.35 mm clearances."""
    print("\n=== Hub Fit-Test Coupon Slice Audit (Z = 6.30 mm) ===")
    polys = slice_xy(coupon, 6.30)
    pts = np.vstack(polys)
    for label, x_off, exp_id, exp_w in [
        ("- (0.10)", -16.0, 6.10, 2.75),
        ("0 (0.20)",   0.0, 6.20, 2.85),
        ("+ (0.35)", +16.0, 6.35, 3.00),
    ]:
        dx = pts[:, 0] - x_off
        dy = pts[:, 1] - 1.6
        r = np.hypot(dx, dy)
        m_hub = r < 6.0
        dxh, dyh, rh = dx[m_hub], dy[m_hub], r[m_hub]
        id_meas = 2.0 * float(rh.min())
        od_meas = 2.0 * float(rh.max())
        # Measure notch 0 at 12 deg
        ang = math.radians(12.0)
        xr = dxh * math.cos(-ang) - dyh * math.sin(-ang)
        yr = dxh * math.sin(-ang) + dyh * math.cos(-ang)
        on_wall = (rh > exp_id / 2.0 + 0.05) & (rh < 5.30) & (xr > 2.4) & (np.abs(yr) < 1.9)
        w_meas = float(np.median(yr[on_wall & (yr > 0.5)]) - np.median(yr[on_wall & (yr < -0.5)]))
        print(
            f"  Hub {label}: Bore ID={id_meas:.3f} (exp {exp_id:.2f}) | "
            f"OD={od_meas:.3f} | Notch W={w_meas:.3f} (exp {exp_w:.2f})"
        )
        assert abs(id_meas - exp_id) <= 0.05
        assert abs(w_meas - exp_w) <= 0.05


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
    ax4.set_title("Zoomed Hub & 3-Notch M1 Interface\nOD=10.7 | ID=6.20 | Notch=2.85×2.40 mm (0.35 flared)")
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
        f"STL Section at Z = 6.30 mm\n"
        f"Meas: OD={audit['hub_od']:.2f} | ID={audit['bore_id']:.2f} mm"
    )
    ax5.set_xlabel("X (mm)")
    ax5.set_ylabel("Y (mm)")

    # Panel 6: Hub Fit-Test Coupon 3D view (high oblique so -, 0, + deboss marks read clearly)
    ax6 = fig.add_subplot(2, 3, 6, projection="3d")
    plot_mesh_shaded(ax6, coupon, elev=56, azim=-86, lim=26.0, center=(0, 0, 2.5), color=(0.35, 0.65, 0.85, 1.0))
    ax6.set_zlim(0, 12.0)
    try:
        ax6.set_box_aspect([1, 1, 0.35])
    except Exception:
        pass
    ax6.text(-16, -9.8, 1.8, "− (0.10)", ha="center", fontsize=8, fontweight="bold")
    ax6.text(0, -9.8, 1.8, "0 (0.20)", ha="center", fontsize=8, fontweight="bold")
    ax6.text(16, -9.8, 1.8, "+ (0.35)", ha="center", fontsize=8, fontweight="bold")
    ax6.set_title("5-Min M1 Hub Fit-Test Coupon\nClearances: − (0.10) | 0 (0.20) | + (0.35 mm)")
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


def render_photo_overlays(prop: trimesh.Trimesh) -> Path:
    feature_segs = extract_feature_edges(prop, angle_deg=14.0)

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

    # Copy renders into artifact directory for visual presentation
    ARTIFACT_DIR.mkdir(parents=True, exist_ok=True)
    for src in (eng_png, ov_png):
        dst = ARTIFACT_DIR / src.name
        shutil.copy2(src, dst)
        print(f"Copied {src.name} -> {dst}")


if __name__ == "__main__":
    main()
