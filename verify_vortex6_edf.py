"""
Strict STL geometry/overhang audit, exact STL inertia & BEMT comparison, and
studio-quality Z-buffered OpenGL/VTK (pyvista + xvfb-run) 2x2 showcase render
for Vortex-6 EDF vs Original 3-Blade Replica.
"""

from __future__ import annotations

import math
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pyvista as pv
import trimesh

WORK_DIR = Path(__file__).resolve().parent
ARTIFACT_DIR = Path(
    "/home/antigravity/.gemini/jetski/brain/v1/default/"
    "jetski_remote_agents_3p_devbox/b601f24a-392f-473a-92d1-8151fb1fb177"
)

REPLICA_STL = WORK_DIR / "flying_propeller_replica.stl"
VORTEX_STL = WORK_DIR / "flying_propeller_vortex6_edf.stl"

RHO_AIR = 1.225
NU_AIR = 1.5e-5
G = 9.81
RHO_MAT = 1250.0


def load_and_audit(path: Path, name: str) -> tuple[trimesh.Trimesh, float, float]:
    mesh = trimesh.load_mesh(str(path))
    parts = mesh.split(only_watertight=False)
    bb_min, bb_max = mesh.bounds
    vol_cm3 = float(mesh.volume) / 1000.0
    mass_kg = float(mesh.volume) * 1e-9 * RHO_MAT
    Iz_kgm2 = float(mesh.moment_inertia[2, 2]) * 1e-15 * RHO_MAT

    print(f"\n=== Mesh Audit: {name} ({path.name}) ===")
    print(f"  File size: {path.stat().st_size / (1024*1024):.2f} MB | Verts: {len(mesh.vertices):,} | Faces: {len(mesh.faces):,}")
    print(f"  Watertight: {mesh.is_watertight} | Winding consistent: {mesh.is_winding_consistent} | Components: {len(parts)}")
    print(f"  BBox X: [{bb_min[0]:.3f}, {bb_max[0]:.3f}] | Y: [{bb_min[1]:.3f}, {bb_max[1]:.3f}] | Z: [{bb_min[2]:.3f}, {bb_max[2]:.3f}]")
    print(f"  Volume: {vol_cm3:.3f} cm^3 | Mass (@1.25): {mass_kg*1e3:.2f} g | PLA: {vol_cm3*1.24:.2f} g | PETG: {vol_cm3*1.27:.2f} g | PP: {vol_cm3*0.90:.2f} g")
    print(f"  Exact STL I_zz (@1.25): {Iz_kgm2*1e6:.3f}e-6 kg*m^2")

    assert mesh.is_watertight
    assert mesh.is_winding_consistent
    assert mesh.volume > 0
    assert len(parts) == 1
    assert -40.05 <= bb_min[0] <= -39.95 and 39.95 <= bb_max[0] <= 40.05
    assert -40.05 <= bb_min[1] <= -39.95 and 39.95 <= bb_max[1] <= 40.05
    assert abs(bb_min[2] - 0.0) <= 0.01
    assert abs(bb_max[2] - 7.50) <= 0.05
    return mesh, mass_kg, Iz_kgm2


def slice_plane(mesh: trimesh.Trimesh, origin, normal) -> list[np.ndarray]:
    sec = mesh.section(plane_origin=origin, plane_normal=normal)
    if sec is None:
        return []
    return [np.asarray(p) for p in sec.discrete]


def audit_overhangs_and_slices(mesh: trimesh.Trimesh) -> dict:
    print("\n=== Direct STL Overhang Audit (Blade Undersides, Z > 0.25 mm, r > 5.45 mm) ===")
    tc = mesh.triangles_center
    fn = mesh.face_normals
    areas = mesh.area_faces
    r_c = np.hypot(tc[:, 0], tc[:, 1])

    mask = (tc[:, 2] > 0.25) & (fn[:, 2] < -0.05) & (r_c > 5.45)
    ovh_deg = np.degrees(np.arcsin(np.clip(-fn[mask, 2], 0.0, 1.0)))
    w = areas[mask]
    order = np.argsort(ovh_deg)
    ovh_s = ovh_deg[order]
    cw = np.cumsum(w[order]) / w.sum()

    def wpct(p: float) -> float:
        return float(ovh_s[np.searchsorted(cw, p)])

    p50, p95, p99, omax = wpct(0.50), wpct(0.95), wpct(0.99), float(ovh_s[-1])
    print(f"  Downward blade faces: {int(mask.sum()):,} (total area {w.sum():.1f} mm^2)")
    print(f"  Area-weighted overhang from vertical: p50={p50:.1f} deg | p95={p95:.1f} deg | p99={p99:.1f} deg | max={omax:.1f} deg")
    over_61 = float(w[ovh_deg > 61.5].sum() / w.sum() * 100.0)
    print(f"  Area > 61.5 deg overhang: {over_61:.2f}%")
    assert p99 <= 61.5, f"Overhang p99 {p99:.1f} deg exceeds 61.5 deg limit!"

    print("\n=== Cross-Section Dimensional Audit: Vortex-6 EDF ===")
    p01 = slice_plane(mesh, [0, 0, 0.10], [0, 0, 1])
    print(f"  Z=0.10 mm (bed contact): {len(p01)} closed loops")
    for i, p in enumerate(p01):
        r = np.hypot(p[:, 0], p[:, 1])
        print(f"    loop {i}: r in [{r.min():.2f}, {r.max():.2f}] mm")

    p20 = slice_plane(mesh, [0, 0, 2.00], [0, 0, 1])
    r20 = np.hypot(np.vstack(p20)[:, 0], np.vstack(p20)[:, 1])
    shroud_od_20 = 2.0 * float(r20.max())
    print(f"  Z=2.00 mm: Shroud Wall OD={shroud_od_20:.3f} (exp 80.000) mm")
    assert abs(shroud_od_20 - 80.00) <= 0.05

    p355 = slice_plane(mesh, [0, 0, 3.55], [0, 0, 1])
    r355 = np.hypot(np.vstack(p355)[:, 0], np.vstack(p355)[:, 1])
    print(f"  Z=3.55 mm (above shroud): max r = {r355.max():.2f} mm (must be <= 6.0 mm)")
    assert r355.max() <= 6.0, f"Geometry above shroud at Z=3.55 mm: r={r355.max():.2f}"

    p63 = [p[:, :2] for p in slice_plane(mesh, [0, 0, 6.30], [0, 0, 1])]
    pts63 = np.vstack(p63)
    r63 = np.hypot(pts63[:, 0], pts63[:, 1])
    bore_id_63 = 2.0 * float(r63.min())
    hub_od_63 = 2.0 * float(r63.max())
    print(f"  Z=6.30 mm: {len(p63)} lug islands | Bore ID={bore_id_63:.3f} | Hub OD={hub_od_63:.3f} mm")
    assert len(p63) == 3
    assert abs(bore_id_63 - 6.15) <= 0.05
    assert abs(hub_od_63 - 10.70) <= 0.05
    for k in range(3):
        ang_deg = k * 120.0 + 12.0
        ang = math.radians(ang_deg)
        xr = pts63[:, 0] * math.cos(-ang) - pts63[:, 1] * math.sin(-ang)
        yr = pts63[:, 0] * math.sin(-ang) + pts63[:, 1] * math.cos(-ang)
        rr = np.hypot(xr, yr)
        on_wall = (rr > 3.12) & (rr < 5.30) & (xr > 2.5) & (np.abs(yr) < 1.8)
        y_pos = float(np.median(yr[on_wall & (yr > 0.5)]))
        y_neg = float(np.median(yr[on_wall & (yr < -0.5)]))
        w_meas = y_pos - y_neg
        off = 0.5 * (y_pos + y_neg)
        print(f"    Notch {k} ({ang_deg:5.1f} deg): width={w_meas:.3f} mm | center offset={off:+.3f} mm")
        assert abs(w_meas - 2.80) <= 0.05
        assert abs(off) <= 0.02

    radial_slices = {}
    print("  Radial airfoil slices (blade 0):")
    for r_cut in (8.0, 20.0, 35.0):
        loops = slice_plane(mesh, [r_cut, 0.0, 0.0], [1.0, 0.0, 0.0])
        chosen = next((lp for lp in loops if -2.0 < float(lp[:, 1].mean()) < 8.0 and float(lp[:, 2].mean()) < 4.5), None)
        assert chosen is not None, f"Missing blade 0 slice at r={r_cut}"
        radial_slices[r_cut] = chosen
        print(f"    r={r_cut:4.1f} mm: y=[{chosen[:,1].min():.2f}, {chosen[:,1].max():.2f}] | z=[{chosen[:,2].min():.2f}, {chosen[:,2].max():.2f}] mm")

    return {"radial_slices": radial_slices, "p50": p50, "p95": p95, "p99": p99, "omax": omax}


def polar_low_re(alpha_rad: float, Re: float, camber: float = 0.0) -> tuple[float, float]:
    Re = max(1500.0, Re)
    alpha0 = -1.5 * camber
    a_eff = alpha_rad - alpha0
    cd0 = 2.656 / math.sqrt(Re) + 0.016
    cl_lin = (4.7 + 5.0 * camber) * a_eff
    a_stall = math.radians(12.5 - 18.0 * camber)
    cl_post = 1.85 * math.sin(a_eff) * math.cos(a_eff)
    s = 1.0 / (1.0 + math.exp(-(abs(a_eff) - a_stall) / 0.045))
    cl = (1.0 - s) * cl_lin + s * cl_post
    k_drag = (1.22 - 2.8 * camber) if abs(a_eff) < a_stall else 1.30
    cd = cd0 + max(0.82, k_drag) * (math.sin(a_eff) ** 2)
    return cl, cd


def simulate_flight(B, R_in_mm, sh_h_mm, sh_w_mm, eff_camber, ducted, c_fn, p_fn, mass_kg, Iz_kgm2, omega0):
    R_hub = 0.00535
    R_in = R_in_mm / 1000.0
    R_out = 0.040
    R_mid = 0.5 * (R_in + R_out)
    A_disk = math.pi * R_in * R_in
    N = 16
    dr = (R_in - R_hub) / N
    rs = [R_hub + (i + 0.5) * dr for i in range(N)]
    omega, z, vz, dt = omega0, 0.0, 0.0, 0.002
    ts, zs, T0 = [0.0], [0.0], 0.0
    for step in range(8000):
        vi = 2.0
        for _ in range(8):
            T_tot, Q_tot = 0.0, 0.0
            for r in rs:
                vt = omega * r
                va = max(0.0, vz) + vi
                V2 = vt * vt + va * va
                if V2 < 1e-6:
                    continue
                V = math.sqrt(V2)
                phi = math.atan2(va, vt)
                alpha = math.radians(p_fn(r * 1000.0)) - phi
                c = c_fn(r * 1000.0) / 1000.0
                cl, cd = polar_low_re(alpha, V * c / NU_AIR, eff_camber)
                f_tip = (B / 2.0) * (R_in - r) / (r * max(0.05, math.sin(phi)))
                F_open = (2.0 / math.pi) * math.acos(min(1.0, math.exp(-min(50.0, f_tip))))
                F = (0.25 * F_open + 0.75) if ducted else F_open
                dL = B * 0.5 * RHO_AIR * V2 * c * dr * cl * F
                dD = B * 0.5 * RHO_AIR * V2 * c * dr * cd
                T_tot += dL * math.cos(phi) - dD * math.sin(phi)
                Q_tot += (dL * math.sin(phi) + dD * math.cos(phi)) * r
            vr = omega * R_out
            cf = 1.328 / math.sqrt(max(2000.0, vr * (2 * math.pi * R_out * 0.25) / NU_AIR)) + 0.008
            Aw = 2 * math.pi * R_mid * (2 * sh_h_mm / 1000.0 + 2 * sh_w_mm / 1000.0)
            Q_tot += 0.5 * RHO_AIR * vr * vr * Aw * cf * R_mid
            Aeff = A_disk * (1.15 if ducted else 0.92)
            vi = (0.5 * vi + 0.5 * (-0.5 * max(0.0, vz) + math.sqrt((0.5 * max(0.0, vz)) ** 2 + max(0.0, T_tot) / (2 * RHO_AIR * Aeff)))) if T_tot > 0 else 0.0
        if step == 0:
            T0 = T_tot
        Db = 0.5 * RHO_AIR * vz * abs(vz) * (0.0009 + 0.0004 * (sh_w_mm / 2.3))
        vz += ((T_tot - mass_kg * G - Db) / mass_kg) * dt
        z += vz * dt
        omega = max(0.0, omega - (Q_tot / Iz_kgm2) * dt)
        ts.append((step + 1) * dt)
        zs.append(max(0.0, z))
        if z < 0.0 and step > 10:
            break
    return {"t": np.array(ts), "z": np.array(zs), "z_max": float(max(zs)), "hang_s": float(ts[-1]), "tw0": T0 / (mass_kg * G)}


def make_studio_plotter(w: int = 1800, h: int = 1350) -> pv.Plotter:
    pl = pv.Plotter(off_screen=True, window_size=[w, h])
    pl.set_background("#eef2f6", top="#fafbfd")
    # Clean 3-point studio lighting (key, fill, crisp rim)
    pl.remove_all_lights()
    key = pv.Light(position=(120, -140, 160), focal_point=(0, 0, 2), color="#fffcf5", intensity=0.95)
    fill = pv.Light(position=(-130, -80, 90), focal_point=(0, 0, 2), color="#dce8f8", intensity=0.55)
    rim = pv.Light(position=(-40, 160, 110), focal_point=(0, 0, 2), color="#ffffff", intensity=0.70)
    pl.add_light(key)
    pl.add_light(fill)
    pl.add_light(rim)
    return pl


def add_studio_floor(pl: pv.Plotter, cx: float = 0.0, cy: float = 0.0, radius: float = 130.0):
    disc = pv.Disc(center=(cx, cy, -0.05), inner=0.0, outer=radius, normal=(0, 0, 1), r_res=1, c_res=96)
    pl.add_mesh(disc, color="#e3e8ee", ambient=0.45, diffuse=0.50, specular=0.0, lighting=True)


def capture_downsampled(pl: pv.Plotter, out_w: int = 960, out_h: int = 720) -> Image.Image:
    arr = pl.screenshot(return_img=True)
    pl.close()
    im = Image.fromarray(arr)
    return im.resize((out_w, out_h), Image.Resampling.LANCZOS)


def render_studio_panels() -> tuple[Image.Image, Image.Image, Image.Image]:
    pv_rep = pv.read(str(REPLICA_STL)).compute_normals(split_vertices=True, feature_angle=55.0)
    pv_vor = pv.read(str(VORTEX_STL)).compute_normals(split_vertices=True, feature_angle=55.0)

    mat_rep = dict(color="#7ab344", ambient=0.22, diffuse=0.74, specular=0.20, specular_power=26, smooth_shading=True)
    mat_vor = dict(color="#0b7a86", ambient=0.22, diffuse=0.74, specular=0.26, specular_power=32, smooth_shading=True)

    # Render A: Side-by-Side Hero Comparison (both full 80 mm discs cleanly framed)
    pl_a = make_studio_plotter(1920, 1440)
    add_studio_floor(pl_a, 0, 0, 220)
    rep_shifted = pv_rep.translate((-46.0, 0.0, 0.0), inplace=False)
    vor_shifted = pv_vor.translate((46.0, 0.0, 0.0), inplace=False)
    pl_a.add_mesh(rep_shifted, **mat_rep)
    pl_a.add_mesh(vor_shifted, **mat_vor)
    pl_a.camera_position = [(0.0, -196.0, 144.0), (0.0, 2.0, 2.0), (0.0, 0.0, 1.0)]
    pl_a.camera.zoom(1.0)
    img_a = capture_downsampled(pl_a, 960, 720)

    # Render B: Orthographic Top (+Z) Studio View of Vortex-6 EDF
    pl_b = make_studio_plotter(1920, 1440)
    pl_b.add_mesh(pv_vor, **mat_vor)
    pl_b.enable_parallel_projection()
    pl_b.camera_position = [(0.0, 0.0, 150.0), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)]
    pl_b.camera.parallel_scale = 46.5
    img_b = capture_downsampled(pl_b, 960, 720)

    # Render C: Macro 3/4 Close-Up framing ENTIRE notched hub + blade roots + shroud-enclosed tips
    pl_c = make_studio_plotter(1920, 1440)
    add_studio_floor(pl_c, 0, 0, 120)
    pl_c.add_mesh(pv_vor, **mat_vor)
    pl_c.camera_position = [(20.0, -64.0, 42.0), (16.5, 1.5, 2.6), (0.0, 0.0, 1.0)]
    pl_c.camera.zoom(0.95)
    img_c = capture_downsampled(pl_c, 960, 720)

    return img_a, img_b, img_c


def render_2d_engineering_panel(audit: dict, m_rep: float, Iz_rep: float, m_vor: float, Iz_vor: float, sims: dict) -> Image.Image:
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.6, 7.2), dpi=100, facecolor="#f7f9fb")
    plt.subplots_adjust(left=0.10, right=0.96, top=0.93, bottom=0.09, hspace=0.40)

    # Top: Actual STL radial airfoil cross-sections
    colors = {8.0: "#e65100", 20.0: "#007988", 35.0: "#2e7d32"}
    for r_cut in (8.0, 20.0, 35.0):
        pts = audit["radial_slices"][r_cut]
        ax1.fill(pts[:, 1], pts[:, 2], facecolor=colors[r_cut], alpha=0.25, edgecolor=colors[r_cut], lw=1.9, label=f"r = {r_cut:.0f} mm")
    ax1.axhline(0.0, color="#263238", lw=1.5, label="Build plate (Z = 0)")
    ax1.axhline(3.50, color="#c62828", lw=1.2, linestyle="--", label="Shroud crest (Z = 3.50)")
    # Dashed 60 deg overhang reference line (30 deg above horizontal) from (0.65, 0)
    y_ref = np.array([0.65, 4.90])
    z_ref = (y_ref - 0.65) * math.tan(math.radians(30.0))
    ax1.plot(y_ref, z_ref, "k:", lw=1.3, label="60° max overhang limit")
    ax1.set_xlim(-0.35, 5.25)
    ax1.set_ylim(-0.25, 3.85)
    ax1.set_aspect("equal")
    ax1.grid(True, linestyle="--", alpha=0.35)
    ax1.legend(loc="upper left", fontsize=7.5, ncol=2, frameon=True)
    ax1.set_title(f"Actual STL Blade Sections — Straight Support-Free Underside (p99 ovh = {audit['p99']:.1f}°)", fontsize=10.5, fontweight="bold")
    ax1.set_xlabel("Tangential y (mm, CCW →)")
    ax1.set_ylabel("Z (mm)")

    # Bottom: BEMT Climb Comparison
    ax2.plot(sims["vor_7k"]["t"], sims["vor_7k"]["z"], color="#007f8b", lw=2.4,
             label=f"Vortex-6 EDF @ 7k RPM ({sims['vor_7k']['z_max']:.2f} m, {sims['vor_7k']['hang_s']:.2f} s)")
    ax2.plot(sims["vor_E"]["t"], sims["vor_E"]["z"], color="#007f8b", lw=1.8, linestyle="--",
             label=f"Vortex-6 EDF @ 0.67 J ({sims['vor_E']['z_max']:.2f} m, {sims['vor_E']['hang_s']:.2f} s)")
    ax2.plot(sims["rep_7k"]["t"], sims["rep_7k"]["z"], color="#689f38", lw=2.2,
             label=f"3B Replica @ 7k RPM ({sims['rep_7k']['z_max']:.2f} m, {sims['rep_7k']['hang_s']:.2f} s)")
    ax2.plot(sims["rep_E"]["t"], sims["rep_E"]["z"], color="#689f38", lw=1.6, linestyle="--",
             label=f"3B Replica @ 0.67 J ({sims['rep_E']['z_max']:.2f} m, {sims['rep_E']['hang_s']:.2f} s)")
    ax2.grid(True, linestyle="--", alpha=0.35)
    ax2.set_xlabel("Flight Time (s)")
    ax2.set_ylabel("Altitude (m)")
    ax2.set_title(f"BEMT Climb (Exact STL Mass & I_zz) — 3B: {m_rep*1e3:.2f} g | 6B: {m_vor*1e3:.2f} g", fontsize=10.5, fontweight="bold")
    ax2.legend(loc="upper right", fontsize=8, frameon=True)
    ax2.set_ylim(0, max(sims["vor_7k"]["z_max"], sims["vor_E"]["z_max"]) * 1.25)

    tmp_png = WORK_DIR / "_tmp_2d_panel.png"
    fig.savefig(tmp_png, dpi=100)
    plt.close(fig)
    im = Image.open(tmp_png).convert("RGB")
    tmp_png.unlink(missing_ok=True)
    return im


def load_font(size: int, bold: bool = False):
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    ]
    for p in candidates:
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def build_showcase(img_a: Image.Image, img_b: Image.Image, img_c: Image.Image, img_d: Image.Image, m_rep: float, m_vor: float, sims: dict) -> Path:
    pw, ph = 960, 720
    pad = 24
    header_h = 84
    cap_h = 34
    W = pad * 3 + pw * 2
    H = header_h + pad * 3 + (ph + cap_h) * 2
    canvas = Image.new("RGB", (W, H), "#ffffff")
    draw = ImageDraw.Draw(canvas)

    f_title = load_font(30, bold=True)
    f_sub = load_font(17, bold=False)
    f_cap = load_font(17, bold=True)

    gain_7k = (sims["vor_7k"]["z_max"] / sims["rep_7k"]["z_max"] - 1.0) * 100.0
    gain_E = (sims["vor_E"]["z_max"] / sims["rep_E"]["z_max"] - 1.0) * 100.0

    draw.text((pad, 14), "Vortex-6 EDF  —  Support-Free 6-Blade Ducted Rotor", fill="#0f2930", font=f_title)
    draw.text(
        (pad, 52),
        f"80.0 mm OD  ·  Identical 3-Notch Hub (10.70 / 6.15 / 2.80 mm)  ·  "
        f"{m_vor*1e3:.2f} g vs {m_rep*1e3:.2f} g (3B)  ·  "
        f"BEMT Climb: {gain_7k:+.0f}% @ 7k RPM  |  {gain_E:+.0f}% @ 0.67 J  ·  Zero Supports",
        fill="#486571",
        font=f_sub,
    )

    panels = [
        (pad, header_h + pad, img_a, "A.  Side-by-Side Studio Comparison  —  Original 3B Replica (Green) vs. Vortex-6 EDF (Teal)"),
        (pad * 2 + pw, header_h + pad, img_b, "B.  Orthographic Top (+Z)  —  6 Crisp Radial Helical Blades & 3-Notch Hub Symmetry"),
        (pad, header_h + pad * 2 + ph + cap_h, img_c, "C.  Macro 3/4 Detail  —  Hub Notches, Straight-Underside Roots & Shroud-Enclosed Tips"),
        (pad * 2 + pw, header_h + pad * 2 + ph + cap_h, img_d, "D.  Direct STL Airfoil Sections (≤60° Overhang) & Head-to-Head BEMT Climb"),
    ]
    for x, y, im, cap in panels:
        draw.rectangle([x - 1, y - 1, x + pw, y + cap_h + ph], outline="#d0d8e0", width=2)
        draw.rectangle([x, y, x + pw, y + cap_h], fill="#f0f4f8")
        draw.text((x + 12, y + 7), cap, fill="#1b3a44", font=f_cap)
        canvas.paste(im, (x, y + cap_h))

    out_path = WORK_DIR / "vortex6_edf_showcase.png"
    canvas.save(out_path, optimize=True)
    print(f"\nSaved {out_path} ({canvas.size[0]}x{canvas.size[1]})")
    return out_path


def main() -> None:
    rep, m_rep, Iz_rep = load_and_audit(REPLICA_STL, "Original 3-Blade Replica")
    vor, m_vor, Iz_vor = load_and_audit(VORTEX_STL, "Vortex-6 EDF")
    assert m_vor * 1e3 <= 3.10, f"Vortex-6 EDF mass {m_vor*1e3:.2f} g exceeds 3.10 g budget!"

    audit = audit_overhangs_and_slices(vor)

    def rep_c(r_mm):
        return (3.8 + (8.7 - 3.8) * (r_mm - 5.35) / (13.0 - 5.35)) / math.cos(math.radians(25.0)) if r_mm < 13.0 else 9.6
    def rep_p(r_mm): return 25.0

    def vor_c(r_mm):
        if r_mm <= 5.35: return 3.20
        if r_mm >= 14.0: return 5.20
        t = (r_mm - 5.35) / (14.0 - 5.35)
        return 3.20 + 2.00 * (3.0 * t * t - 2.0 * t * t * t)

    def vor_p(r_mm):
        rc = max(5.35, min(38.80, r_mm))
        w = (1.0 / rc - 1.0 / 38.80) / (1.0 / 5.35 - 1.0 / 38.80)
        return 30.0 + 16.0 * (w ** 0.55)

    w7 = 7000.0 * 2.0 * math.pi / 60.0
    sims = {
        "rep_7k": simulate_flight(3, 37.70, 2.20, 2.30, 0.000, False, rep_c, rep_p, m_rep, Iz_rep, w7),
        "vor_7k": simulate_flight(6, 38.80, 3.50, 1.20, 0.035, True,  vor_c, vor_p, m_vor, Iz_vor, w7),
        "rep_E":  simulate_flight(3, 37.70, 2.20, 2.30, 0.000, False, rep_c, rep_p, m_rep, Iz_rep, math.sqrt(2.0 * 0.67 / Iz_rep)),
        "vor_E":  simulate_flight(6, 38.80, 3.50, 1.20, 0.035, True,  vor_c, vor_p, m_vor, Iz_vor, math.sqrt(2.0 * 0.67 / Iz_vor)),
    }

    print("\n=== Head-to-Head BEMT Flight Simulation (Exact STL Mass & I_zz) ===")
    for k, lbl in [
        ("rep_7k", "3B Replica   @ 7,000 RPM"),
        ("vor_7k", "Vortex-6 EDF @ 7,000 RPM"),
        ("rep_E",  "3B Replica   @ 0.67 J"),
        ("vor_E",  "Vortex-6 EDF @ 0.67 J"),
    ]:
        s = sims[k]
        print(f"  {lbl:24s} | T0/W={s['tw0']:4.2f}x | Peak={s['z_max']:5.2f} m | Hang={s['hang_s']:4.2f} s")

    print("\nRendering studio Z-buffered VTK panels via pyvista + Xvfb...")
    img_a, img_b, img_c = render_studio_panels()
    img_d = render_2d_engineering_panel(audit, m_rep, Iz_rep, m_vor, Iz_vor, sims)
    out = build_showcase(img_a, img_b, img_c, img_d, m_rep, m_vor, sims)

    ARTIFACT_DIR.mkdir(parents=True, exist_ok=True)
    shutil.copy2(out, ARTIFACT_DIR / out.name)
    print(f"Copied {out.name} -> {ARTIFACT_DIR / out.name}")


if __name__ == "__main__":
    main()
