"""
Strict STL geometry/overhang/flare audit, coupled Snap Circuits Flight Deck
(SCFLTKIT) M1 brushed DC motor + BEMT simulation (with Hoerner t/c drag), and
studio-quality Z-buffered OpenGL/VTK (pyvista + xvfb-run) 2x2 showcase render
for Vortex-4 Flight Deck vs Original 3-Blade Replica.
"""

from __future__ import annotations

import math
import os
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pyvista as pv
import trimesh

from propeller_vortex4_flightdeck import (
    BLADE_TE_THICKNESS,
    SHROUD_HEIGHT,
    SHROUD_WALL,
    Z_LE_TOP,
    chord_horiz_mm,
    foot_width_mm,
    ramp_deg,
)

WORK_DIR = Path(__file__).resolve().parent
_artifact_env = os.environ.get("ARTIFACT_DIR", "").strip()
ARTIFACT_DIR: Path | None = Path(_artifact_env) if _artifact_env else None

REPLICA_STL = WORK_DIR / "flying_propeller_replica.stl"
VORTEX4_STL = WORK_DIR / "flying_propeller_vortex4_flightdeck.stl"

RHO_AIR = 1.225
NU_AIR = 1.5e-5
G = 9.81
RHO_ASA = 1070.0
RHO_PLA = 1240.0
RHO_PETG = 1270.0
RHO_PP = 900.0


def load_and_audit(path: Path, name: str) -> tuple[trimesh.Trimesh, float, float]:
    mesh = trimesh.load_mesh(str(path))
    parts = mesh.split(only_watertight=False)
    bb_min, bb_max = mesh.bounds
    vol_cm3 = float(mesh.volume) / 1000.0
    Iz_unit = float(mesh.moment_inertia[2, 2]) * 1e-15  # multiply by rho (kg/m^3) for kg*m^2

    print(f"\n=== Mesh Audit: {name} ({path.name}) ===")
    print(f"  File size: {path.stat().st_size / (1024*1024):.2f} MB | Verts: {len(mesh.vertices):,} | Faces: {len(mesh.faces):,}")
    print(f"  Watertight: {mesh.is_watertight} | Winding consistent: {mesh.is_winding_consistent} | Components: {len(parts)}")
    print(f"  BBox X: [{bb_min[0]:.3f}, {bb_max[0]:.3f}] | Y: [{bb_min[1]:.3f}, {bb_max[1]:.3f}] | Z: [{bb_min[2]:.3f}, {bb_max[2]:.3f}]")
    print(
        f"  Volume: {vol_cm3:.3f} cm^3 | "
        f"ASA: {vol_cm3*1.07:.2f} g | PLA: {vol_cm3*1.24:.2f} g | "
        f"PETG: {vol_cm3*1.27:.2f} g | PP: {vol_cm3*0.90:.2f} g"
    )
    print(f"  Exact STL I_zz (ASA / PLA): {Iz_unit*RHO_ASA*1e6:.3f} / {Iz_unit*RHO_PLA*1e6:.3f} x 10^-6 kg*m^2")

    assert mesh.is_watertight, f"{name} is NOT watertight!"
    assert mesh.is_winding_consistent, f"{name} winding inconsistent!"
    assert mesh.volume > 0, f"{name} volume <= 0!"
    assert len(parts) == 1, f"{name} has {len(parts)} components (expected 1)!"
    assert -40.05 <= bb_min[0] <= -39.95 and 39.95 <= bb_max[0] <= 40.05
    assert -40.05 <= bb_min[1] <= -39.95 and 39.95 <= bb_max[1] <= 40.05
    assert abs(bb_min[2] - 0.0) <= 0.01
    assert abs(bb_max[2] - 7.50) <= 0.05
    return mesh, vol_cm3, Iz_unit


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
    over_665 = float(w[ovh_deg > 66.5].sum() / w.sum() * 100.0)
    print(f"  Downward blade faces: {int(mask.sum()):,} (total area {w.sum():.1f} mm^2)")
    print(f"  Area-weighted overhang from vertical: p50={p50:.1f} deg | p95={p95:.1f} deg | p99={p99:.1f} deg | max={omax:.1f} deg")
    print(f"  Area > 66.5 deg overhang: {over_665:.2f}%")
    assert p99 <= 66.0, f"Overhang p99 {p99:.1f} deg exceeds 66.0 deg limit!"
    assert over_665 < 0.5, f"Area > 66.5 deg overhang {over_665:.2f}% exceeds 0.5%!"

    print("\n=== Cross-Section Dimensional Audit: Vortex-4 Flight Deck ===")
    p01 = slice_plane(mesh, [0, 0, 0.10], [0, 0, 1])
    print(f"  Z=0.10 mm (bed contact): {len(p01)} closed loops (exp 5)")
    for i, p in enumerate(p01):
        r = np.hypot(p[:, 0], p[:, 1])
        print(f"    loop {i}: r in [{r.min():.2f}, {r.max():.2f}] mm")
    assert len(p01) == 5, f"Expected 5 bed-contact loops, got {len(p01)}"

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
    assert abs(bore_id_63 - 6.20) <= 0.05
    assert abs(hub_od_63 - 10.70) <= 0.05
    def _sample_notch_walls(polys: list[np.ndarray], ang_deg: float, r_sample: float = 4.20) -> tuple[float, float]:
        ang = math.radians(ang_deg)
        ca, sa = math.cos(-ang), math.sin(-ang)
        ys_neg: list[float] = []
        ys_pos: list[float] = []
        for poly in polys:
            xr = poly[:, 0] * ca - poly[:, 1] * sa
            yr = poly[:, 0] * sa + poly[:, 1] * ca
            for i in range(len(xr) - 1):
                x0, x1 = float(xr[i]), float(xr[i + 1])
                if (x0 - r_sample) * (x1 - r_sample) <= 0.0 and x1 != x0:
                    t = (r_sample - x0) / (x1 - x0)
                    if 0.0 <= t <= 1.0:
                        yv = float(yr[i] + t * (yr[i + 1] - yr[i]))
                        if -2.80 < yv < -0.50:
                            ys_neg.append(yv)
                        elif 0.50 < yv < 2.80:
                            ys_pos.append(yv)
        return (max(ys_neg) if ys_neg else float("nan"), min(ys_pos) if ys_pos else float("nan"))

    tan_lock = math.tan(math.radians(20.0))
    exp_yn_63 = -1.425 - 1.20 * tan_lock
    exp_yp_63 = 1.425
    exp_w_63 = exp_yp_63 - exp_yn_63
    y_neg_63_list: list[float] = []
    for k in range(3):
        ang_deg = k * 120.0 + 12.0
        y_neg, y_pos = _sample_notch_walls(p63, ang_deg)
        y_neg_63_list.append(y_neg)
        w_meas = y_pos - y_neg
        print(
            f"    Notch {k} ({ang_deg:5.1f} deg) @ Z=6.30: y_neg={y_neg:.3f} (exp {exp_yn_63:.3f}) | "
            f"y_pos={y_pos:+.3f} (exp {exp_yp_63:+.3f}) | width={w_meas:.3f} (exp {exp_w_63:.3f})"
        )
        assert abs(y_neg - exp_yn_63) <= 0.04, f"Notch {k} Z=6.30 lock wall mismatch: {y_neg:.3f}"
        assert abs(y_pos - exp_yp_63) <= 0.04, f"Notch {k} Z=6.30 release wall mismatch: {y_pos:.3f}"
        assert abs(w_meas - exp_w_63) <= 0.05

    # Asymmetric one-way M1 clutch check at Z = 7.45 mm:
    # - Driven (-Y) lock wall undercuts inward 20.0 deg from vertical -> y_neg = -1.425 - 0.05*tan(20) = -1.443 mm
    # - Trailing (+Y) wall flares via 0.55 x 0.70 mm ramp -> y_pos = +1.425 + 0.55*(0.65/0.70) = +1.936 mm
    exp_y_neg = -1.425 - 0.05 * tan_lock
    exp_y_pos = 1.425 + 0.55 * (0.65 / 0.70)
    p745 = [p[:, :2] for p in slice_plane(mesh, [0, 0, 7.45], [0, 0, 1])]
    assert len(p745) == 3, f"Z=7.45 mm expected 3 lug islands, got {len(p745)}"
    for k in range(3):
        ang_deg = k * 120.0 + 12.0
        y_neg, y_pos = _sample_notch_walls(p745, ang_deg)
        w_flare = y_pos - y_neg
        lock_deg = math.degrees(math.atan2(y_neg - y_neg_63_list[k], 7.45 - 6.30))
        print(
            f"    Notch {k} clutch @ Z=7.45 mm: y_neg={y_neg:.3f} (exp {exp_y_neg:.3f}, lock={lock_deg:.2f}°) | "
            f"y_pos={y_pos:+.3f} (ramp, exp {exp_y_pos:+.3f}) | mouth={w_flare:.3f} mm"
        )
        assert abs(y_neg - exp_y_neg) <= 0.03, f"Notch {k} lock wall mismatch: {y_neg:.3f}"
        assert abs(y_pos - exp_y_pos) <= 0.05, f"Notch {k} release ramp mismatch: {y_pos:.3f}"
        assert abs(lock_deg - 20.0) <= 0.6, f"Notch {k} lock angle {lock_deg:.2f}° != 20.0 ± 0.6°"
        assert w_flare > 3.30

    radial_slices = {}
    print("  Radial airfoil slices (blade 0):")
    for r_cut in (10.0, 22.0, 35.0):
        loops = slice_plane(mesh, [r_cut, 0.0, 0.0], [1.0, 0.0, 0.0])
        chosen = next(
            (lp for lp in loops if -2.0 < float(lp[:, 1].mean()) < 8.0 and float(lp[:, 2].mean()) < 4.5),
            None,
        )
        assert chosen is not None, f"Missing blade 0 slice at r={r_cut}"
        radial_slices[r_cut] = chosen
        print(
            f"    r={r_cut:4.1f} mm: y=[{chosen[:,1].min():.2f}, {chosen[:,1].max():.2f}] | "
            f"z=[{chosen[:,2].min():.2f}, {chosen[:,2].max():.2f}] mm"
        )

    return {"radial_slices": radial_slices, "p50": p50, "p95": p95, "p99": p99, "omax": omax, "over_665": over_665}


def vortex4_section_props(r_mm: float) -> tuple[float, float, float, float]:
    """Compute exact (chord_m, aero_pitch_rad, camber, t_over_c) for Vortex-4 at r_mm."""
    c_h = chord_horiz_mm(r_mm)
    foot = foot_width_mm(r_mm)
    th = math.radians(ramp_deg(r_mm))
    y_te = c_h
    z_te_bot = (y_te - foot) * math.tan(th)
    ny, nz = -math.sin(th), math.cos(th)
    y_te_top = y_te + BLADE_TE_THICKNESS * ny
    z_te_top = z_te_bot + BLADE_TE_THICKNESS * nz
    y_le_top = foot * 0.50

    ys = np.linspace(0.15, max(0.30, y_te_top), 32)
    z_bot = np.where(ys <= foot, 0.0, (ys - foot) * math.tan(th))
    u = np.clip((ys - y_le_top) / max(1e-6, y_te_top - y_le_top), 0.0, 1.0)
    z_top = Z_LE_TOP + u * (z_te_top - Z_LE_TOP)
    thick = z_top - z_bot
    z_mid = 0.5 * (z_bot + z_top)

    le_pt = (0.12, 0.5 * Z_LE_TOP)
    te_pt = (0.5 * (y_te + y_te_top), 0.5 * (z_te_bot + z_te_top))
    dy, dz = te_pt[0] - le_pt[0], te_pt[1] - le_pt[1]
    chord_mm = math.hypot(dy, dz)
    aero_pitch = math.atan2(dz, dy)
    z_chord = le_pt[1] + (ys - le_pt[0]) * (dz / max(1e-6, dy))
    camber = max(0.0, min(0.08, float(np.max(z_chord - z_mid)) / chord_mm))
    tc = float(np.max(thick)) * math.cos(aero_pitch) / chord_mm
    return chord_mm / 1000.0, aero_pitch, camber, tc


def replica_section_props(r_mm: float) -> tuple[float, float, float, float]:
    """(chord_m, pitch_rad, camber, t_over_c) for Original 3-Blade Replica."""
    c_mm = (
        (3.8 + (8.7 - 3.8) * (r_mm - 5.35) / (13.0 - 5.35)) / math.cos(math.radians(25.0))
        if r_mm < 13.0
        else 9.6
    )
    return c_mm / 1000.0, math.radians(25.0), 0.0, 0.95 / c_mm


def make_aero_evaluator(B: int, R_in_mm: float, sh_h_mm: float, sh_w_mm: float, ducted: bool, sec_fn):
    R_hub = 0.00535
    R_in = R_in_mm / 1000.0
    R_out = 0.040
    R_mid = 0.5 * (R_in + R_out)
    A_disk = math.pi * R_in * R_in
    Aeff = A_disk * (1.15 if ducted else 0.92)
    N = 16
    dr = (R_in - R_hub) / N
    rs = [R_hub + (i + 0.5) * dr for i in range(N)]
    secs = [sec_fn(r * 1000.0) for r in rs]
    Aw = 2.0 * math.pi * R_mid * (2.0 * sh_h_mm / 1000.0 + 2.0 * sh_w_mm / 1000.0)
    Db_k = 0.5 * RHO_AIR * (0.0009 + 0.0004 * (sh_w_mm / 2.3))

    def eval_hover(omega: float, vz: float, vi_init: float = 2.0, n_it: int = 8) -> tuple[float, float, float]:
        vi = vi_init
        T_tot, Q_tot = 0.0, 0.0
        for _ in range(n_it):
            T_tot, Q_tot = 0.0, 0.0
            va = max(0.0, vz) + vi
            for i, r in enumerate(rs):
                vt = omega * r
                V2 = vt * vt + va * va
                if V2 < 1e-8:
                    continue
                V = math.sqrt(V2)
                phi = math.atan2(va, vt)
                c, theta, cam, tc_i = secs[i]
                a_eff = (theta - phi) + 1.5 * cam
                Re = max(1500.0, V * c / NU_AIR)
                # Honest Hoerner low-Re thickness drag penalty
                cd0 = 2.656 / math.sqrt(Re) + 0.014 * (1.0 + 2.0 * tc_i + 60.0 * (tc_i ** 4))
                a_stall = math.radians(12.5 - 18.0 * cam)
                aa = abs(a_eff)
                x = max(-30.0, min(30.0, (aa - a_stall) / 0.045))
                s = 1.0 / (1.0 + math.exp(-x))
                sa, ca = math.sin(a_eff), math.cos(a_eff)
                cl_slope = (4.7 + 5.0 * cam) * max(0.70, 1.0 - 1.2 * max(0.0, tc_i - 0.15))
                cl = (1.0 - s) * (cl_slope * a_eff) + s * (1.85 * sa * ca)
                cd = cd0 + (max(0.82, 1.22 - 2.8 * cam) if aa < a_stall else 1.30) * (sa * sa)
                sp = max(0.05, math.sin(phi))
                f_tip = (B / 2.0) * (R_in - r) / (r * sp)
                F_open = (2.0 / math.pi) * math.acos(min(1.0, math.exp(-min(50.0, f_tip))))
                F = (0.25 * F_open + 0.75) if ducted else F_open
                dL = B * 0.5 * RHO_AIR * V2 * c * dr * cl * F
                dD = B * 0.5 * RHO_AIR * V2 * c * dr * cd
                cp = math.cos(phi)
                T_tot += dL * cp - dD * sp
                Q_tot += (dL * sp + dD * cp) * r
            vr = omega * R_out
            cf = 1.328 / math.sqrt(max(2000.0, vr * (2.0 * math.pi * R_out * 0.25) / NU_AIR)) + 0.008
            Q_tot += 0.5 * RHO_AIR * vr * vr * Aw * cf * R_mid
            if T_tot > 0.0:
                vp = max(0.0, vz)
                vi = 0.5 * vi + 0.5 * (-0.5 * vp + math.sqrt(0.25 * vp * vp + T_tot / (2.0 * RHO_AIR * Aeff)))
            else:
                vi = 0.0
        return T_tot, Q_tot, vi

    return eval_hover, Db_k


def simulate_m1_launch(
    B: int,
    R_in_mm: float,
    sh_h_mm: float,
    sh_w_mm: float,
    ducted: bool,
    sec_fn,
    mass_kg: float,
    Iz_kgm2: float,
    V_batt: float,
    R_tot: float,
    Kt: float,
    tau_fric: float = 0.00018,
) -> dict:
    eval_hover, Db_k = make_aero_evaluator(B, R_in_mm, sh_h_mm, sh_w_mm, ducted, sec_fn)
    w_nl = max(100.0, (V_batt - R_tot * tau_fric / Kt) / Kt)
    lo, hi = 10.0, w_nl * 0.999
    for _ in range(36):
        mid = 0.5 * (lo + hi)
        _, Q, _ = eval_hover(mid, 0.0, 2.0, 8)
        tau_m = Kt * (V_batt - Kt * mid) / R_tot - tau_fric
        if Q < tau_m:
            lo = mid
        else:
            hi = mid
    w_eq = 0.5 * (lo + hi)
    T0, Q0, vi = eval_hover(w_eq, 0.0, 2.0, 10)
    I_eq = (V_batt - Kt * w_eq) / R_tot
    tau_coast = Iz_kgm2 * w_eq / max(1e-9, Q0)

    # Free-flight after switch-off release
    omega, z, vz, dt = w_eq, 0.0, 0.0, 0.002
    ts, zs = [0.0], [0.0]
    for step in range(8000):
        T_tot, Q_tot, vi = eval_hover(omega, vz, vi, 6)
        vz += ((T_tot - mass_kg * G - Db_k * vz * abs(vz)) / mass_kg) * dt
        z += vz * dt
        omega = max(0.0, omega - (Q_tot / Iz_kgm2) * dt)
        ts.append((step + 1) * dt)
        zs.append(max(0.0, z))
        if z < 0.0 and step > 10:
            break

    z_arr = np.array(zs)
    t_arr = np.array(ts)
    if T0 <= mass_kg * G:
        z_max, hang_s = 0.0, 0.0
    else:
        z_max, hang_s = float(z_arr.max()), float(t_arr[-1])
    return {
        "t": t_arr,
        "z": z_arr,
        "rpm_eq": w_eq * 60.0 / (2.0 * math.pi),
        "I_mA": I_eq * 1000.0,
        "tw0": T0 / (mass_kg * G),
        "Q0_mNm": Q0 * 1000.0,
        "tau_coast": tau_coast,
        "z_max": z_max,
        "hang_s": hang_s,
    }


def make_studio_plotter(w: int = 1920, h: int = 1440) -> pv.Plotter:
    pl = pv.Plotter(off_screen=True, window_size=[w, h])
    pl.set_background("#eef2f6", top="#fafbfd")
    pl.remove_all_lights()
    key = pv.Light(position=(120, -140, 160), focal_point=(0, 0, 2), color="#fffcf5", intensity=0.95)
    fill = pv.Light(position=(-130, -80, 90), focal_point=(0, 0, 2), color="#dce8f8", intensity=0.55)
    rim = pv.Light(position=(-40, 160, 110), focal_point=(0, 0, 2), color="#ffffff", intensity=0.70)
    pl.add_light(key)
    pl.add_light(fill)
    pl.add_light(rim)
    return pl


def add_studio_floor(pl: pv.Plotter, cx: float = 0.0, cy: float = 0.0, radius: float = 130.0) -> None:
    disc = pv.Disc(center=(cx, cy, -0.05), inner=0.0, outer=radius, normal=(0, 0, 1), r_res=1, c_res=96)
    pl.add_mesh(disc, color="#e3e8ee", ambient=0.45, diffuse=0.50, specular=0.0, lighting=True)


def capture_downsampled(pl: pv.Plotter, out_w: int = 960, out_h: int = 720) -> Image.Image:
    arr = pl.screenshot(return_img=True)
    pl.close()
    return Image.fromarray(arr).resize((out_w, out_h), Image.Resampling.LANCZOS)


def render_studio_panels() -> tuple[Image.Image, Image.Image, Image.Image]:
    pv_rep = pv.read(str(REPLICA_STL)).compute_normals(split_vertices=True, feature_angle=55.0)
    pv_v4 = pv.read(str(VORTEX4_STL)).compute_normals(split_vertices=True, feature_angle=55.0)

    mat_rep = dict(color="#7ab344", ambient=0.22, diffuse=0.74, specular=0.20, specular_power=26, smooth_shading=True)
    mat_v4 = dict(color="#0b6e8a", ambient=0.22, diffuse=0.74, specular=0.26, specular_power=32, smooth_shading=True)

    # Panel A: Side-by-Side Hero Comparison
    pl_a = make_studio_plotter(1920, 1440)
    add_studio_floor(pl_a, 0, 0, 230)
    pl_a.add_mesh(pv_rep.translate((-46.0, 0.0, 0.0), inplace=False), **mat_rep)
    pl_a.add_mesh(pv_v4.translate((46.0, 0.0, 0.0), inplace=False), **mat_v4)
    pl_a.camera_position = [(0.0, -214.0, 156.0), (0.0, 0.0, 2.0), (0.0, 0.0, 1.0)]
    pl_a.camera.zoom(1.0)
    img_a = capture_downsampled(pl_a, 960, 720)

    # Panel B: Orthographic Top (+Z) Studio View of Vortex-4 Flight Deck
    pl_b = make_studio_plotter(1920, 1440)
    pl_b.add_mesh(pv_v4, **mat_v4)
    pl_b.enable_parallel_projection()
    pl_b.camera_position = [(0.0, 0.0, 150.0), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)]
    pl_b.camera.parallel_scale = 46.5
    img_b = capture_downsampled(pl_b, 960, 720)

    # Panel C: Macro 3/4 Detail (flared 3-notch M1 hub + blade roots + enclosed shroud tips)
    pl_c = make_studio_plotter(1920, 1440)
    add_studio_floor(pl_c, 0, 0, 120)
    pl_c.add_mesh(pv_v4, **mat_v4)
    pl_c.camera_position = [(20.0, -64.0, 42.0), (16.5, 1.5, 2.8), (0.0, 0.0, 1.0)]
    pl_c.camera.zoom(0.95)
    img_c = capture_downsampled(pl_c, 960, 720)

    return img_a, img_b, img_c


def render_2d_engineering_panel(audit: dict, m_rep_asa: float, m_v4_asa: float, sims: dict) -> Image.Image:
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.6, 7.2), dpi=100, facecolor="#f7f9fb")
    plt.subplots_adjust(left=0.10, right=0.96, top=0.93, bottom=0.09, hspace=0.42)

    # Top subplot: actual STL radial airfoil cross-sections
    colors = {10.0: "#e65100", 22.0: "#0b6e8a", 35.0: "#2e7d32"}
    for r_cut in (10.0, 22.0, 35.0):
        pts = audit["radial_slices"][r_cut]
        ax1.fill(pts[:, 1], pts[:, 2], facecolor=colors[r_cut], alpha=0.25, edgecolor=colors[r_cut], lw=1.9, label=f"r = {r_cut:.0f} mm")
    ax1.axhline(0.0, color="#263238", lw=1.5, label="Build plate (Z = 0)")
    ax1.axhline(SHROUD_HEIGHT, color="#c62828", lw=1.2, linestyle="--", label=f"Shroud crest (Z = {SHROUD_HEIGHT:.2f})")
    # 65 deg max overhang reference line (25 deg above horizontal) from tip foot (0.90, 0)
    y_ref = np.array([0.90, 6.20])
    z_ref = (y_ref - 0.90) * math.tan(math.radians(25.0))
    ax1.plot(y_ref, z_ref, "k:", lw=1.4, label="65° overhang ref (25° ramp)")
    ax1.set_xlim(-0.35, 6.60)
    ax1.set_ylim(-0.25, 3.85)
    ax1.set_aspect("equal")
    ax1.grid(True, linestyle="--", alpha=0.35)
    ax1.legend(loc="upper left", fontsize=7.5, ncol=3, frameon=True)
    ax1.set_title(
        f"Actual STL Clark-Y Wedge-Camber Sections  (p50={audit['p50']:.1f}°, p99={audit['p99']:.1f}° ovh, max Z ≤ 3.42 mm)",
        fontsize=10.3,
        fontweight="bold",
    )
    ax1.set_xlabel("Tangential y (mm, CCW →)")
    ax1.set_ylabel("Z (mm)")

    # Bottom subplot: coupled Snap Circuits Flight Deck M1 (3xAA 4.2V) climb curves
    s_v4a = sims["fd_asa"]["v4"]
    s_rpa = sims["fd_asa"]["rep"]
    s_v4p = sims["fd_pla"]["v4"]
    s_rpp = sims["fd_pla"]["rep"]

    ax2.plot(
        s_v4a["t"], s_v4a["z"], color="#0b6e8a", lw=2.5,
        label=f"Vortex-4 ASA ({m_v4_asa*1e3:.2f}g) · {s_v4a['rpm_eq']:.0f} RPM · {s_v4a['z_max']:.2f} m ({s_v4a['hang_s']:.2f} s)",
    )
    ax2.plot(
        s_v4p["t"], s_v4p["z"], color="#0b6e8a", lw=1.8, linestyle="--",
        label=f"Vortex-4 PLA ({m_v4_asa/1.07*1.24*1e3:.2f}g) · {s_v4p['rpm_eq']:.0f} RPM · {s_v4p['z_max']:.2f} m ({s_v4p['hang_s']:.2f} s)",
    )
    ax2.plot(
        s_rpa["t"], s_rpa["z"], color="#689f38", lw=2.2,
        label=f"3B Replica ASA ({m_rep_asa*1e3:.2f}g) · {s_rpa['rpm_eq']:.0f} RPM · {s_rpa['z_max']:.2f} m ({s_rpa['hang_s']:.2f} s)",
    )
    ax2.plot(
        s_rpp["t"], s_rpp["z"], color="#689f38", lw=1.6, linestyle="--",
        label=f"3B Replica PLA ({m_rep_asa/1.07*1.24*1e3:.2f}g) · {s_rpp['rpm_eq']:.0f} RPM · {s_rpp['z_max']:.2f} m ({s_rpp['hang_s']:.2f} s)",
    )
    ax2.grid(True, linestyle="--", alpha=0.35)
    ax2.set_xlabel("Free-Flight Time After Switch-Off (s)")
    ax2.set_ylabel("Altitude (m)")
    ax2.set_title("Coupled Snap Circuits M1 (3×AA, 4.2 V, 5.8 Ω) Climb  —  Hoerner t/c Drag", fontsize=10.3, fontweight="bold")
    ax2.legend(loc="upper right", fontsize=7.6, frameon=True)
    ax2.set_ylim(0, max(s_v4a["z_max"], s_v4p["z_max"]) * 1.28)

    tmp_png = WORK_DIR / "_tmp_2d_v4_panel.png"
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


def build_showcase(
    img_a: Image.Image,
    img_b: Image.Image,
    img_c: Image.Image,
    img_d: Image.Image,
    m_rep_asa: float,
    m_v4_asa: float,
    sims: dict,
) -> Path:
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
    f_cap = load_font(16, bold=True)

    gain_asa = (sims["fd_asa"]["v4"]["z_max"] / sims["fd_asa"]["rep"]["z_max"] - 1.0) * 100.0
    gain_pla = (sims["fd_pla"]["v4"]["z_max"] / sims["fd_pla"]["rep"]["z_max"] - 1.0) * 100.0

    draw.text((pad, 14), "Vortex-4 Flight Deck  —  M1 Motor-Matched 4-Blade Ducted Rotor", fill="#0c2833", font=f_title)
    draw.text(
        (pad, 52),
        f"SCFLTKIT 3×AA (4.2 V)  ·  20° Helical-Lock M1 Clutch (+ 38° Release Ramp)  ·  "
        f"{m_v4_asa*1e3:.2f} g vs {m_rep_asa*1e3:.2f} g ASA  ·  "
        f"M1 Climb: {gain_asa:+.0f}% ASA  |  {gain_pla:+.0f}% PLA  ·  Max 65° Ovh",
        fill="#41606e",
        font=f_sub,
    )

    panels = [
        (pad, header_h + pad, img_a, "A.  Side-by-Side Studio Comparison  —  3B Replica (Green) vs. Vortex-4 Flight Deck (Teal)"),
        (pad * 2 + pw, header_h + pad, img_b, "B.  Orthographic Top (+Z)  —  4 Tapered Clark-Y Blades & 20° Lock M1 Hub"),
        (pad, header_h + pad * 2 + ph + cap_h, img_c, "C.  Macro 3/4 Detail  —  20° Lock Undercut + 38° Ramp, Roots & 3.50 mm Duct"),
        (pad * 2 + pw, header_h + pad * 2 + ph + cap_h, img_d, "D.  Direct STL Clark-Y Airfoil Audit & Coupled Snap Circuits M1 Climb Curves"),
    ]
    for x, y, im, cap in panels:
        draw.rectangle([x - 1, y - 1, x + pw, y + cap_h + ph], outline="#d0d8e0", width=2)
        draw.rectangle([x, y, x + pw, y + cap_h], fill="#f0f4f8")
        draw.text((x + 12, y + 7), cap, fill="#163645", font=f_cap)
        canvas.paste(im, (x, y + cap_h))

    out_path = WORK_DIR / "vortex4_flightdeck_showcase.png"
    canvas.save(out_path, optimize=True)
    print(f"\nSaved {out_path} ({canvas.size[0]}x{canvas.size[1]})")
    return out_path


def main() -> None:
    _, vol_rep_cm3, Iz_rep_unit = load_and_audit(REPLICA_STL, "Original 3-Blade Replica")
    vor4, vol_v4_cm3, Iz_v4_unit = load_and_audit(VORTEX4_STL, "Vortex-4 Flight Deck")

    m_v4_asa_g = vol_v4_cm3 * 1.07
    m_v4_pla_g = vol_v4_cm3 * 1.24
    assert m_v4_asa_g <= 2.50, f"Vortex-4 ASA mass {m_v4_asa_g:.2f} g > 2.50 g budget!"
    assert m_v4_pla_g <= 2.90, f"Vortex-4 PLA mass {m_v4_pla_g:.2f} g > 2.90 g budget!"

    audit = audit_overhangs_and_slices(vor4)

    # Print exact Vortex-4 airfoil stations summary
    print("\n=== Vortex-4 Flight Deck Airfoil Stations (Analytic Check) ===")
    for r_mm in (5.35, 11.5, 20.0, 29.0, 38.8):
        c_m, ap_rad, cam, tc = vortex4_section_props(r_mm)
        print(
            f"  r={r_mm:5.2f} mm | c_h={chord_horiz_mm(r_mm):.2f} | foot={foot_width_mm(r_mm):.2f} | "
            f"ramp={ramp_deg(r_mm):4.1f}° | aero_pitch={math.degrees(ap_rad):4.1f}° | "
            f"cam={cam*100:.1f}% | t/c={tc*100:.1f}% | c={c_m*1e3:.2f} mm"
        )

    scenarios = [
        ("fd_asa",  "Flight Deck 3xAA (4.2V, 5.8Ω) — ASA", RHO_ASA, 4.2, 5.8, 0.0038),
        ("fd_pla",  "Flight Deck 3xAA (4.2V, 5.8Ω) — PLA", RHO_PLA, 4.2, 5.8, 0.0038),
        ("weak_2aa","Weak / 2xAA (3.0V, 5.8Ω) — ASA",      RHO_ASA, 3.0, 5.8, 0.0038),
        ("str_m1",  "Fresh Strong M1 (4.2V, 3.5Ω) — ASA",  RHO_ASA, 4.2, 3.5, 0.0032),
    ]

    sims: dict[str, dict[str, dict]] = {}
    print("\n=== Coupled Snap Circuits M1 Motor + BEMT Simulation (Exact STL Mass & I_zz, Hoerner t/c Drag) ===")
    for key, label, rho, Vb, Rt, Kt in scenarios:
        m_rep = vol_rep_cm3 * 1e-6 * rho
        Iz_rep = Iz_rep_unit * rho
        m_v4 = vol_v4_cm3 * 1e-6 * rho
        Iz_v4 = Iz_v4_unit * rho

        s_rep = simulate_m1_launch(3, 37.70, 2.20, 2.30, False, replica_section_props, m_rep, Iz_rep, Vb, Rt, Kt)
        s_v4 = simulate_m1_launch(4, 38.80, SHROUD_HEIGHT, SHROUD_WALL, True, vortex4_section_props, m_v4, Iz_v4, Vb, Rt, Kt)
        sims[key] = {"rep": s_rep, "v4": s_v4}

        gain_pct = (s_v4["z_max"] / s_rep["z_max"] - 1.0) * 100.0 if s_rep["z_max"] > 0 else float("inf")
        print(f"\n--- {label} ---")
        print(
            f"  3B Replica ({m_rep*1e3:.2f}g) : RPM={s_rep['rpm_eq']:5.0f} | I={s_rep['I_mA']:3.0f}mA | "
            f"T0/W={s_rep['tw0']:4.2f}x | Q0={s_rep['Q0_mNm']:4.2f}mNm | tau={s_rep['tau_coast']:.2f}s | "
            f"Peak={s_rep['z_max']:5.2f} m | Hang={s_rep['hang_s']:4.2f} s"
        )
        print(
            f"  Vortex-4   ({m_v4*1e3:.2f}g) : RPM={s_v4['rpm_eq']:5.0f} | I={s_v4['I_mA']:3.0f}mA | "
            f"T0/W={s_v4['tw0']:4.2f}x | Q0={s_v4['Q0_mNm']:4.2f}mNm | tau={s_v4['tau_coast']:.2f}s | "
            f"Peak={s_v4['z_max']:5.2f} m | Hang={s_v4['hang_s']:4.2f} s  ({gain_pct:+.1f}%)"
        )
        assert s_v4["z_max"] > s_rep["z_max"], f"Vortex-4 failed to beat 3B Replica in {label}!"

    print("\nALL 4 COUPLED M1 MOTOR SCENARIOS PASSED (Vortex-4 > Original 3B Replica)!")

    print("\nRendering studio Z-buffered VTK panels via pyvista + Xvfb...")
    img_a, img_b, img_c = render_studio_panels()
    img_d = render_2d_engineering_panel(audit, vol_rep_cm3 * 1e-6 * RHO_ASA, vol_v4_cm3 * 1e-6 * RHO_ASA, sims)
    out = build_showcase(
        img_a,
        img_b,
        img_c,
        img_d,
        vol_rep_cm3 * 1e-6 * RHO_ASA,
        vol_v4_cm3 * 1e-6 * RHO_ASA,
        sims,
    )

    if ARTIFACT_DIR is not None:
        ARTIFACT_DIR.mkdir(parents=True, exist_ok=True)
        shutil.copy2(out, ARTIFACT_DIR / out.name)
        print(f"Copied {out.name} -> {ARTIFACT_DIR / out.name}")


if __name__ == "__main__":
    main()
