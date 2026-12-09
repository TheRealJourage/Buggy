"""Test coupons for PAHT-CF / PA-CF material trials (luggage-scale tests).

Usage: ~/.venvs/cad/bin/python tools/pacf_test_coupons.py <out_dir>

All parts are exported in print orientation (bed = z 0).
"""
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold

DENSITY = 1.06  # g/cm3, Bambu PAHT-CF TDS V3.0
SEG = 96


def to_trimesh(m: Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=True)


def circle(r, cx=0.0, cy=0.0, n=SEG):
    return CrossSection.circle(r, n).translate((cx, cy))


def teardrop(r, cx, cy, n=SEG):
    """Hole profile whose tip points to +y (prints without support when +y is up)."""
    tip = r / math.cos(math.radians(45))
    tri = CrossSection([[(-r * math.cos(math.radians(45)), r * math.sin(math.radians(45))),
                         (r * math.cos(math.radians(45)), r * math.sin(math.radians(45))),
                         (0.0, tip)]])
    return (circle(r, n=n) + tri).translate((cx, cy))


def width_profile(x, gauge_len, trans_len, w_gauge, w_end):
    a = abs(x) - gauge_len / 2
    if a <= 0:
        return w_gauge
    if a >= trans_len:
        return w_end
    t = a / trans_len
    return w_gauge + (w_end - w_gauge) * (1 - math.cos(math.pi * t)) / 2


def dogbone_outline(gauge_len, trans_len, end_len, w_gauge, w_end, n=200):
    half = gauge_len / 2 + trans_len + end_len
    xs = np.linspace(-half, half, n)
    top = [(x, width_profile(x, gauge_len, trans_len, w_gauge, w_end) / 2) for x in xs]
    bot = [(x, -y) for x, y in reversed(top)]
    return CrossSection([list(reversed(top + bot))]), half


def tensile_bar(orientation):
    """Dogbone with pull eyes. Width and thickness vary independently (intersection of two extrusions)."""
    gauge_len, trans_len, end_len = 30.0, 32.0, 28.0
    if orientation == "xy":
        w_g, w_e, t_g, t_e = 2.0, 28.0, 2.0, 5.0
    else:
        w_g, w_e, t_g, t_e = 3.0, 28.0, 3.0, 10.0
    plan, half = dogbone_outline(gauge_len, trans_len, end_len, w_g, w_e)
    eye_x = half - 14.0
    if orientation == "xy":
        plan = plan - circle(5.25, eye_x) - circle(5.25, -eye_x)
    else:
        # z version stands on its -x end, so the teardrop tips must point to +x
        plan = plan - teardrop(5.25, 0, eye_x).rotate(-90) - teardrop(5.25, 0, -eye_x).rotate(-90)
    body = Manifold.extrude(plan, t_e)  # plan in xy, thickness along z (0..t_e)

    xs = np.linspace(-half, half, 200)
    if orientation == "xy":
        # flat bottom, top surface steps down to the gauge
        side = [(x, width_profile(x, gauge_len, trans_len, t_g, t_e)) for x in xs]
        prof = CrossSection([list(reversed([(xs[0], 0.0)] + side + [(xs[-1], 0.0)]))])
    else:
        side = [(x, t_e / 2 + width_profile(x, gauge_len, trans_len, t_g, t_e) / 2) for x in xs]
        low = [(x, t_e / 2 - width_profile(x, gauge_len, trans_len, t_g, t_e) / 2) for x in reversed(xs)]
        prof = CrossSection([list(reversed(side + low))])
    # profile in xz: extrude along z, rotate so it spans y
    thick = Manifold.extrude(prof, 2 * w_e).rotate((90, 0, 0)).translate((0, w_e, 0))
    part = body ^ thick
    if orientation == "z":
        part = part.rotate((0, -90, 0))
    return part


def cantilever(root_r, orientation):
    """Bending bar clamped by its block in a vise; pull at the eye, lever 50 mm from the root.
    Bar 6 mm deep (bending direction) x 10 mm wide."""
    h, b, lever = 6.0, 10.0, 50.0
    block = CrossSection.square((25.0, 22.0)).translate((-25.0, -11.0))
    bar = CrossSection.square((lever, h)).translate((0.0, -h / 2))
    lug = circle(7.0, lever, 0.0)
    prof = block + bar + lug
    if root_r > 0:
        r = root_r
        fillet = CrossSection.square((r, h + 2 * r)).translate((0.0, -h / 2 - r))
        fillet = fillet - circle(r, r, h / 2 + r) - circle(r, r, -h / 2 - r)
        prof = prof + fillet
    prof = prof - teardrop(2.6, 0, lever).rotate(-90)
    part = Manifold.extrude(prof, b)
    if orientation == "z":
        # stand on the block: bar axis (+x) becomes +z, bending stays in a horizontal plane
        part = part.rotate((0, -90, 0))
    return part


def cup(wall):
    inner = 38.0
    h, floor = 40.0, 3.0
    outer = Manifold.cylinder(h, inner / 2 + wall, inner / 2 + wall, SEG * 2)
    hole = Manifold.cylinder(h, inner / 2, inner / 2, SEG * 2).translate((0, 0, floor))
    return outer - hole


def insert_block():
    """10 mm plate like the intake end plate, two holes for M5 heat-set inserts (6.4 as in the part)
    and one 5.5 through hole for a bolted creep test."""
    plate = Manifold.cube((60.0, 22.0, 10.0)).translate((-30.0, -11.0, 0.0))
    for x, d in ((-18.0, 6.4), (0.0, 6.4), (18.0, 5.5)):
        plate = plate - Manifold.cylinder(10.0, d / 2, d / 2, SEG).translate((x, 0, 0))
    return plate


def place_on_bed(m: Manifold) -> Manifold:
    lo = m.bounding_box()[:3]
    return m.translate((-lo[0], -lo[1], -lo[2]))


def main(out: Path):
    out.mkdir(parents=True, exist_ok=True)
    parts = {
        "Zug_XY_liegend_Querschnitt2x2": tensile_bar("xy"),
        "Zug_Z_stehend_Querschnitt3x3": tensile_bar("z"),
        "Biege_XY_hochkant_R0.5": cantilever(0.5, "xy"),
        "Biege_XY_hochkant_R4": cantilever(4.0, "xy"),
        "Biege_Z_stehend_R0.5": cantilever(0.5, "z"),
        "Biege_Z_stehend_R4": cantilever(4.0, "z"),
        "Becher_Wand6.8": cup(6.8),
        "Becher_Wand3": cup(3.0),
        "Gewindeeinsatz_Platte10": insert_block(),
    }
    total = 0.0
    for name, m in parts.items():
        m = place_on_bed(m)
        tm = to_trimesh(m)
        if not tm.is_watertight:
            raise SystemExit(f"{name}: mesh not watertight")
        path = out / f"PAHT-CF_Test_{name}.stl"
        tm.export(path)
        reloaded = trimesh.load(path, process=True)
        if not reloaded.is_watertight:
            raise SystemExit(f"{name}: exported STL not watertight")
        vol = m.volume() / 1000.0
        total += vol
        ext = tm.extents
        print(f"{name:32s} {ext[0]:6.1f} x {ext[1]:6.1f} x {ext[2]:6.1f} mm  {vol:6.2f} cm3  {vol * DENSITY:6.1f} g")
    print(f"{'total (1 each, solid)':32s} {total:6.2f} cm3  {total * DENSITY:6.1f} g")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
