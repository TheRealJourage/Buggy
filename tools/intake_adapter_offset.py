"""Test design (2026-12-04): screw-on 48 mm spigot adapters for the v2-Modular base whose spigot is moved sideways
(+-x, away from the middle between cyl 3/4) by an S-bend in the neck, so a throttle row with a larger pitch than the
base (75.86 mm) fits. Part of the offset may stay in the hose (hose_share).
Base flange interface identical to intake_v2_variants.py (J dims, bolt pattern, bore 38); copied, not imported,
because that module builds the whole part on import.
usage: intake_adapter_offset.py <outdir> [pitch_mm=80] [hose_share_mm=3] [s_len_mm=30]
"""
import sys, os, math, json
import numpy as np
import trimesh
import manifold3d as mf

OUT = sys.argv[1]
PITCH = float(sys.argv[2]) if len(sys.argv) > 2 else 80.0
HOSE = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
S_LEN = float(sys.argv[4]) if len(sys.argv) > 4 else 30.0
os.makedirs(OUT, exist_ok=True)

BASE_PITCH = 379.3 / 5
PORT_MID = -97.8
ENDS = [(PORT_MID + (2.5 - k) * BASE_PITCH, 92.0, 102.0) for k in range(6)]  # base flange faces (y) and axes (x, z); z 82 -> 102 with the 20 mm lead (2026-12-06)
J = dict(fw=62.0, fd=52.0, ft=8.0, bore_r=19.0, bolt=(24.0, 18.0), hole=5.6)
OD, ID, BEAD_OD, FLARE = 48.3, 40.0, 50.3, 1.5
NECK0, SPIGOT_L = 6.0, 22.0          # straight neck before the S-bend, spigot length
NECK_R = OD / 2 + 1.5
SEG = 192


def ycyl(r0, y0, y1, x, z, r1=None):
    c = mf.Manifold.cylinder(y1 - y0, r0, r0 if r1 is None else r1, SEG)
    return c.rotate((-90, 0, 0)).translate((x, y0, z))


def sweep(ys, rs, path, z):
    """closed tube along +y: radius rs (piecewise linear over ys), axis x = path(y) -> (xc, slope); slices y=const are
    ellipses widened by sqrt(1+slope^2) in x so the cross-section perpendicular to the axis stays round.
    One single mesh for neck, S-bend, step, spigot and bead: separately tessellated coaxial cylinders left slivers."""
    yy = np.sort(np.concatenate([np.linspace(ys[0], ys[-1], 90), ys]))
    yy = yy[np.concatenate([[True], np.diff(yy) > 0.05])]      # near-duplicate rings collapse in float32 STL
    ang = np.linspace(0, 2 * math.pi, SEG, endpoint=False)
    rings = []
    for y in yy:
        xc, sl = path(y)
        r = float(np.interp(y, ys, rs))
        rings.append(np.column_stack([xc + r * math.sqrt(1 + sl * sl) * np.cos(ang), np.full(SEG, y), z + r * np.sin(ang)]))
    n = len(rings) - 1
    x0, _ = path(yy[0])
    x1, _ = path(yy[-1])
    v = np.vstack(rings + [[[x0, yy[0], z]], [[x1, yy[-1], z]]])
    i = np.arange(n)[:, None] * SEG
    j = np.arange(SEG)[None, :]
    a, b = (i + j).ravel(), (i + (j + 1) % SEG).ravel()
    f = np.vstack([np.column_stack([a, b + SEG, b]), np.column_stack([a, a + SEG, b + SEG])])
    c0, c1 = len(v) - 2, len(v) - 1
    j = np.arange(SEG)
    f = np.vstack([f, np.column_stack([np.full(SEG, c0), j, (j + 1) % SEG]),
                   np.column_stack([np.full(SEG, c1), n * SEG + (j + 1) % SEG, n * SEG + j])])
    m = trimesh.Trimesh(v, f, process=False)
    if m.volume < 0:
        m.invert()
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def adapter(x, y, z, dx):
    ft = J["ft"]
    y1 = y + ft + NECK0                  # S-bend start
    y2 = y1 + S_LEN                      # S-bend end
    step = NECK_R - OD / 2
    tip = y2 + SPIGOT_L
    b0 = tip - 4.0 - 1.5

    def path(yq):
        t = min(1.0, max(0.0, (yq - y1) / S_LEN))
        sl = dx * math.pi / (2 * S_LEN) * math.sin(math.pi * t) if 0 < t < 1 else 0.0
        return x + dx * (1 - math.cos(math.pi * t)) / 2, sl

    a = mf.Manifold.cube((J["fw"], ft, J["fd"])).translate((x - J["fw"] / 2, y, z - J["fd"] / 2))
    a += sweep([y + ft - 0.5, y2, y2 + step, b0 - 1.5, b0, b0 + 3.0, b0 + 4.5, tip],
               [NECK_R, NECK_R, OD / 2, OD / 2, BEAD_OD / 2, BEAD_OD / 2, OD / 2, OD / 2], path, z)
    rm = (J["bore_r"] + ID / 2) / 2
    v = sweep([y - 1, y + ft, y1, y2, tip - 1.5 * FLARE, tip + 1],
              [J["bore_r"] + 0.05, J["bore_r"] + 0.05, rm, ID / 2, ID / 2, ID / 2 + FLARE * (1 + 1 / 1.5)], path, z)
    bx, bz = J["bolt"]
    for sx in (-1, 1):
        for sz in (-1, 1):
            v += ycyl(J["hole"] / 2, y - 1, y + ft + 1, x + sx * bx, z + sz * bz)
    return a - v, tip


def save(man, path):
    me = man.to_mesh()
    tm = trimesh.Trimesh(vertices=np.asarray(me.vert_properties)[:, :3], faces=np.asarray(me.tri_verts), process=False)
    tm.export(path)
    chk = trimesh.load(path)
    if not chk.is_watertight:
        raise RuntimeError(f"export check failed for {path}")
    return dict(file=os.path.basename(path), cm3=round(tm.volume / 1000, 1), bodies=len(man.decompose()),
                bounds=np.round(tm.bounds, 1).tolist())


info = dict(pitch=PITCH, base_pitch=round(BASE_PITCH, 3), hose_share=HOSE, s_len=S_LEN)
rows, allsix = [], mf.Manifold()
for k, (ex, ey, ez) in enumerate(ENDS):
    pos = 2.5 - k                                  # +x side = cyl 1..3
    need = pos * (PITCH - BASE_PITCH)              # signed lateral offset of the new throttle vs. the base runner
    dx = math.copysign(max(0.0, abs(need) - HOSE), need)
    dx = round(dx, 1)
    part, tip = adapter(ex, ey, ez, dx)
    allsix += part
    slope = math.degrees(math.atan(abs(dx) * math.pi / (2 * S_LEN)))
    rows.append(dict(cyl=k + 1, need=round(need, 2), adapter_dx=dx, hose_dx=round(need - dx, 2), max_slope_deg=round(slope, 1)))
info["rows"] = rows
tag = f"P{PITCH:g}"
info["alle6"] = save(allsix, f"{OUT}/Ansaugung_v2_Adapter_48er_Versatz_{tag}_alle6_Einbaulage.stl")
for dx in sorted({abs(r["adapter_dx"]) for r in rows}):
    one, tip = adapter(0.0, 0.0, 0.0, dx)
    info[f"dx{dx:g}"] = save(one.rotate((90, 0, 0)), f"{OUT}/Ansaugung_v2_Adapter_48er_Versatz{dx:g}_{tag}_1Stueck_Druck.stl")
info["height"] = round(tip, 1)
gaps = []
for k in range(5):
    xa = ENDS[k][0] + rows[k]["adapter_dx"]
    xb = ENDS[k + 1][0] + rows[k + 1]["adapter_dx"]
    gaps.append(round(xa - xb - BEAD_OD, 1))
info["bead_gaps_tip"] = gaps
print(json.dumps(info, indent=1))
json.dump(info, open(f"{OUT}/adapter_offset_{tag}.json", "w"), indent=1)
