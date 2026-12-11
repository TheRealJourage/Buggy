"""Align a 3D scan (STL) of the stock intake flange to the Onshape STEP flange and write viewer data:
section polylines at several depths and per-port wall offsets.

usage: ~/.venvs/cad/bin/python tools/flange_scan.py <scan.stl> <out_dir>
Frame = STEP/Ansaugung.stl: flange face at z = 5, body at z > 5, x along the port row.
"""
import json, os, sys, time
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from scipy.optimize import minimize

REF = "/srv/data/obsidian/vault/Buggy/Ansaugung/Ansaugung.stl"
PORTS = [(65.2, 1.3), (0.0, 0.0), (-65.2, 1.3), (-130.4, 0.0), (-195.6, 1.3), (-260.8, 0.0)]
SECTION_Z = [5.6, 7.0, 9.0, 12.0, 20.0]
PROFILE_Z = [5.2, 5.6, 6.0, 6.5, 7.0, 8.0]
t0 = time.time()


def log(*a):
    print(f"[{time.time() - t0:6.1f}s]", *a, flush=True)


def flange_plane(m):
    """Flange face = largest wide plane: RANSAC per dominant normal direction, only planes with minor extent > 35 mm
    (the long narrow flange edges are excluded)."""
    n, a, C = m.face_normals, m.area_faces, m.triangles_center
    rng = np.random.default_rng(0)
    dirs = []
    for i in rng.choice(len(n), 4000, replace=False):
        if any(abs(n[i] @ d) > 0.9 for d in dirs):
            continue
        if a[np.abs(n @ n[i]) > 0.995].sum() > 500:
            dirs.append(n[i])
    cands = []
    for d in dirs:
        s = np.abs(n @ d) > 0.9
        P, w = C[s], a[s]
        for _ in range(3000):
            i = rng.choice(len(P), 3, replace=False)
            u = np.cross(P[i[1]] - P[i[0]], P[i[2]] - P[i[0]])
            if np.linalg.norm(u) < 1e-6:
                continue
            u /= np.linalg.norm(u)
            if abs(u @ d) < 0.9:
                continue
            inl = np.abs((P - P[i[0]]) @ u) < 0.3
            if w[inl].sum() < 300:
                continue
            if np.median((m.vertices - P[i[0]]) @ u) > 0:
                u = -u
            x = P[inl] - P[inl].mean(0)
            x -= np.outer(x @ u, u)
            minor = np.sqrt(max(np.linalg.eigvalsh(np.cov(x.T))[1], 0)) * 4
            if minor < 35:
                continue
            cands.append((w[inl].sum(), u, P[i[0]], d))
    sc, u, p0, d = max(cands, key=lambda c: c[0])
    s = np.abs(n @ d) > 0.9
    P, w = C[s], a[s]
    inl = np.abs((P - p0) @ u) < 0.4
    Q, ww = P[inl], w[inl]
    cen = (Q * ww[:, None]).sum(0) / ww.sum()
    nz = np.linalg.svd((Q - cen) * np.sqrt(ww[:, None]), full_matrices=False)[2][2]
    if nz @ u < 0:
        nz = -nz
    x = Q - cen
    x -= np.outer(x @ nz, nz)
    ex = np.linalg.eigh(np.cov(x.T))[1][:, 2]
    ex -= nz * (ex @ nz)
    ex /= np.linalg.norm(ex)
    zax = -nz
    R = np.vstack([ex, np.cross(zax, ex), zax])
    rms = np.sqrt(np.average(((Q - cen) @ nz) ** 2, weights=ww))
    return cen, R, float(ww.sum()), float(rms)


def section(mesh, z):
    return trimesh.intersections.mesh_plane(mesh, [0, 0, 1], [0, 0, z])[:, :, :2]


def dense(seg, step=0.3):
    out = [a + np.linspace(0, 1, max(1, int(np.hypot(*(b - a)) / step)) + 1)[:, None] * (b - a) for a, b in seg]
    return np.vstack(out) if out else np.zeros((0, 2))


def align2d(scan, ref):
    """Rigid 2D fit of scan sections (z = 6, 8) onto the STEP sections; mirror and 180° tried."""
    T = np.vstack([dense(section(ref, z)) for z in (6.0, 8.0)])
    tree = cKDTree(T)
    S0 = np.vstack([dense(section(scan, z)) for z in (6.0, 8.0)])[::2]
    best = None
    for mir in (1, -1):
        for rot in (0, 180):
            def tf(p, X):
                th = np.radians(rot + p[0])
                Rm = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
                return (X * [1, mir]) @ Rm.T + p[1:3]
            Sb = tf([0, 0, 0], S0)
            t0_ = (T.min(0) + T.max(0)) / 2 - (Sb.min(0) + Sb.max(0)) / 2
            cands = [np.array([0, t0_[0] + dx, t0_[1] + dy]) for dx in np.arange(-20, 21, 5) for dy in (-6, -3, 0, 3, 6)]
            p = min(cands, key=lambda q: np.mean(np.minimum(tree.query(tf(q, S0))[0], 5)))
            for cap in (5, 2, 1, 0.6):
                p = minimize(lambda q: np.mean(np.minimum(tree.query(tf(q, S0))[0], cap)), p, method="Nelder-Mead",
                             options=dict(xatol=1e-4, fatol=1e-7, maxiter=4000)).x
            d = tree.query(tf(p, S0))[0]
            log("align", mir, rot, p.round(3), "median", round(float(np.median(d)), 3))
            if best is None or np.median(d) < best[0]:
                best = (float(np.median(d)), mir, rot, p, float(np.mean(d < 0.5)))
    return best


def wall(P, c, rmax):
    """Innermost contour around c: per 1° bin the smallest radius (> 8 mm)."""
    q = P - c
    r = np.hypot(*q.T)
    ang = (np.degrees(np.arctan2(q[:, 1], q[:, 0])) % 360).astype(int)
    keep = (r > 8) & (r < rmax)
    out = np.full(360, np.nan)
    np.fmin.at(out, ang[keep], r[keep])
    return out


def main(scan_path, out_dir):
    raw = trimesh.load(scan_path)
    log("scan", len(raw.faces), "faces, extents", raw.extents.round(1))
    cen, R, area, rms = flange_plane(raw)
    log("flange plane area", round(area), "rms", round(rms, 3))
    V = (raw.vertices - cen) @ R.T
    V[:, 2] += 5.0
    scan = trimesh.Trimesh(V, raw.faces, process=False)
    ref = trimesh.load(REF)
    med, mir, rot, p, share = align2d(scan, ref)
    th = np.radians(rot + p[0])
    Rm = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    V[:, 1] *= mir
    V[:, :2] = V[:, :2] @ Rm.T + p[1:3]
    scan = trimesh.Trimesh(V, raw.faces if mir == 1 else raw.faces[:, ::-1], process=False)

    sections = {}
    for z in SECTION_Z:
        sections[str(z)] = {"scan": np.round(section(scan, z), 2).tolist(), "step": np.round(section(ref, z), 2).tolist()}
    log("sections done")

    a = np.radians(np.arange(360) + 0.5)
    ports = []
    ref_sec = dense(section(ref, 5.6), 0.2)
    for k, (cx, cy) in enumerate(PORTS):
        c = np.array([cx, cy])
        rr = wall(ref_sec, c, 24)
        prof = []
        for z in PROFILE_Z:
            rs = wall(dense(section(scan, z), 0.2), c, 30)
            d = rs - rr
            g = ~np.isnan(d) & (np.abs(d) < 3)
            if g.sum() < 60:
                prof.append(dict(z=z, n=int(g.sum())))
                continue
            A = np.c_[np.cos(a[g]), np.sin(a[g]), np.ones(g.sum())]
            dx, dy, grow = np.linalg.lstsq(A, d[g], rcond=None)[0]
            prof.append(dict(z=z, n=int(g.sum()), median=round(float(np.median(d[g])), 2),
                             dx=round(float(dx), 2), dy=round(float(dy), 2), grow=round(float(grow), 2)))
        ports.append(dict(port=k + 1, x=cx, y=cy, profile=prof))
        log("port", k + 1, [(q["z"], q.get("median")) for q in prof])

    levels = {}
    for name, mesh in (("scan", scan), ("step", ref)):
        n, ar, zc = mesh.face_normals, mesh.area_faces, mesh.triangles_center[:, 2]
        s = (np.abs(n[:, 2]) > 0.97) & (zc < 30)
        h, e = np.histogram(zc[s], bins=np.arange(0, 30, 0.5), weights=ar[s])
        levels[name] = [[round(float(e[i]), 1), round(float(h[i]))] for i in np.argsort(h)[-5:][::-1]]
    log("flat levels", levels)

    res = dict(source=os.path.basename(scan_path), extents=raw.extents.round(1).tolist(), plane_rms=round(rms, 3),
               align=dict(mirrored=mir == -1, rot_deg=round(float(rot + p[0]), 3), median_mm=round(med, 3), share_lt_0_5=round(share, 3)),
               sections=sections, ports=ports, flat_levels=levels)
    with open(f"{out_dir}/scan.json.tmp", "w") as f:
        json.dump(res, f)
    os.replace(f"{out_dir}/scan.json.tmp", f"{out_dir}/scan.json")
    log("done")


if __name__ == "__main__":
    main(*sys.argv[1:3])
