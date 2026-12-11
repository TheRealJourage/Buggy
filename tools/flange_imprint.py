"""Register the two flange-imprint scans (soot side, embossed back side) onto the STEP flange face
and write viewer layers: warped PNGs in flange coordinates, STEP contours and per-port fit results.

usage: ~/.venvs/cad/bin/python tools/flange_imprint.py <scan_soot.jpg> <scan_emboss.jpg> <out_dir>
"""
import json, sys, time
import numpy as np
from scipy import ndimage, signal
from scipy.optimize import minimize, least_squares
from PIL import Image, ImageDraw

Image.MAX_IMAGE_PIXELS = None
STEP = "/srv/data/obsidian/vault/Buggy/Ansaugung/Ansaugung.step"
X0, X1, Y0, Y1 = -330.0, 130.0, -45.0, 50.0     # flange-coordinate window (mm)
PX = 10.0                                         # working resolution (px/mm)
OUT_PX = 16.0                                     # layer resolution (px/mm)
# strips on the A4 scan in mm (u from left, v from top); paper edges are excluded on purpose
STRIPS = {"soot": {"a": (13.0, 93.0), "b": (105.0, 196.0)},
          "emboss": {"a": (15.0, 95.0), "b": (115.0, 200.0)}}
HALF_X = {"right": (-125.0, 140.0), "left": (-340.0, -95.0)}
PORTS = [(65.2, 1.3, 13, 14), (0.0, 0.0, 3, 4), (-65.2, 1.3, 5, 6),
         (-130.4, 0.0, 7, 8), (-195.6, 1.3, 11, 12), (-260.8, 0.0, 9, 10)]   # x, y, inner wire, outer wire
PINS = [(33.95, 1.35), (-226.55, 1.35)]           # dowel holes, from the z=20 faces in the STEP
t0 = time.time()


def log(*a):
    print(f"[{time.time() - t0:6.1f}s]", *a, flush=True)


def step_wires():
    from build123d import import_step
    src = import_step(STEP)
    wires = []
    for f in src.faces():
        bb = f.bounding_box()
        if abs(bb.max.Z - 5) < 0.01 and abs(bb.min.Z - 5) < 0.01:
            for w in f.wires():
                wires.append([(p.X, p.Y) for p in (w.position_at(t / 400) for t in range(401))])
    return wires


def closeness(wires, px):
    W, H = int((X1 - X0) * px), int((Y1 - Y0) * px)
    im = Image.new("L", (W, H), 0)
    d = ImageDraw.Draw(im)
    for w in wires:
        d.line([((x - X0) * px, (Y1 - y) * px) for x, y in w], fill=255, width=1)
    dt = ndimage.distance_transform_edt(~(np.asarray(im) > 0)) / px
    return dt, np.exp(-(dt / 1.0) ** 2 / 2)


def load_gray(path, factor):
    im = Image.open(path)
    dpi = im.info.get("dpi", (1200, 1200))[0]
    small = im.resize((im.width // factor, im.height // factor), Image.BOX)
    return np.asarray(small).astype(np.float32), dpi / 25.4 / factor


def soot_ink(rgb):
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    ink = np.clip((200 - rgb.mean(2)) / 120, 0, 1)
    ink[(r - np.maximum(g, b)) > 40] = 0                 # red marker line between the strips
    return ink


def emboss_ink(rgb, pxmm):
    g = rgb.mean(2)
    hp = ndimage.gaussian_filter(g - ndimage.gaussian_filter(g, 25 * pxmm / 11.81), 1.5 * pxmm / 11.81)
    s0 = np.median(np.abs(hp)) * 1.4826
    ink = np.clip((-hp - 3.5 * s0) / (3 * s0), 0, 1)
    lab, n = ndimage.label(ink > 0.2)
    size = ndimage.sum(np.ones_like(ink), lab, range(1, n + 1))
    ink[np.isin(lab, np.nonzero(size < 25 * (pxmm / 10) ** 2)[0] + 1)] = 0
    return np.minimum(ink, 0.6), hp, s0


def to_px(ink, pxmm):
    return ndimage.zoom(ink, PX / pxmm, order=1)


def strip_points(ink10, u_mm):
    u0, u1 = int(u_mm[0] * PX), int(u_mm[1] * PX)
    sub = ink10[200:2800, u0:u1]
    vv, uu = np.nonzero(sub > 0.2)
    return np.c_[(uu + u0) / PX, (vv + 200) / PX], sub[vv, uu]


def rot(th):
    t = np.radians(th)
    return np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])


def coarse_pose(P, w, C, px, xlim):
    """Best rotation/mirror/translation by FFT correlation; returns affine (A, t): flange = A @ scan + t."""
    xs = np.arange(C.shape[1]) / px + X0
    Cm = C * ((xs > xlim[0]) & (xs < xlim[1]))[None, :]
    c = P.mean(0)
    best = None
    for mir in (0, 1):
        M = np.diag([-1.0, 1.0]) if mir else np.eye(2)
        for th0 in (90, 270):
            for th in np.arange(th0 - 3, th0 + 3.01, 0.25):
                R = rot(th) @ M
                Q = (P - c) @ R.T
                mn = Q.min(0)
                cols = np.round((Q[:, 0] - mn[0]) * px).astype(int)
                rows = np.round((Q[:, 1] - mn[1]) * px).astype(int)
                K = np.zeros((rows.max() + 1, cols.max() + 1))
                np.add.at(K, (rows, cols), w)
                corr = signal.fftconvolve(Cm, K[::-1, ::-1], mode="full")
                ri, ci = np.unravel_index(np.argmax(corr), corr.shape)
                s = corr[ri, ci] / w.sum()
                if best is None or s > best[0]:
                    # image row grows with -y: row_T = (Q1 - mn1)*px + ri - (Kh-1); x = col_T/px + X0; y = Y1 - row_T/px
                    ox = (ci - (K.shape[1] - 1)) / px + X0 - mn[0]
                    oy = Y1 - ((ri - (K.shape[0] - 1)) / px - mn[1])
                    A = np.diag([1.0, -1.0]) @ R
                    t = np.array([ox, oy]) - A @ c
                    best = (s, A, t, th, mir)
    return best


def refine(P, w, A, t, DT):
    """Rigid refine (small rotation + shift) on the chamfer distance."""
    keep = w > 0.35
    Q0 = P[keep] @ A.T + t
    wk = w[keep]
    c0 = Q0.mean(0)

    def apply(p, Q):
        return (Q - c0) @ rot(p[0]).T + c0 + p[1:]

    def cost(p):
        Q = apply(p, Q0)
        d = ndimage.map_coordinates(DT, [(Y1 - Q[:, 1]) * PX, (Q[:, 0] - X0) * PX], order=1, mode="nearest")
        return np.sum(wk * np.minimum(d, 1.5)) / wk.sum()

    r = minimize(cost, [0, 0, 0], method="Nelder-Mead", options=dict(xatol=1e-4, fatol=1e-7, maxiter=3000))
    R2 = rot(r.x[0])
    return R2 @ A, R2 @ (t - c0) + c0 + r.x[1:], cost([0, 0, 0]), r.fun


def segdist(P, poly):
    a, b = poly[:-1], poly[1:]
    ab = b - a
    L = (ab ** 2).sum(1) + 1e-12
    best = np.full(len(P), 1e9)
    for i in range(len(a)):
        tt = np.clip(((P - a[i]) @ ab[i]) / L[i], 0, 1)
        best = np.minimum(best, np.hypot(*(P - (a[i] + tt[:, None] * ab[i])).T))
    return best


def fit_port(Q, w, inner, outer):
    """Single imprint line per port: fit shift + uniform outward offset of the STEP port edge."""
    c = inner.mean(0)
    near = np.minimum(segdist(Q, inner), segdist(Q, outer)) < 2.0
    P, ww = Q[near], w[near]
    if len(P) < 30:
        return None
    wx, hy = np.ptp(inner[:, 0]), np.ptp(inner[:, 1])

    def res(p):
        dx, dy, g = p
        pp = (inner - c) * [1 + 2 * g / wx, 1 + 2 * g / hy] + c + [dx, dy]
        return np.sqrt(ww) * np.minimum(segdist(P, pp), 2.0)

    r = least_squares(res, [0, 0, 1.0], loss="soft_l1", f_scale=0.5)
    rms = float(np.sqrt(np.mean((r.fun / np.sqrt(ww)) ** 2)))
    return dict(dx=round(float(r.x[0]), 2), dy=round(float(r.x[1]), 2), grow=round(float(r.x[2]), 2),
                rms=round(rms, 2), n=int(len(P)), w=round(float(wx), 1), h=round(float(hy), 1))


def fit_pin(Q, hx, hy):
    sel = np.hypot(Q[:, 0] - hx, Q[:, 1] - hy) < 7
    P = Q[sel]
    if len(P) < 20:
        return None
    r = least_squares(lambda p: np.hypot(P[:, 0] - p[0], P[:, 1] - p[1]) - p[2], [hx, hy, 3])
    return dict(x=round(float(r.x[0]), 2), y=round(float(r.x[1]), 2), r=round(float(r.x[2]), 2), n=int(len(P)))


def warp_layer(img, pxmm, poses, u_ranges):
    """Sample img (scan raster, pxmm px/mm) into the flange window at OUT_PX for every strip pose."""
    W, H = int((X1 - X0) * OUT_PX), int((Y1 - Y0) * OUT_PX)
    out = np.zeros((H, W), np.float32)
    yy, xx = np.mgrid[0:H, 0:W]
    q = np.stack([xx / OUT_PX + X0, Y1 - yy / OUT_PX], -1).reshape(-1, 2)
    for (A, t), (u0, u1) in zip(poses, u_ranges):
        s = (q - t) @ np.linalg.inv(A).T                 # scan mm (u, v)
        ok = (s[:, 0] >= u0) & (s[:, 0] <= u1) & (s[:, 1] > 12) & (s[:, 1] < 285)
        vals = ndimage.map_coordinates(img, [s[ok, 1] * pxmm, s[ok, 0] * pxmm], order=1, mode="constant")
        flat = out.reshape(-1)
        flat[ok] = np.maximum(flat[ok], vals)
    return out


def save_rgba(alpha, rgb, path):
    a = (np.clip(alpha, 0, 1) * 255).astype(np.uint8)
    im = np.zeros(alpha.shape + (4,), np.uint8)
    im[..., :3] = rgb
    im[..., 3] = a
    Image.fromarray(im, "RGBA").save(path, optimize=True)


def main(soot_path, emboss_path, out_dir):
    wires = step_wires()
    log("STEP wires", len(wires))
    pin_circles = [[(hx + 2.75 * np.cos(a), hy + 2.75 * np.sin(a)) for a in np.linspace(0, 2 * np.pi, 73)] for hx, hy in PINS]
    port_ids = {i for p in PORTS for i in p[2:]}
    DT, _ = closeness(wires, PX)
    DT_ref, _ = closeness([w for i, w in enumerate(wires) if i in port_ids] + pin_circles, PX)   # fine fit on ports + dowels only
    _, C2 = closeness(wires, 2.0)
    _, C5 = closeness(wires, 5.0)
    result = {"window": [X0, X1, Y0, Y1], "px_per_mm": OUT_PX, "sides": {}}
    for side, path in (("soot", soot_path), ("emboss", emboss_path)):
        rgb, pxmm = load_gray(path, 2 if side == "soot" else 4)
        if side == "soot":
            ink = soot_ink(rgb)
            layer_src = ink
        else:
            ink, hp, s0 = emboss_ink(rgb, pxmm)
            layer_src = np.clip(ink / 0.6, 0, 1)              # cleaned edge map (paper grain and specks removed)
        ink10 = to_px(ink, pxmm)
        log(side, "ink ready", ink.shape)
        poses, u_ranges, info = [], [], {}
        pts = {key: strip_points(ink10, u) for key, u in STRIPS[side].items()}
        cands = {(key, half): coarse_pose(*pts[key], C5, 5.0, xlim) for key in pts for half, xlim in HALF_X.items()}
        # the two strips cover different halves: pick the assignment with the higher summed score
        a_right = cands[("a", "right")][0] + cands[("b", "left")][0]
        a_left = cands[("a", "left")][0] + cands[("b", "right")][0]
        halves = {"a": "right", "b": "left"} if a_right >= a_left else {"a": "left", "b": "right"}
        for key, u in STRIPS[side].items():
            P, w = pts[key]
            half = halves[key]
            s, A, t, th, mir = cands[(key, half)]
            A, t, c_before, c_after = refine(P, w, A, t, DT_ref)
            Q = P @ A.T + t
            inl = ndimage.map_coordinates(DT, [(Y1 - Q[:, 1]) * PX, (Q[:, 0] - X0) * PX], order=1, mode="nearest") < 0.5
            info[key] = dict(half=half, rot_deg=float(th), mirrored=bool(mir), score=round(float(s), 3),
                             chamfer_mm=round(float(c_after), 3), inlier_share=round(float(np.sum(w * inl) / w.sum()), 3),
                             scale=round(float(np.sqrt(abs(np.linalg.det(A)))), 4))
            log(side, key, info[key])
            poses.append((A, t))
            u_ranges.append(u)
            info[key]["_Q"], info[key]["_w"] = Q, w
        ports, pins = [], []
        for n, (cx, cy, wi, wo) in enumerate(PORTS):
            key = [k for k in info if (info[k]["half"] == "right") == (cx > -100)][0]
            Q, w = info[key]["_Q"], info[key]["_w"]
            r = fit_port(Q, w, np.array(wires[wi]), np.array(wires[wo]))
            ports.append(dict(port=n + 1, x=cx, y=cy, **(r or {})))
            log(side, "port", n + 1, r)
        for hx, hy in PINS:
            key = [k for k in info if (info[k]["half"] == "right") == (hx > -100)][0]
            r = fit_pin(info[key]["_Q"], hx, hy)
            pins.append(dict(step_x=hx, step_y=hy, step_r=2.75, **(r or {})))
            log(side, "pin", hx, r)
        for k in info:
            info[k].pop("_Q"), info[k].pop("_w")
        layer = warp_layer(layer_src, pxmm, poses, u_ranges)
        save_rgba(layer, (40, 20, 10) if side == "soot" else (0, 70, 200), f"{out_dir}/{side}.png")
        log(side, "layer written")
        result["sides"][side] = dict(strips=info, ports=ports, pins=pins,
                                     poses=[dict(A=A.round(6).tolist(), t=t.round(4).tolist()) for A, t in poses])
    result["wires"] = [[[round(x, 2), round(y, 2)] for x, y in w] for w in wires]
    with open(f"{out_dir}/fit.json.tmp", "w") as f:
        json.dump(result, f)
    import os
    os.replace(f"{out_dir}/fit.json.tmp", f"{out_dir}/fit.json")
    log("done")


if __name__ == "__main__":
    main(*sys.argv[1:4])
