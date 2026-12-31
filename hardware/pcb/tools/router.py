#!/usr/bin/env python3
"""Small autorouter for this board. Usage: router.py <geometry.json> <routes.json>
Wide tracks are used wherever they fit, and narrow down only next to small pads. Needs numpy, scipy, pillow, numba."""
import os, sys, json, heapq, time
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import distance_transform_edt as edt
from numba import njit
SEED = int(sys.argv[3]) if len(sys.argv) > 3 else 0; rng = np.random.default_rng(SEED)
G = json.load(open(sys.argv[1])); S = 10; W, H = 84, 58; NX, NY = W * S + 1, H * S + 1; CLR = float(os.environ.get("CLR", .33)); NL = 3; PW = 1
def via(n): return (1.4, .8) if width(n) >= 1.4 else (.7, .35)   # one fat via carries about 3 A
WIDTH = {"BAT+": 3.0, "BAT_FUSED": 2.5, "VCOM": 2.5, "VBAT": 2.2, "6V_LEFT": 2.0, "6V_RIGHT": 2.0, "SW1": 1.8, "SW2": 1.8, "SW3": 1.8, "+5V": 1.4, "BRAIN_5V": .8, "HEAD_5V": .8, "USB_5V": .5, "+3V3": .5, "GND": .8, "BAT_MID": .6, "BAT_MID_F": .6, "BUS": .3}
def key(n): return n.rsplit("/", 1)[-1]
pads = [p for p in G["pads"] if p["net"] and not p["net"].startswith("unconnected")]; allp = G["pads"]
J1P = next(p["net"] for p in pads if p["ref"] == "J1" and p["num"] == "2"); WIDTH[key(J1P)] = 3.0
def width(n): return WIDTH.get(key(n), .3)
def raster(poly, img=None):
    im = Image.new("1", (NX, NY)); ImageDraw.Draw(im).polygon([(round(x * S), round(y * S)) for x, y in poly], fill=1, outline=1); return np.array(im)
def disc(x, y, r):
    im = Image.new("1", (NX, NY)); ImageDraw.Draw(im).ellipse([(x - r) * S, (y - r) * S, (x + r) * S, (y + r) * S], fill=1); return np.array(im)
names = sorted({p["net"] for p in pads}); ID = {n: i + 1 for i, n in enumerate(names)}
own = np.zeros((NL, NY, NX), np.int16)          # copper owner: 0 free, -1 blocked for all, n = net
out = ~raster([(10.1, .25), (73.9, .25), (83.75, 10.1), (83.75, 47.9), (73.9, 57.75), (10.1, 57.75), (.25, 47.9), (.25, 10.1)]); own[:, out] = -1
hole = np.zeros((NY, NX), bool)
for h in G["holes"]:
    m = disc(h["x"], h["y"], 2.6 if h["ref"].startswith("H") else h["drill"] / 2 + .05); own[:, m] = -1; hole |= m
for p in allp:
    i = ID.get(p["net"], -1); p["cells"] = {}
    for l, poly in p["polys"].items(): m = raster(poly); own[int(l)][m] = i; p["cells"][int(l)] = m
    if p["drill"]: hole |= disc(p["x"], p["y"], p["drill"] / 2)
@njit(cache=True)
def search(cost, viacost, src, dst, foreign):
    # Dijkstra on two layers; returns the path as flat indexes
    L, Y, X = cost.shape; N = L * Y * X; dist = np.full(N, np.inf, np.float32); prev = np.full(N, -1, np.int32); hq = [(np.float32(0), np.int64(0))]; hq.pop()
    fc = cost.ravel(); fv = viacost.ravel(); fd = dst.ravel(); fs = src.ravel()
    for i in range(N):
        if fs[i]: dist[i] = 0; hq.append((np.float32(0), np.int64(i)))
    heapq.heapify(hq)
    while len(hq):
        d, i = heapq.heappop(hq)
        if d > dist[i]: continue
        if fd[i]:
            out = [i]
            while prev[i] >= 0: i = prev[i]; out.append(i)
            return out
        l = i // (Y * X); r = i % (Y * X); y = r // X; x = r % X
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy == 0 and dx == 0: continue
                a, b = y + dy, x + dx
                if a < 0 or b < 0 or a >= Y or b >= X: continue
                j = i + dy * X + dx; c = fc[j]
                if c == np.inf: continue
                e = np.float32(d + c * (1.41421 if dx and dy else 1.0))
                if e < dist[j]: dist[j] = e; prev[j] = i; heapq.heappush(hq, (e, np.int64(j)))
        if fv[r] != np.inf:
            for k in range(L):
                j = k * Y * X + r; e = np.float32(d + fv[r])
                if k != l and fc[j] != np.inf and e < dist[j]: dist[j] = e; prev[j] = i; heapq.heappush(hq, (e, np.int64(j)))
    return [np.int64(-1)]
routes = {}                                    # net -> list of (tracks, vias)
def rebuild(net):                              # put a net's copper on the map
    for tr, vi in routes.get(net, []):
        for l, w, x0, y0, x1, y1 in tr: paint(own[l], ID[net], w, x0, y0, x1, y1)
        VD, VH = via(net)
        for x, y in vi: 
            m = disc(x, y, VD / 2); own[:, m] = ID[net]; hole[disc(x, y, VH / 2)] = True
def paint(a, v, w, x0, y0, x1, y1):
    im = Image.new("1", (NX, NY)); d = ImageDraw.Draw(im); r = w / 2 * S; X0, Y0, X1, Y1 = x0 * S, y0 * S, x1 * S, y1 * S; n = np.hypot(X1 - X0, Y1 - Y0) or 1; u, t = -(Y1 - Y0) / n * r, (X1 - X0) / n * r
    d.polygon([(X0 + u, Y0 + t), (X1 + u, Y1 + t), (X1 - u, Y1 - t), (X0 - u, Y0 - t)], fill=1)
    for X, Y in ((X0, Y0), (X1, Y1)): d.ellipse([X - r, Y - r, X + r, Y + r], fill=1)
    a[np.array(im) & (a == 0)] = v
FIXED = [("VBAT", 45.5, 50.5), ("VBAT", 45.4, 44.3)]      # extra vias where the whole battery current changes layer
for n, x, y in FIXED: own[:, disc(x, y, .7)] = ID[n]; hole |= disc(x, y, .4)
base = own.copy(); basehole = hole.copy()
def reset():
    own[:] = base; hole[:] = basehole
    for n in routes: rebuild(n)
TOP = {"SW1", "SW2", "SW3", "FB1", "FB2", "FB3", "BAT_FUSED", "VCOM", key(J1P)}
hist = np.zeros((NL, NY, NX), np.float32)
def route_net(net, soft):
    """Join all pads of a net. With soft=True it may cross other nets' tracks (not pads) and reports which."""
    k = key(net); wmax = width(net); VD, VH = via(net); me = ID[net]; mine = [p for p in pads if p["net"] == net]; crossed = set()
    fixed = (base != 0) & (base != me); fd = np.stack([edt(~fixed[l]) for l in range(NL)]) / S
    fall = (own != 0) & (own != me); ad = np.stack([edt(~fall[l]) for l in range(NL)]) / S; hd = edt(~hole) / S
    steps = sorted({.2, wmax, max(.3, wmax * .6), min(wmax, .5), .3 if wmax > .3 else .25}, reverse=True)
    cost = np.full((NL, NY, NX), np.inf, np.float32)
    for w, c in reversed(list(zip(steps, (1, 2.5, 6, 9, 14)))):
        if soft: cost[fd >= w / 2 + CLR] = c * 1.0
        else: cost[ad >= w / 2 + CLR] = c * 1.0
    if soft:
        near = ad < wmax / 2 + CLR if wmax < .6 else ad < .3 + CLR
        cost[near & np.isfinite(cost)] += 70
    cost += hist
    if wmax >= .8: cost[0] *= 1.5; cost[2] *= 2.5          # heavy power prefers the inner power layer
    else: cost[PW] = np.inf; cost[2] *= 1.1            # signals stay off it
    if k in TOP: cost[1:] = np.inf
    for p in mine:
        for l, m in p["cells"].items(): cost[l][m] = np.minimum(cost[l][m], 3)
    dv = fd if soft else ad; viacost = np.where((dv.min(0) >= VD / 2 + CLR) & (hd >= VH / 2 + .3), np.float32(14 if wmax < .8 else 60), np.float32(np.inf)).astype(np.float32)
    if soft: viacost[(ad.min(0) < VD / 2 + CLR) & np.isfinite(viacost)] += 120
    tree = np.zeros((NL, NY, NX), bool); res = []
    def add(p):
        for l, m in p["cells"].items(): tree[l] |= m
    for p in mine:                              # cells inside own pads are always usable
        for l, m in p["cells"].items(): cost[l][m & ~np.isfinite(cost[l])] = 9
    add(mine[0]); todo = mine[1:]
    while todo:
        dst = np.zeros((NL, NY, NX), bool)
        for p in todo:
            for l, m in p["cells"].items(): dst[l] |= m
        dst &= ~tree
        path = search(cost, viacost, tree, dst, fall)
        if path[0] < 0: return None, crossed, todo[0]["ref"]
        pts = [(i // (NY * NX), (i % (NY * NX)) % NX, (i % (NY * NX)) // NX) for i in path]
        use = ad                                 # real room decides the final width
        def wat(l, x, y):
            lim = 2 * ((fd if soft else use)[l, y, x] - CLR)
            return next((w for w in steps if w <= lim + 1e-6), steps[-1])
        tr, vi, runs = [], [], []
        for q in pts:                            # split the path into runs on one layer with one width
            w = wat(*q)
            if runs and runs[-1][0] == q[0] and runs[-1][1] == w: runs[-1][2].append(q[1:])
            else:
                if runs and runs[-1][0] != q[0]: vi.append((q[1] / S, q[2] / S))
                runs.append([q[0], w, [q[1:]]])
        ch = True
        while ch:                                # swallow very short wide runs between narrow ones
            ch = False
            for i in range(len(runs) - 1):
                A, B = runs[i], runs[i + 1]
                if A[0] == B[0] and (A[1] == B[1] or min(len(A[2]) if A[1] > B[1] else 99, len(B[2]) if B[1] > A[1] else 99) < 6):
                    runs[i:i + 2] = [[A[0], min(A[1], B[1]), A[2] + B[2]]]; ch = True; break
        room = np.stack([(fd if soft else ad)[l] for l in range(NL)])
        def octi(p, q, first):                   # corner point of a straight + 45 degree joint
            dx, dy = q[0] - p[0], q[1] - p[1]; m = min(abs(dx), abs(dy)); sx, sy = np.sign(dx), np.sign(dy)
            return (p[0] + sx * m, p[1] + sy * m) if first else (q[0] - sx * m, q[1] - sy * m)
        def clear(l, w, p, q):
            n = max(abs(q[0] - p[0]), abs(q[1] - p[1])); 
            if n == 0: return True
            xs = np.rint(np.linspace(p[0], q[0], n + 1)).astype(int); ys = np.rint(np.linspace(p[1], q[1], n + 1)).astype(int)
            return (room[l, ys, xs] >= w / 2 + CLR - 1e-6).all()
        last = None
        for l, w, ps in runs:
            if last and last[0] == l: ps = [last[1]] + ps
            i = 0; out_ = [ps[0]]; thin = {}
            while i < len(ps) - 1:
                for j in range(len(ps) - 1, i, -1 if len(ps) < 60 else -3):
                    c = next((c for c in (octi(ps[i], ps[j], 1), octi(ps[i], ps[j], 0)) if clear(l, w, ps[i], c) and clear(l, w, c, ps[j])), None)
                    if c is not None or j <= i + 3: break
                if c is None:                    # tight spot: one short step at whatever width fits
                    j = i + 1; a, b = ps[i], ps[j]; ww = min(w, wat(l, int(a[0]), int(a[1])), wat(l, int(b[0]), int(b[1])))
                    out_.append(ps[j]); thin[len(out_) - 1] = ww; i = j; continue
                out_ += [tuple(c), ps[j]]; i = j
            for h, (a, b) in enumerate(zip(out_, out_[1:])):
                if a != b: tr.append([l, thin.get(h + 1, w), a[0] / S, a[1] / S, b[0] / S, b[1] / S])
            last = (l, ps[-1])
        for l, w, x0, y0, x1, y1 in tr:            # whose copper does the finished path run into?
            t = np.zeros((NY, NX), np.int8); paint(t, 1, w + 2 * CLR, x0, y0, x1, y1); crossed |= set(np.unique(own[l][t > 0])) - {0, -1, me}
        for x, y in vi: crossed |= set(np.unique(own[:, disc(x, y, VD / 2 + CLR)])) - {0, -1, me}
        tr = [tuple(t[:6]) for t in tr]; res.append((tr, vi))
        for l, w, x0, y0, x1, y1 in tr:
            t = np.zeros((NY, NX), np.int8); paint(t, 1, w, x0, y0, x1, y1); tree[l] |= t.astype(bool)
        for x, y in vi: m = disc(x, y, VD / 2); tree |= m[None]
        hitx = [p for p in todo if any((m & tree[l]).any() for l, m in p["cells"].items())]
        for p in hitx: add(p); todo.remove(p)
        if not hitx: raise RuntimeError("no progress " + net)
    return res, crossed, None
def gnd():
    """Give every surface-mount ground pad its own via down to the ground copper on the back."""
    net = "GND"; VD, VH = via("x"); me = ID[net]; res = []; bad = []
    for p in [p for p in pads if p["net"] == net and not p["drill"]]:
        fall = (own != 0) & (own != me); ad = np.stack([edt(~fall[l]) for l in range(NL)]) / S; hd = edt(~hole) / S
        cost = np.full((NL, NY, NX), np.inf, np.float32)
        for w, c in ((.4, 3), (.8, 1)): cost[0][ad[0] >= w / 2 + CLR] = c
        cost[0][p["cells"][0] & ~np.isfinite(cost[0])] = 3; inside = edt(~p["cells"][0]) / S < VD / 2 + .1
        ok = (ad.min(0) >= VD / 2 + CLR) & (hd >= VH / 2 + .35) & ~inside
        dst = np.zeros((NL, NY, NX), bool); dst[0] = ok; src = np.zeros_like(dst); src[0] = p["cells"][0]
        path = search(cost, np.full((NY, NX), np.inf, np.float32), src, dst, dst)
        if path[0] < 0 or len(path) > 60: bad.append(p["ref"]); continue
        pts = [((i % (NY * NX)) % NX, (i % (NY * NX)) // NX) for i in path]; w = .8 if min(ad[0, y, x] for x, y in pts) >= .4 + CLR else .4
        tr = []
        for a, b in zip(pts, pts[1:]):
            d = (b[0] - a[0], b[1] - a[1])
            if tr and tr[-1][1] == d: tr[-1][0][4:6] = [b[0] / S, b[1] / S]
            else: tr.append([[0, w, a[0] / S, a[1] / S, b[0] / S, b[1] / S], d])
        one = ([tuple(t[0]) for t in tr], [(pts[0][0] / S, pts[0][1] / S)]); res.append(one); routes[net] = res
        for l, w, x0, y0, x1, y1 in one[0]: paint(own[l], me, w, x0, y0, x1, y1)
        own[:, disc(*one[1][0], VD / 2)] = me; hole[disc(*one[1][0], VH / 2)] = True
    if bad: print("ground pads left to the top copper:", bad)
def length(net):
    q = [p for p in pads if p["net"] == net]; return max(p["x"] for p in q) - min(p["x"] for p in q) + max(p["y"] for p in q) - min(p["y"] for p in q)
FIRST = ["SW1", "SW2", "SW3", "VCOM", "Pin_2)", "BAT_FUSED", "BOOT"]
def rank(n):                                    # short, critical power loops first; long thin signals last
    for i, f in enumerate(FIRST):
        if f in n: return (0, i, 0)
    if length(n) < 13: return (1, 0, length(n))
    if key(n) in ("SERVO_BUS", "SERVO_EN"): return (2, 0, 0)       # long signals that visit many parts
    if width(n) >= .5: return (3, -width(n), length(n))
    return (4, 0, length(n) * jit[n])
jit = {n: rng.uniform(.6, 1.5) if SEED else 1 for n in names}
t0 = time.time(); nets = [n for n in names if n != "GND" and sum(p["net"] == n for p in pads) > 1]; queue = sorted(nets, key=rank); tries = {}; gnd_done = False
while queue:
    n = queue.pop(0)
    if not gnd_done and rank(n)[0] >= 1: gnd(); gnd_done = True
    r, _, why = route_net(n, False)
    if r is not None: routes[n] = r; rebuild(n); continue
    tries[n] = tries.get(n, 0) + 1
    if tries[n] > 12: print("GIVE UP", key(n), why); continue
    r, cr, why = route_net(n, True)
    if r is None: print("IMPOSSIBLE", key(n), why); continue
    kill = [names[i - 1] for i in cr]
    if "GND" in kill: kill.remove("GND"); routes.pop("GND", None); gnd_done = False
    for k in kill:
        if routes.pop(k, None) is not None: queue.append(k)
    queue.sort(key=lambda q: (rank(q)[0] == 0 and -1, ) if False else rank(q))
    for tr, vi in r:
        for l, w, x0, y0, x1, y1 in tr: z = np.zeros((NY, NX), np.int8); paint(z, 1, w + .6, x0, y0, x1, y1); hist[l] += z * 1.5
    routes[n] = r; reset(); print("moved", [key(k) for k in kill], "to fit", key(n))
if not gnd_done: gnd()
# spare ground vias stitch the front and back ground copper together
fall = (own != 0); ad = np.stack([edt(~fall[l]) for l in range(NL)]).min(0) / S; st = []; VD = .7
for y in range(20, NY - 20, 40):
    for x in range(20, NX - 20, 40):
        if ad[y, x] >= VD / 2 + .45 and all(np.hypot(x / S - a, y / S - c) > 3 for a, c in st): st.append((x / S, y / S))
routes.setdefault("GND", []).append(([], st))
T = [(n, *t) for n, r in routes.items() for tr, _ in r for t in tr if t[2:4] != t[4:6]]; V = sorted({(n, x, y, *via("x" if n == "GND" else n)) for n, r in routes.items() for _, vi in r for x, y in vi} | {(n, x, y, 1.4, .8) for n, x, y in FIXED})
json.dump({"tracks": T, "vias": V}, open(sys.argv[2], "w")); print("SCORE", round(sum(np.hypot(t[3] - t[5], t[4] - t[6]) for t in T) + 3 * len(V)), len(T), "tracks", len(V), "vias", round(time.time() - t0), "s")
