# Text printed on the board, and placement of the part numbers. Run from make_board.py.
board.BuildConnectivity()
def box(b): return [pcbnew.ToMM(v) - o for v, o in ((b.GetLeft(), OX), (b.GetTop(), OY), (b.GetRight(), OX), (b.GetBottom(), OY))]
def hits(a, L, g=.12): return sum(1 for b in L if a[0] < b[2] + g and b[0] < a[2] + g and a[1] < b[3] + g and b[1] < a[3] + g)
FP = {f.GetReference(): f for f in board.GetFootprints()}
busy = []                                        # pads and printed outlines that text must stay clear of
for f in FP.values():
    for p in f.Pads(): busy.append(box(p.GetBoundingBox()))
    for g in f.GraphicalItems():
        if g.GetLayer() == pcbnew.F_SilkS and g.GetClass() != "PCB_TEXT":
            b = box(g.GetBoundingBox())
            if (b[2] - b[0]) * (b[3] - b[1]) < 12: busy.append(b)
def label(t, x, y, size=1.0, rot=0):
    text(t, x, y, size, pcbnew.F_SilkS, rot); w = len(t) * size * .95 / 2; h = size * .7; busy.append([x - w, y - h, x + w, y + h] if not rot else [x - h, y - w, x + h, y + w])
label("FRONT", 26.6, 51.6, 1.2); label("BACK", 13.8, 1.7, .9)
label("ON", 33.3, 1.3, .9); label("BATTERY 2S", 6.3, 41.7 + 3.2, .8) if False else None
hidden = []
for f in sorted(FP.values(), key=lambda f: f.GetCourtyard(pcbnew.F_CrtYd).Area()):
    ref = f.GetReference(); r = f.Reference(); f.BuildCourtyardCaches(); b = f.GetCourtyard(pcbnew.F_CrtYd).BBox(); x0, y0, x1, y1 = box(b); cx, cy_ = (x0 + x1) / 2, (y0 + y1) / 2
    if ref in ("U4", "U5", "U6") or ref[0] == "H": r.SetVisible(False); continue
    best = None; w, h = len(ref) * .72, .95
    C = [(cx + d, y, 0) for d in (0, -.6, .6, -1.2, 1.2) for y in (y0 - .45, y1 + .45, y0 - .8, y1 + .8)] + [(x, cy_ + d, a) for d in (0, -.6, .6, 1.2, -1.2) for a in (90, 0) for x in ((x0 - .45, x1 + .45) if a else (x0 - w / 2, x1 + w / 2))] + [(cx, cy_, 0), (cx, cy_, 90)]
    if x1 - x0 > 5 and y1 - y0 > 5: C = C[-2:] + [(cx, cy_ + d, 0) for d in (2, -2)] + C
    for i, (x, y, a) in enumerate(C):
        ww, hh = (h, w) if a else (w, h); q = [x - ww / 2, y - hh / 2, x + ww / 2, y + hh / 2]; s = hits(q, busy) * 100 + i * .1
        if q[0] < .6 or q[1] < .6 or q[2] > 83.4 or q[3] > 57.4: s += 500
        if best is None or s < best[0]: best = (s, x, y, a, q)
    s, x, y, a, q = best
    if s >= 100: hidden.append(ref)
    r.SetPosition(P(x, y)); r.SetTextAngleDegrees(a); r.SetKeepUpright(True); r.SetTextSize(VECTOR2I(MM(.8), MM(.8))); r.SetTextThickness(MM(.12)); busy.append(q)
print("part numbers with no clear spot:", hidden)
# the back carries the plain-language labels, next to the joints Ivan solders
text("MICRO PENGUIN BODY  REV A", 42, 43.0, 1.4, B); text("open hardware, MIT", 42, 45.2, 1, B); text("FRONT", 25.5, 56.3, 1.4, B); text("BACK", 13.6, 1.9, 1.2, B)
for i, t in enumerate(("R HIP ROLL", "R HIP PITCH", "R ANKLE")): text(t, 8.6, 19.4 + 10.95 * i, .9, B, 90)
for i, t in enumerate(("L HIP ROLL", "L HIP PITCH", "L ANKLE")): text(t, 75.4, 19.4 + 10.95 * i, .9, B, 90)
for x, y in ((5.6, 16.9), (78.4, 21.9)):
    for i in range(3): text("GND", x + (3.0 if x < 40 else -3.0) * 0, y + 10.95 * i + (-1.7 if x < 40 else 1.7), .8, B)
text("R FLIPPER", 46.5, 11.6, .9, B); text("L FLIPPER", 46.5, 17.9, .9, B); text("HEAD SERVO", 67, 44.3, .9, B); text("SIG 6V GND", 67, 48, .8, B)
text("BATTERY 2S 8.4V MAX", 18.7, 41.8, .9, B); text("-", 13.4, 44.6, 1.6, B); text("+", 24.0, 44.6, 1.6, B)
text("DIN LRC BCK G TX RX G 5V", 36.8, 53.0, .8, B); text("B- BM B+ G 5V", 54.2, 52.8, .8, B); text("BALANCE", 67.9, 52.6, .9, B); text("CHARGER", 54.2, 51.3, .9, B); text("HEAD CABLE", 36.8, 51.5, .9, B)
text("BAT", 43, 33.4, .8, B); text("G", 45.5, 33.4, .8, B); text("6R", 48.1, 33.4, .8, B); text("6L", 50.6, 33.4, .8, B)
for i, t in enumerate(("BAT", "5V", "3V3", "GND", "GND", "BUS")): text(t, 33.4 + 3.4 * i, 37.4, .8, B)
text("SENSOR ARROWS: X TO FRONT, Y TO PENGUIN'S LEFT", 42, 40.2, .8, B)
