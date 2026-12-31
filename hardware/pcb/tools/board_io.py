#!/usr/bin/env python3
"""Moves geometry between KiCad and router.py. Run with KiCad's own Python.
  board_io.py dump <board> <geometry.json>
  board_io.py apply <board> <routes.json>     adds tracks, vias and the ground copper, then fills it"""
import sys, json, pcbnew
from pcbnew import FromMM as MM, VECTOR2I
LAYERS = (pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)      # layers the router may use; In1 is a solid ground plane
mode, bp, js = sys.argv[1:4]; OX, OY = 100.0, 60.0
b = pcbnew.LoadBoard(bp); mm = lambda v: pcbnew.ToMM(int(v))
def pt(x, y): return VECTOR2I(MM(round(OX + x, 4)), MM(round(OY + y, 4)))
if mode == "dump":
    pads, holes = [], []
    for f in b.GetFootprints():
        for p in f.Pads():
            c = p.GetPosition(); d = mm(max(p.GetDrillSize().x, p.GetDrillSize().y)); polys = {}
            for i, l in enumerate(LAYERS):
                if not p.IsOnLayer(l): continue
                s = pcbnew.SHAPE_POLY_SET(); p.TransformShapeToPolygon(s, l, 0, 5000, pcbnew.ERROR_INSIDE); o = s.Outline(0)
                polys[i] = [(mm(o.CPoint(k).x) - OX, mm(o.CPoint(k).y) - OY) for k in range(o.PointCount())]
            r = {"ref": f.GetReference(), "num": p.GetNumber(), "net": p.GetNetname(), "x": mm(c.x) - OX, "y": mm(c.y) - OY, "drill": d, "polys": polys}
            (holes if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH else pads).append(r)
    json.dump({"pads": pads, "holes": holes}, open(js, "w"))
else:
    R = json.load(open(js)); nets = b.GetNetsByName()
    for t in list(b.GetTracks()): b.Delete(t)
    for z in list(b.Zones()): b.Delete(z)
    for n, l, w, x0, y0, x1, y1 in R["tracks"]:
        t = pcbnew.PCB_TRACK(b); t.SetStart(pt(x0, y0)); t.SetEnd(pt(x1, y1)); t.SetWidth(MM(w)); t.SetLayer(LAYERS[l]); t.SetNet(nets[n]); b.Add(t)
    for n, x, y, d, h in R["vias"]:
        v = pcbnew.PCB_VIA(b); v.SetPosition(pt(x, y)); v.SetWidth(MM(d)); v.SetDrill(MM(h)); v.SetNet(nets[n]); b.Add(v)
    W, H, C, e = 84, 58, 10, .4
    for l, net in ((pcbnew.F_Cu, "GND"), (pcbnew.In1_Cu, "GND"), (pcbnew.In2_Cu, "VBAT"), (pcbnew.B_Cu, "GND")):
        z = pcbnew.ZONE(b); z.SetLayer(l); z.SetNet(nets[net]); z.SetZoneName(net + "_" + b.GetLayerName(l)); o = z.Outline(); o.NewOutline()
        for x, y in ((C, e), (W - C, e), (W - e, C), (W - e, H - C), (W - C, H - e), (C, H - e), (e, H - C), (e, C)): o.Append(pt(x, y))
        z.SetLocalClearance(MM(.25)); z.SetMinThickness(MM(.25)); z.SetThermalReliefGap(MM(.3)); z.SetThermalReliefSpokeWidth(MM(.6)); z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS); b.Add(z)
    # solid copper areas where the whole battery current passes through the protection transistors
    for net, pts in (("BAT_FUSED", ((29.5, 45.2), (32.3, 45.2), (32.3, 50.1), (29.9, 50.1))), ("VCOM", ((34.9, 45), (40.3, 45), (40.3, 50.1), (34.9, 50.1))), ("VBAT", ((42.8, 43.6), (46.3, 43.6), (46.3, 48), (53.9, 48), (53.9, 51.4), (42.8, 51.4)))):
        z = pcbnew.ZONE(b); z.SetLayer(pcbnew.F_Cu); z.SetNet(next(nets[n] for n in nets.keys() if str(n).endswith(net))); z.SetZoneName(net + "_area"); z.SetAssignedPriority(1); o = z.Outline(); o.NewOutline()
        for x, y in pts: o.Append(pt(x, y))
        z.SetLocalClearance(MM(.25)); z.SetMinThickness(MM(.25)); z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL); b.Add(z)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones()); pcbnew.SaveBoard(bp, b)
