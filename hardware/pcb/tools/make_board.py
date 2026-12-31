#!/usr/bin/env python3
"""Places the parts and draws the outline. Run with KiCad's own Python:
python3 make_board.py <project dir> <netlist.xml> <footprint dir>   -> writes penguin_body.kicad_pcb (not yet routed)"""
import sys, os, pcbnew, xml.etree.ElementTree as ET
from pcbnew import FromMM as MM, VECTOR2I
DIR, NET, FPS = sys.argv[1:4]; W, H, CH = 84.0, 58.0, 10.0; OX, OY = 100.0, 60.0   # board origin on the KiCad page
def P(x, y): return VECTOR2I(MM(OX + x), MM(OY + y))
PLACE = {}
def put(ref, x, y, rot=0): PLACE[ref] = (x, y, rot)
# x runs across the board, y runs from the BACK edge (0) to the FRONT edge (58). Seen from above with the front
# edge nearest you, small x is the PENGUIN'S RIGHT side
for i, (x, y) in enumerate(((8.5, 8.5), (75.5, 8.5), (8.5, 49.5), (75.5, 49.5))): put(f"H{i+1}", x, y)
for i in range(3): put(f"J{10+i}", 5.6, 16.9 + 10.95 * i, 270); put(f"J{14+i}", 78.4, 21.9 + 10.95 * i, 90)
put("U4", 25.9, 10.9); put("SW1", 39.3, 2.25, 180); put("U6", 63, 19.2, 180); put("U5", 42, 24.4)
put("J1", 16.2, 44.6, 180); put("J5", 29.8, 54.7); put("J2", 49.2, 54.7); put("J3", 65.4, 54.7)
put("J13", 44.0, 13.4); put("J17", 44.0, 19.6)
put("C29", 12.55, 12.6); put("C39", 46.4, 4.9)
def buck(n, x, y, b):           # same proven arrangement three times; x, y is the corner of a 23 x 18.5 mm block
    for r, u, v, a in ((f"U{n}", 8.5, 10, 0), (f"C{b+2}", 3.65, 10.0, 270), (f"C{b+1}", 3.65, 5.2, 90), (f"C{b}", 1.1, 5.2, 90), (f"D{n+1}", 9.6, 2.6, 180), (f"C{b+6}", 8.6, 6.0, 0),
                       (f"L{n}", 17.8, 5.0, 0), (f"C{b+7}", 18.6, 10.2, 0), (f"C{b+8}", 18.6, 12.7, 0), (f"C{b+3}", 3.6, 14.7, 0), (f"R{b+2}", 8.0, 14.7, 180), (f"R{b+1}", 12.4, 14.7, 0),
                       (f"C{b+4}", 3.6, 17.05, 180), (f"R{b}", 8.0, 17.05, 180), (f"C{b+5}", 12.4, 17.05, 180), (f"R{b+3}", 17.6, 14.85, 180), (f"D{n+6}", 17.6, 16.75, 0)): put(r, x + u, y + v, a)
buck(1, 50.6, 0, 10); buck(2, 7.6, 22.4, 20); buck(3, 53.4, 21.8, 30); PLACE.pop("C10")
put("F1", 27.8, 46.9, 90); put("Q1", 33.6, 47.6, 180); put("Q2", 41.5, 47.6, 0); put("R1", 33.4, 43.4, 0); put("C1", 37.6, 43.4, 180)
put("D1", 47.45, 47.2, 90); put("C2", 51.95, 47.1); put("C42", 56.4, 22.2)
put("J18", 59.6, 46.2)
# under the brain sockets
put("U7", 25.9, 4.2, 180); put("C50", 25.9, 7.2); put("U8", 25.9, 10.2, 180); put("C51", 25.9, 13.2)
put("R60", 21.6, 5.0, 90); put("R62", 30.2, 5.0, 90); put("R61", 30.2, 9.8, 90); put("C41", 21.6, 9.8, 90)
put("R50", 23.6, 15.6); put("R51", 28.2, 15.6); put("C40", 25.9, 18.4)
# between the brain and the plugs
put("Q3", 39.4, 7.8); put("R2", 35.75, 7.4, 90); put("R3", 35.75, 11.2, 90); put("Q4", 39.05, 11.4); put("R5", 35.75, 15.8, 90); put("R4", 38.2, 15.8, 90); put("F2", 37.88, 20.4, 0)
put("D10", 42.6, 40.6, 180); put("D11", 51.5, 40.6, 0)
# flat parts under the balance sensor module, which stands 2.5 mm above the board
put("R6", 34, 27.6); put("R7", 38, 27.6, 180); put("C3", 42, 27.6); put("R42", 46, 27.6); put("R43", 50, 27.6)
put("R40", 34, 30.2); put("R41", 38, 30.2, 180); put("J7", 43.0, 31.6, 90)
for i in range(6): put(f"TP{i+1}", 33.4 + 3.4 * i, 35.6)

root = ET.parse(NET).getroot(); io = pcbnew.PCB_IO_KICAD_SEXPR()
bp = os.path.join(DIR, "penguin_body.kicad_pcb")
board = pcbnew.NewBoard(bp); board.SetCopperLayerCount(4)
ds = board.GetDesignSettings(); ds.SetBoardThickness(MM(1.6)); ds.m_CopperEdgeClearance = MM(0.3); ds.m_TrackMinWidth = MM(0.2); ds.m_MinClearance = MM(0.2); ds.m_ViasMinSize = MM(0.6); ds.m_MinThroughDrill = MM(0.3)
nc = ds.m_NetSettings.GetDefaultNetclass(); nc.SetClearance(MM(0.2)); nc.SetTrackWidth(MM(0.25)); nc.SetViaDiameter(MM(0.7)); nc.SetViaDrill(MM(0.35))
nets, pad2net = {}, {}
for n in root.find("nets"):
    ni = pcbnew.NETINFO_ITEM(board, n.get("name")); board.Add(ni); nets[n.get("name")] = ni
    for nd in n.findall("node"): pad2net[(nd.get("ref"), nd.get("pin"))] = (n.get("name"), nd.get("pinfunction") or "", nd.get("pintype") or "")
miss = []
for c in root.find("components"):
    ref = c.get("ref"); lib, name = c.find("footprint").text.split(":")
    f = io.FootprintLoad(os.path.join(DIR, "penguin.pretty") if lib == "penguin" else os.path.join(FPS, lib + ".pretty"), name)
    f.SetFPID(pcbnew.LIB_ID(lib, name)); f.SetReference(ref); f.SetValue(c.find("value").text)
    sp = c.find("sheetpath"); f.SetPath(pcbnew.KIID_PATH(sp.get("tstamps") + c.find("tstamps").text)); f.SetSheetname(sp.get("names"))
    props = {p.get("name"): p.get("value") for p in c.findall("property")}
    f.SetSheetfile(props.get("Sheetfile", ""))
    if "exclude_from_bom" in props: f.SetExcludedFromBOM(True)
    for fl in c.findall("fields/field"):
        if fl.get("name") in ("Manufacturer", "MPN"): f.SetField(fl.get("name"), fl.text or ""); f.GetFieldByName(fl.get("name")).SetVisible(False)
    ds_ = c.find("datasheet"); 
    if ds_ is not None and ds_.text and ds_.text != "~": f.GetFieldByName("Datasheet").SetText(ds_.text)
    f.Value().SetVisible(False)
    for p in f.Pads():
        k = pad2net.get((ref, p.GetNumber()))
        if k: p.SetNet(nets[k[0]]); p.SetPinFunction(k[1]); p.SetPinType(k[2])
    if ref in PLACE: x, y, r = PLACE.pop(ref); f.SetPosition(P(x, y)); f.SetOrientationDegrees(r)
    else: miss.append(ref)
    r = f.Reference(); r.SetTextSize(VECTOR2I(MM(0.8), MM(0.8))); r.SetTextThickness(MM(0.12))
    board.Add(f)
if miss or PLACE: print("NOT PLACED", miss, "UNKNOWN", list(PLACE))
def line(a, b, layer, w):
    s = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT); s.SetStart(P(*a)); s.SetEnd(P(*b)); s.SetLayer(layer); s.SetWidth(MM(w)); board.Add(s)
o = [(CH, 0), (W - CH, 0), (W, CH), (W, H - CH), (W - CH, H), (CH, H), (0, H - CH), (0, CH)]
for a, b in zip(o, o[1:] + o[:1]): line(a, b, pcbnew.Edge_Cuts, 0.1)
def text(t, x, y, size=1.0, layer=pcbnew.F_SilkS, rot=0):
    s = pcbnew.PCB_TEXT(board); s.SetText(t); s.SetPosition(P(x, y)); s.SetLayer(layer); s.SetTextSize(VECTOR2I(MM(size), MM(size))); s.SetTextThickness(MM(max(.1, size * .15))); s.SetTextAngleDegrees(rot)
    if layer == pcbnew.B_SilkS: s.SetMirrored(True)
    board.Add(s)
B = pcbnew.B_SilkS
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "silkscreen.py")).read())
pcbnew.SaveBoard(bp, board)
# quick overlap report
def cy(f): 
    f.BuildCourtyardCaches(); return f.GetCourtyard(pcbnew.F_CrtYd)
F = list(board.GetFootprints()); OK = {"U4", "U5", "U6"}
for i, a in enumerate(F):
    for b in F[i+1:]:
        if {a.GetReference(), b.GetReference()} & OK and False: continue
        A, B = cy(a), cy(b)
        if A.OutlineCount() and B.OutlineCount():
            C = pcbnew.SHAPE_POLY_SET(A); C.BooleanIntersection(B)
            if C.Area() > 1e9: print("overlap", a.GetReference(), b.GetReference(), round(C.Area() / 1e12, 2), "mm2")
