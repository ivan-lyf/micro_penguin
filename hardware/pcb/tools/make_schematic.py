#!/usr/bin/env python3
"""Writes the Micro Penguin body-board schematic (KiCad 9) and its small symbol library.
Usage: python3 make_schematic.py <kicad symbols dir> <output dir>"""
import sys, re
from pathlib import Path
from kisch import Libs, Sheet, uid, esc
KSYM, OUT = Path(sys.argv[1]), Path(sys.argv[2]); P = "penguin_body"

# ---------- project symbols: plug-in modules drawn as simple boxes ----------
def boxsym(name, ref, fp, left, right, w=10.16, desc=""):
    rows = max(len(left), len(right)); top = (rows - 1) * 1.27; top = round(top / 1.27) * 1.27
    o = [f'\t(symbol "{name}"\n\t\t(exclude_from_sim no)\n\t\t(in_bom yes)\n\t\t(on_board yes)']
    for k, v, y, h in (("Reference", ref, top + 5.08, 0), ("Value", name, -top - 5.08, 0), ("Footprint", fp, 0, 1), ("Datasheet", "", 0, 1), ("Description", desc, 0, 1)):
        o.append(f'\t\t(property "{k}" "{v}"\n\t\t\t(at 0 {y:.2f} 0)\n\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n{chr(9)*4+"(hide yes)"+chr(10) if h else ""}\t\t\t)\n\t\t)')
    o.append(f'\t\t(symbol "{name}_0_1"\n\t\t\t(rectangle\n\t\t\t\t(start {-w} {top+2.54:.2f})\n\t\t\t\t(end {w} {-top-2.54:.2f})\n\t\t\t\t(stroke\n\t\t\t\t\t(width 0.254)\n\t\t\t\t\t(type default)\n\t\t\t\t)\n\t\t\t\t(fill\n\t\t\t\t\t(type background)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n\t\t(symbol "{name}_1_1"')
    for side, L in ((-1, left), (1, right)):
        for i, (num, nm, ty) in enumerate(L):
            o.append(f'\t\t\t(pin {ty} line\n\t\t\t\t(at {side*(w+2.54):.2f} {top-2.54*i:.2f} {0 if side<0 else 180})\n\t\t\t\t(length 2.54)\n\t\t\t\t(name "{nm}"\n\t\t\t\t\t(effects\n\t\t\t\t\t\t(font\n\t\t\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t\t\t)\n\t\t\t\t\t)\n\t\t\t\t)\n\t\t\t\t(number "{num}"\n\t\t\t\t\t(effects\n\t\t\t\t\t\t(font\n\t\t\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t\t\t)\n\t\t\t\t\t)\n\t\t\t\t)\n\t\t\t)')
    o.append("\t\t)\n\t\t(embedded_fonts no)\n\t)"); return "\n".join(o)
B, PI, PO, PA = "bidirectional", "power_in", "power_out", "passive"
xiao = boxsym("XIAO_ESP32S3", "U", "penguin:XIAO_Socket",
    [("1", "D0_GPIO1", B), ("2", "D1_GPIO2", B), ("3", "D2_GPIO3", B), ("4", "D3_GPIO4", B), ("5", "D4_GPIO5", B), ("6", "D5_GPIO6", B), ("7", "D6_GPIO43", B)],
    [("14", "5V", PA), ("13", "GND", PI), ("12", "3V3", PO), ("11", "D10_GPIO9", B), ("10", "D9_GPIO8", B), ("9", "D8_GPIO7", B), ("8", "D7_GPIO44", B)], 13.97, "Seeed XIAO ESP32S3 on two 7-pin sockets")
gy = boxsym("GY-521", "U", "penguin:GY-521", [("1", "VCC", PI), ("2", "GND", PI), ("3", "SCL", "input"), ("4", "SDA", B), ("5", "XDA", PA), ("6", "XCL", PA), ("7", "AD0", PA), ("8", "INT", PA)], [], 7.62, "MPU-6050 balance sensor module")
amp = boxsym("MAX98357A_Module", "U", "penguin:MAX98357A_Module", [("1", "LRC", "input"), ("2", "BCLK", "input"), ("3", "DIN", "input"), ("4", "GAIN", PA), ("5", "SD", PA), ("6", "GND", PI), ("7", "VIN", PI)], [], 7.62, "I2S speaker amplifier module")
src = (KSYM / "Regulator_Switching.kicad_sym").read_text()
t = re.search(r'^\t\(symbol "TPS54233".*?^\t\)', src, re.S | re.M)[0].replace("TPS54233", "TPS54331DR")
t = re.sub(r'(property "Datasheet" ")[^"]*', r'\1https://www.ti.com/lit/ds/symlink/tps54331.pdf', t)
t = re.sub(r'(property "Description" ")[^"]*', r'\g<1>3A 28V step-down converter, SOIC-8, 570kHz, 0.8V reference', t)
OUT.mkdir(parents=True, exist_ok=True)
(OUT / "penguin.kicad_sym").write_text('(kicad_symbol_lib\n\t(version 20241209)\n\t(generator "kicad_symbol_editor")\n\t(generator_version "9.0")\n' + "\n".join([xiao, gy, amp, t]) + "\n)\n")
(OUT / "sym-lib-table").write_text('(sym_lib_table\n  (version 7)\n  (lib (name "penguin")(type "KiCad")(uri "${KIPRJMOD}/penguin.kicad_sym")(options "")(descr ""))\n)\n')
(OUT / "fp-lib-table").write_text('(fp_lib_table\n  (version 7)\n  (lib (name "penguin")(type "KiCad")(uri "${KIPRJMOD}/penguin.pretty")(options "")(descr ""))\n)\n')

L = Libs(KSYM, OUT); root = uid("file", P)
def sheet(n, title, page, paper="A4"): return Sheet(L, n, title, page, P, root, paper)

# ---------- parts ----------
FR = "Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder"; FC = "Capacitor_SMD:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder"
FC6 = "Capacitor_SMD:C_1206_3216Metric_Pad1.33x1.80mm_HandSolder"; FCP = "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm"
RM = {"100k": "100KL", "10k": "10KL", "1k": "1KL", "33R": "33RL", "1.54k": "1K54L", "1.91k": "1K91L", "49.9k": "49K9L", "30.1k": "30K1L", "24.9k": "24K9L"}
CM = {"100nF": (FC, "KEMET", "C0805C104K5RACTU"), "1uF 25V": (FC, "KEMET", "C0805C105K3RACTU"), "10nF": (FC, "KEMET", "C0805C103K5RACTU"), "4.7nF": (FC, "KEMET", "C0805C472K5RACTU"),
      "39pF": (FC, "KEMET", "C0805C390J5GACTU"), "10uF 25V": (FC6, "Samsung", "CL31B106KAHNNNE"), "22uF 25V": (FC6, "Samsung", "CL31A226KAHNNNE")}
def R(s, ref, v, x, y, rot=0, nets=None, **k): s.sym("Device:R", ref, v, x, y, rot, FR, nets, {"Manufacturer": "Yageo", "MPN": "RC0805FR-07" + RM[v]}, **k)
def C(s, ref, v, x, y, rot=0, nets=None, **k): f, m, p = CM[v]; s.sym("Device:C", ref, v, x, y, rot, f, nets, {"Manufacturer": m, "MPN": p}, **k)
def CP(s, ref, x, y, nets=None):         # C39 is the big one; the other two are slimmer so they fit clear of the flipper servos
    big = ref == "C39"
    s.sym("Device:C_Polarized", ref, "470uF 16V" if big else "220uF 16V", x, y, 0, FCP if big else FCP.replace("D8.0mm_P3.50mm", "D6.3mm_P2.50mm"), nets, {"Manufacturer": "Panasonic", "MPN": "EEU-FR1C471" if big else "EEU-FR1C221"})
def DS(s, ref, x, y, rot, nets=None, **k): s.sym("Device:D_Schottky", ref, "B340A", x, y, rot, "Diode_SMD:D_SMA", nets, {"Manufacturer": "Diodes Inc", "MPN": "B340A-13-F"}, **k)
def TP(s, ref, net, x, y): s.sym("Connector:TestPoint", ref, net, x, y, 0, "TestPoint:TestPoint_THTPad_D1.5mm_Drill0.7mm", None, bom=False, refat=(1.5, -4), valat=(1.5, -2)); s.wire((x, y), (x, y + 2.54)); s.label(net, x, y + 2.54, 270) if net != "GND" else s.gnd(x, y + 2.54)
def LED(s, r1, d1, net, x, y, col="Green"):
    R(s, r1, "1k", x, y); s.label(net, x, y - 3.81, 90)
    s.sym("Device:LED", d1, col, x, y + 7.62, 90, "LED_SMD:LED_0805_2012Metric_Pad1.15x1.40mm_HandSolder", None, {"Manufacturer": "Lite-On", "MPN": "LTST-C171GKT"}, refat=(3.5, -1), valat=(3.5, 1)); s.gnd(x, y + 11.43)

# ================= 1. battery input =================
s = sheet("power_input", "1. Battery input, switch and charging", 2); S1 = s
Y = 45.72
s.text("BATTERY INPUT AND ON/OFF SWITCH", 15, 14, 2.5, True)
s.text("Plug > fuse F1 > Q1 blocks a reversed battery > Q2 is the main switch.\nThe small slide switch only carries a tiny control current; Q1 and Q2 carry the real load.", 15, 20)
s.sym("Connector_Generic:Conn_01x02", "J1", "XT30PW-M battery", 25.4, Y, 180, "Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal", None, {"Manufacturer": "AMASS", "MPN": "XT30PW-M"}, refat=(-6, -7), valat=(-8, -5))
a, b, _ = s.pin("Connector_Generic:Conn_01x02", "2", 25.4, Y, 180)     # pin 2 = plus
c, d, _ = s.pin("Connector_Generic:Conn_01x02", "1", 25.4, Y, 180)     # pin 1 = minus
yb = b
s.wire((a, b), (38.1, b)); s.wire((c, d), (33.02, d), (33.02, d + 7.62)); s.gnd(33.02, d + 7.62); s.flag(33.02, d + 5.08); s.dot((33.02, d + 5.08))
s.sym("Device:Fuse", "F1", "7A fast", 41.91, yb, 90, "Fuse:Fuse_Littelfuse-NANO2-451_453", None, {"Manufacturer": "Littelfuse", "MPN": "0451007.MRL"}, refat=(-2, -5), valat=(-3, -3))
s.wire((45.72, yb), (63.5, yb)); s.label("BAT_FUSED", 53.34, yb, 90); s.dot((53.34, yb))
q1x, q1y = 68.58, yb + 2.54
s.sym("Transistor_FET:IRF7404", "Q1", "AO4407A", q1x, q1y, 90, "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", None, {"Manufacturer": "Alpha & Omega", "MPN": "AO4407A"}, refat=(-3, -8), valat=(-3, -6))
q2x, q2y = 96.52, yb - 2.54
s.wire((73.66, yb), (91.44, yb)); s.label("VCOM", 76.2, yb, 90, False)
s.sym("Transistor_FET:IRF7404", "Q2", "AO4407A", q2x, q2y, 270, "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", None, {"Manufacturer": "Alpha & Omega", "MPN": "AO4407A"}, refat=(-3, 5), valat=(-3, 7))
s.wire((101.6, yb), (180.34, yb)); s.label("VBAT", 180.34, yb, 0)
s.wire((q2x, q2y - 5.08), (q2x, q2y - 7.62)); s.label("PGATE", q2x, q2y - 7.62, 0, False)
s.wire((q1x, q1y + 5.08), (q1x, 66.04), (86.36, 66.04))
R(s, "R1", "100k", 78.74, yb + 7.62); s.wire((78.74, yb), (78.74, yb + 3.81)); s.wire((78.74, yb + 11.43), (78.74, 66.04))
C(s, "C1", "1uF 25V", 86.36, yb + 7.62); s.wire((86.36, yb), (86.36, yb + 3.81)); s.wire((86.36, yb + 11.43), (86.36, 66.04)); s.label("PGATE", 68.58, 66.04, 180, False)
s.dot((78.74, yb), (86.36, yb), (78.74, 66.04), (86.36, 66.04))
s.wire((86.36, 66.04), (99.06, 66.04)); R(s, "R2", "10k", 102.87, 66.04, 90, refat=(-2, -3), valat=(-2, 3))
s.wire((106.68, 66.04), (113.03, 66.04)); s.sym("Switch:SW_SPDT", "SW1", "PCM12SMTR", 118.11, 66.04, 0, "Button_Switch_SMD:SW_SPDT_PCM12", None, {"Manufacturer": "C&K", "MPN": "PCM12SMTR"}, refat=(-3, -6), valat=(-5, 6)); s.nc(123.19, 68.58)
s.wire((123.19, 63.5), (135.89, 63.5), (135.89, 71.12))
s.sym("Transistor_FET:2N7002", "Q3", "2N7002", 133.35, 76.2, 0, "Package_TO_SOT_SMD:SOT-23", None, {"Manufacturer": "Diodes Inc", "MPN": "2N7002-7-F"}, refat=(5, -1), valat=(5, 1)); s.gnd(135.89, 81.28)
s.wire((128.27, 76.2), (115.57, 76.2)); s.dot((115.57, 76.2)); s.label("RUN_OK", 118.11, 76.2, 0, False)
R(s, "R3", "100k", 107.95, 76.2, 90, {"1": "BAT_FUSED"}, refat=(-2, -3), valat=(-2, 3)); s.wire((111.76, 76.2), (115.57, 76.2)); s.wire((115.57, 76.2), (115.57, 81.28))
s.sym("Transistor_FET:2N7002", "Q4", "2N7002", 113.03, 86.36, 0, "Package_TO_SOT_SMD:SOT-23", None, {"Manufacturer": "Diodes Inc", "MPN": "2N7002-7-F"}, refat=(5, -1), valat=(5, 1)); s.gnd(115.57, 91.44)
s.wire((107.95, 86.36), (97.79, 86.36)); R(s, "R5", "10k", 93.98, 86.36, 90, {"1": "USB_5V"}, refat=(-2, -3), valat=(-2, 3)); R(s, "R4", "100k", 100.33, 92.71); s.wire((100.33, 86.36), (100.33, 88.9)); s.gnd(100.33, 96.52); s.dot((100.33, 86.36))
s.text("CHARGE LOCK-OUT\nUSB power turns Q4 on. Q4 turns\nQ3 off, so Q1 and Q2 turn off too.\nThe robot is always off while\nthe charger is plugged in.", 155, 72)
s.sym("Device:D_Zener", "D1", "SMBJ12A", 132.08, yb + 6.35, 270, "Diode_SMD:D_SMB", None, {"Manufacturer": "Diodes Inc", "MPN": "SMBJ12A-13-F"}, refat=(3, -1), valat=(3, 1)); s.wire((132.08, yb), (132.08, yb + 2.54)); s.gnd(132.08, yb + 10.16)
CP(s, "C2", 148.59, yb + 6.35); s.wire((148.59, yb), (148.59, yb + 2.54)); s.gnd(148.59, yb + 10.16)
s.dot((132.08, yb), (148.59, yb), (165.1, yb)); s.flag(165.1, yb)
s.text("BATTERY VOLTAGE SENSE\nChip sees battery / 5.016", 210, 28)
R(s, "R6", "100k", 220.98, 43.18); s.label("VBAT", 220.98, 39.37, 90); R(s, "R7", "24.9k", 220.98, 53.34); s.wire((220.98, 46.99), (220.98, 49.53)); s.gnd(220.98, 57.15)
s.wire((220.98, 48.26), (238.76, 48.26)); s.dot((220.98, 48.26), (232.41, 48.26)); C(s, "C3", "100nF", 232.41, 53.34); s.wire((232.41, 48.26), (232.41, 49.53)); s.gnd(232.41, 57.15); s.label("VBAT_SENSE", 238.76, 48.26, 0)
s.text("USB-C CHARGER MODULE AND BALANCE PLUG", 15, 108, 2.5, True)
s.text("The charger module steps USB 5 V up to 8.4 V and keeps both battery cells level through the middle wire (BM).\nF2 is a self-resetting fuse: a short on the thin middle wire would otherwise be fed straight from one cell.", 15, 114)
s.sym("Connector_Generic:Conn_01x05", "J2", "Charger module", 60.96, 139.7, 0, "Connector_JST:JST_XH_B5B-XH-A_1x05_P2.50mm_Vertical", {"1": "USB_5V", "2": "GND", "3": "BAT_FUSED", "4": "BAT_MID_F", "5": "GND"}, {"Manufacturer": "JST", "MPN": "B5B-XH-A"}, refat=(3, -4), valat=(3, -1))
s.text("1 USB 5V\n2 USB GND\n3 B+\n4 BM (cell middle)\n5 B-", 66, 142)
s.sym("Connector_Generic:Conn_01x03", "J3", "Battery balance plug", 121.92, 139.7, 0, "Connector_JST:JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical", {"1": None, "2": "BAT_MID", "3": None}, {"Manufacturer": "JST", "MPN": "B3B-XH-A"}, refat=(3, -4), valat=(3, -1))
s.text("Only the middle wire is used. Pins 1 and 3 stay open so load\ncurrent can never take a path through the thin balance wires.", 115, 150)
s.sym("Device:Polyfuse", "F2", "0.5A resettable", 205.74, 139.7, 90, "Fuse:Fuse_1812_4532Metric_Pad1.30x3.40mm_HandSolder", {"1": "BAT_MID", "2": "BAT_MID_F"}, {"Manufacturer": "Littelfuse", "MPN": "1812L050PR"}, refat=(-2, -6), valat=(-6, -4))
s.sym("Connector_Generic:Conn_01x04", "J7", "Outside converter holes", 60.96, 170.18, 0, "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical", {"1": "VBAT", "2": "GND", "3": "6V_RIGHT", "4": "6V_LEFT"}, bom=False, refat=(3, -4), valat=(3, -1))
s.text("FALLBACK: if a 6 V converter fails, unsolder its inductor\nand wire an outside 6 V module to these holes.", 66, 173)
for i, (r, n) in enumerate([("TP1", "VBAT"), ("TP2", "+5V"), ("TP3", "+3V3"), ("TP4", "GND"), ("TP5", "GND")]): TP(s, r, n, 205.74 + i * 12.7, 86.36)
s.text("TEST POINTS", 204, 74, 1.6, True)

# ================= 2. converters =================
s = sheet("converters", "2. Voltage converters", 3, "A3"); S2 = s
s.text("THREE STEP-DOWN (BUCK) CONVERTERS", 15, 14, 2.5, True)
s.text("Each chip switches the battery on and off 570,000 times a second. The inductor and capacitors smooth the pulses into a steady voltage.\nOutput voltage = 0.8 V x (1 + Rtop / Rbottom). 10k and 1.54k give 6.0 V; 10k and 1.91k give 5.0 V. U1 is the 3 A chip. U2 and U3 are the 5 A version, with 30.1k at the COMP pin instead of 49.9k.", 15, 20)
def buck(n, y, title, en, rb, out, base, led):
    x = 101.6; r = lambda k: f"R{base+k}"; c = lambda k: f"C{base+k}"
    s.text(title, 15, y - 25, 2, True)
    big = n > 1; chip = "TPS54531DDAR" if big else "TPS54331DR"   # same pins; the 5 A one has a ground pad underneath
    s.sym("penguin:TPS54331DR", f"U{n}", chip, x, y, 0, "penguin:SOIC-8_PadUnderneath" if big else "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", None, {"Manufacturer": "Texas Instruments", "MPN": chip, "Datasheet": f"https://www.ti.com/lit/ds/symlink/{chip[:8].lower()}.pdf"}, refat=(-6, -11), valat=(0, -11)); s.gnd(x, y + 10.16)
    xi = [x - 73.66, x - 58.42, x - 43.18]
    s.wire((xi[0] - 7.62, y - 5.08), (x - 10.16, y - 5.08)); s.label("VBAT", xi[0] - 7.62, y - 5.08, 180)
    for i, (k, v) in enumerate(((0, "10uF 25V"), (1, "10uF 25V"), (2, "100nF"))):
        if n == 1 and k == 0: continue
        C(s, c(k), v, xi[i], y); s.wire((xi[i], y - 5.08), (xi[i], y - 3.81)); s.gnd(xi[i], y + 3.81); s.dot((xi[i], y - 5.08))
    s.wire((x - 10.16, y), (x - 13.97, y)); s.label(en, x - 13.97, y, 180, en.startswith("SERVO"))
    s.wire((x - 10.16, y + 2.54), (x - 26.67, y + 2.54), (x - 26.67, y + 12.7)); s.wire((x - 10.16, y + 5.08), (x - 15.24, y + 5.08), (x - 15.24, y + 12.7))
    C(s, c(3), "10nF", x - 15.24, y + 16.51); s.gnd(x - 15.24, y + 20.32)
    R(s, r(0), "30.1k" if big else "49.9k", x - 26.67, y + 16.51); C(s, c(4), "4.7nF", x - 26.67, y + 24.13); s.gnd(x - 26.67, y + 27.94)
    s.wire((x - 26.67, y + 10.16), (x - 38.1, y + 10.16), (x - 38.1, y + 12.7)); s.dot((x - 26.67, y + 10.16)); C(s, c(5), "39pF", x - 38.1, y + 16.51); s.gnd(x - 38.1, y + 20.32)
    s.wire((x + 10.16, y - 5.08), (x + 15.24, y - 5.08)); C(s, c(6), "100nF", x + 19.05, y - 5.08, 90, refat=(-3, -5), valat=(-3, -3)); s.wire((x + 22.86, y - 5.08), (x + 22.86, y))
    s.wire((x + 10.16, y), (x + 41.91, y)); s.label(f"SW{n}", x + 33.02, y, 0, False)
    DS(s, f"D{n+1}", x + 29.21, y + 3.81, 270); s.gnd(x + 29.21, y + 7.62); s.dot((x + 22.86, y), (x + 29.21, y))
    s.sym("Device:L", f"L{n}", "6.8uH", x + 45.72, y, 90, "Inductor_SMD:L_Bourns_SRP7028A_7.3x6.6mm", None, {"Manufacturer": "Bourns", "MPN": "SRP7028A-6R8M"}, refat=(-2, -3), valat=(-2, 3))
    x0 = x + 58.42; s.wire((x + 49.53, y), (x0 + 71.12, y)); s.label(out, x0 + 71.12, y, 0)
    s.wire((x0, y), (x0, y + 2.54)); R(s, r(1), "10k", x0, y + 6.35); R(s, r(2), rb, x0, y + 16.51); s.wire((x0, y + 10.16), (x0, y + 12.7)); s.gnd(x0, y + 20.32)
    s.wire((x0, y + 11.43), (x0 - 7.62, y + 11.43)); s.label(f"FB{n}", x0 - 7.62, y + 11.43, 180, False); s.wire((x + 10.16, y + 5.08), (x + 13.97, y + 5.08)); s.label(f"FB{n}", x + 13.97, y + 5.08, 0, False)
    for i, k in enumerate((7, 8)): C(s, c(k), "22uF 25V", x0 + 12.7 + i * 15.24, y + 6.35); s.wire((x0 + 12.7 + i * 15.24, y), (x0 + 12.7 + i * 15.24, y + 2.54)); s.gnd(x0 + 12.7 + i * 15.24, y + 10.16)
    if n > 1: CP(s, c(9), x0 + 43.18, y + 6.35); s.wire((x0 + 43.18, y), (x0 + 43.18, y + 2.54)); s.gnd(x0 + 43.18, y + 10.16)
    s.dot((x0, y), (x0, y + 11.43), (x0 + 12.7, y), (x0 + 27.94, y), (x0 + 43.18, y), (x0 + 60.96, y))
    R(s, r(3), "1k", x0 + 60.96, y + 6.35); s.wire((x0 + 60.96, y), (x0 + 60.96, y + 2.54))
    s.sym("Device:LED", led, "Green", x0 + 60.96, y + 13.97, 90, "LED_SMD:LED_0805_2012Metric_Pad1.15x1.40mm_HandSolder", None, {"Manufacturer": "Lite-On", "MPN": "LTST-C171GKT"}, refat=(3.5, -1), valat=(3.5, 1)); s.gnd(x0 + 60.96, y + 17.78)
buck(1, 63.5, "5 V for the brains and the speaker amplifier", "EN5", "1.91k", "+5V", 10, "D7")
buck(2, 137.16, "6 V for the right leg and right flipper (4 servos)", "SERVO_PWR_EN", "1.54k", "6V_RIGHT", 20, "D8")
buck(3, 210.82, "6 V for the left leg, left flipper and head (5 servos)", "SERVO_PWR_EN", "1.54k", "6V_LEFT", 30, "D9")
s.text("LOW BATTERY CUT-OFF\nStarts above about 6.2 V, stops below about 5.9 V.\nWhen this rail stops, the brain and servos stop too.", 262, 85)
R(s, "R40", "100k", 270.51, 106.68); s.label("VBAT", 270.51, 102.87, 90); R(s, "R41", "24.9k", 270.51, 116.84); s.wire((270.51, 110.49), (270.51, 113.03)); s.gnd(270.51, 120.65); s.dot((270.51, 111.76)); s.wire((270.51, 111.76), (276.86, 111.76)); s.label("EN5", 276.86, 111.76, 0, False)
s.text("SERVO POWER IS OFF BY DEFAULT\nR43 holds both 6 V converters off until\nthe brain drives SERVO_EN high.", 262, 150)
R(s, "R42", "1k", 279.4, 172.72, 90, {"1": "SERVO_EN"}, refat=(-2, -3), valat=(-2, 3)); s.wire((283.21, 172.72), (300.99, 172.72)); s.dot((290.83, 172.72)); R(s, "R43", "10k", 290.83, 179.07); s.wire((290.83, 172.72), (290.83, 175.26)); s.gnd(290.83, 182.88); s.label("SERVO_PWR_EN", 300.99, 172.72, 0)
S2.label_note = None

# ================= 3. brain and sensors =================
s = sheet("brain", "3. Brain, balance sensor, head cable and sound", 4); S3 = s
s.text("BODY BRAIN (plug-in XIAO ESP32S3)", 15, 14, 2.5, True)
s.text("Runs the walking policy. The XIAO makes the 3.3 V used by the sensor and servo bus.\nD10 and D11 let the battery and a USB cable both feed a brain without pushing current into each other.", 15, 20)
s.sym("penguin:XIAO_ESP32S3", "U4", "XIAO ESP32S3", 88.9, 55.88, 0, "penguin:XIAO_Socket",
      {"1": "SERVO_EN", "2": "VBAT_SENSE", "3": "IMU_INT", "4": None, "5": "IMU_SDA", "6": "IMU_SCL", "7": "BODY_TX", "14": "BRAIN_5V", "13": "GND", "12": "+3V3", "11": None, "10": "SERVO_RX", "9": "SERVO_TX", "8": "BODY_RX"},
      {"Manufacturer": "Seeed Studio", "MPN": "113991114"}, refat=(-5, -13), valat=(-5, 13))
DS(s, "D10", 170.18, 40.64, 180, {"2": "+5V", "1": "BRAIN_5V"}, refat=(-2, -4), valat=(-3, 4)); C(s, "C40", "10uF 25V", 200.66, 45.72, 0, {"1": "BRAIN_5V", "2": "GND"})
DS(s, "D11", 170.18, 58.42, 180, {"2": "+5V", "1": "HEAD_5V"}, refat=(-2, -4), valat=(-3, 4)); C(s, "C41", "100nF", 226.06, 45.72, 0, {"1": "+3V3", "2": "GND"})
s.text("BALANCE SENSOR (plug-in GY-521, I2C address 0x68)", 15, 82, 2, True)
s.sym("penguin:GY-521", "U5", "GY-521", 60.96, 106.68, 0, "penguin:GY-521", {"1": "+3V3", "2": "GND", "3": "IMU_SCL", "4": "IMU_SDA", "5": None, "6": None, "7": None, "8": "IMU_INT"}, {"Manufacturer": "Generic", "MPN": "GY-521"}, refat=(-4, -13), valat=(-4, 14))
s.text("I2C pull-up resistors are on the module.", 15, 125)
s.text("CABLE TO THE HEAD", 120, 82, 2, True)
s.sym("Connector_Generic:Conn_01x08", "J5", "Head cable", 180.34, 106.68, 0, "Connector_JST:JST_PH_B8B-PH-K_1x08_P2.00mm_Vertical", {"1": "HEAD_5V", "2": "GND", "3": "HEAD_RX", "4": "HEAD_TX", "5": "GND", "6": "I2S_BCLK", "7": "I2S_LRC", "8": "I2S_DIN"}, {"Manufacturer": "JST", "MPN": "B8B-PH-K-S"}, refat=(3, -6), valat=(3, -3))
R(s, "R50", "1k", 127, 101.6, 90, {"1": "BODY_TX", "2": "HEAD_RX"}, refat=(-2, -3), valat=(-2, 3)); R(s, "R51", "1k", 127, 111.76, 90, {"1": "BODY_RX", "2": "HEAD_TX"}, refat=(-2, -3), valat=(-2, 3))
s.text("R50 and R51 limit current when\none brain is on and the other is off.", 108, 118)
s.text("1 5V   2 GND   3 to head RX   4 from head TX\n5 GND   6 BCLK   7 LRC   8 DIN", 186, 107)
s.text("SPEAKER AMPLIFIER (plug-in MAX98357A)", 15, 135, 2, True)
s.sym("penguin:MAX98357A_Module", "U6", "MAX98357A module", 60.96, 160.02, 0, "penguin:MAX98357A_Module", {"1": "I2S_LRC", "2": "I2S_BCLK", "3": "I2S_DIN", "4": None, "5": None, "6": "GND", "7": "+5V"}, {"Manufacturer": "Generic", "MPN": "MAX98357A module"}, refat=(-4, -12), valat=(-8, 12))
C(s, "C42", "10uF 25V", 101.6, 160.02, 0, {"1": "+5V", "2": "GND"})
s.sym("power:PWR_FLAG", "#FLG401", "PWR_FLAG", 142.24, 153.67, 0, hide=True); s.wire((142.24, 153.67), (142.24, 156.21)); s.label("+5V", 142.24, 156.21, 270)
s.text("The head brain sends sound straight to the amplifier.\nThe speaker's two wires go to the module itself.", 80, 176)

# ================= 4. servos =================
s = sheet("servos", "4. Servo bus and servo plugs", 5); S4 = s
s.text("ONE-WIRE SERVO BUS", 15, 14, 2.5, True)
s.text("All smart servos share one signal wire. To send a 0, U7 pulls the wire low. To send a 1, U7 lets go and R61 pulls it high.\nThat way the brain and a servo can never fight over the wire. U8 listens and protects the brain from 5 V signals.\nThe brain hears its own messages, so the firmware throws that echo away.", 15, 20)
fpb = "Package_TO_SOT_SMD:SOT-23-5_HandSoldering"; pb = {"Manufacturer": "Texas Instruments", "MPN": "SN74LVC1G125DBVR"}
s.sym("74xGxx:74LVC1G125", "U7", "74LVC1G125", 76.2, 58.42, 0, fpb, {"1": "SERVO_TX", "2": "GND", "3": "GND", "5": "+3V3", "4": "BUS_DRV"}, dict(pb), refat=(3, -7), valat=(3, 6))
s.sym("74xGxx:74LVC1G125", "U8", "74LVC1G125", 200.66, 58.42, 0, fpb, {"1": "GND", "2": "SERVO_BUS", "3": "GND", "5": "+3V3", "4": "SERVO_RX"}, dict(pb), refat=(3, -7), valat=(3, 6))
R(s, "R60", "10k", 35.56, 55.88, 0, {"1": "+3V3", "2": "SERVO_TX"}); R(s, "R62", "33R", 129.54, 53.34, 90, {"1": "BUS_DRV", "2": "SERVO_BUS"}, refat=(-2, -3), valat=(-2, 3)); R(s, "R61", "1k", 157.48, 63.5, 0, {"1": "+3V3", "2": "SERVO_BUS"})
C(s, "C50", "100nF", 109.22, 68.58, 0, {"1": "+3V3", "2": "GND"}); C(s, "C51", "100nF", 243.84, 63.5, 0, {"1": "+3V3", "2": "GND"})
s.text("SMART SERVO PLUGS   pin 1 GND, pin 2 power, pin 3 signal", 15, 88, 2, True)
PLUGS = [("J10", "Right hip roll", "RIGHT"), ("J11", "Right hip pitch", "RIGHT"), ("J12", "Right ankle", "RIGHT"), ("J13", "Right flipper", "RIGHT"),
         ("J14", "Left hip roll", "LEFT"), ("J15", "Left hip pitch", "LEFT"), ("J16", "Left ankle", "LEFT"), ("J17", "Left flipper", "LEFT"), ("J18", "Head", "LEFT")]
for i, (ref, nm, side) in enumerate(PLUGS):
    leg = ref not in ("J13", "J17", "J18"); x, y = (45.72 + 63.5 * (i % 4), 104.14 + 22.86 * (i // 4)) if i < 8 else (45.72, 149.86)
    s.sym("Connector_Generic:Conn_01x03", ref, nm, x, y, 0, "Connector_Molex:Molex_SPOX_" + ("5268-03A_1x03_P2.50mm_Horizontal" if leg else "5267-03A_1x03_P2.50mm_Vertical"),
          {"1": "GND", "2": f"6V_{side}", "3": "SERVO_BUS"}, {"Manufacturer": "Molex", "MPN": "0022057035" if leg else "0022035035"}, refat=(3, -2), valat=(3, 0.5))
s.text("Leg plugs lie flat and face the sides, because the flipper servos sit just above them.\nFlipper and head plugs stand upright near the middle.", 90, 146)
TP(s, "TP6", "SERVO_BUS", 45.72, 182.88)
for i in range(4): s.sym("Mechanical:MountingHole", f"H{i+1}", "M2.5", 66.04 + 12.7 * i, 185.42, 0, "MountingHole:MountingHole_2.7mm_M2.5", bom=False, refat=(-2, -4), valat=(-2, 4))

# ---------- root ----------
r = Sheet(L, P, "Micro Penguin body board", 1, P, root)
r.text("MICRO PENGUIN BODY BOARD", 20, 18, 4, True)
r.text("Read the sheets in order: power comes in, is converted, feeds the brain, and the brain moves the servos.\nSignals with the same name in a flag-shaped label are connected, even across sheets.", 20, 27, 2)
r.text("Battery 6.6 to 8.4 V  >  fuse, protection, switch  >  5 V for brains and sound, 6 V right, 6 V left\nHead brain (camera, microphone, voice)  <  cable  >  body brain (walking)  >  servo bus  >  legs", 20, 150, 2)
ex = []
for i, sh in enumerate((S1, S2, S3, S4)):
    x, y = 25 + 125 * (i % 2), 50 + 45 * (i // 2); f = f"{sh.name}.kicad_sch"; sh.write(OUT / f)
    ex.append(f'\t(sheet (at {x} {y}) (size 95 28) (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no) (stroke (width 0.2) (type solid)) (fill (color 235 245 255 1)) (uuid "{uid("sheet", sh.name)}")\n'
              f'\t\t(property "Sheetname" "{esc(sh.title)}" (at {x} {y-1} 0) (effects (font (size 2 2)) (justify left bottom)))\n\t\t(property "Sheetfile" "{f}" (at {x} {y+29} 0) (effects (font (size 1.27 1.27)) (justify left top)))\n'
              f'\t\t(instances (project "{P}" (path "/{root}" (page "{sh.page}"))))\n\t)\n')
import json
pro = OUT / f"{P}.kicad_pro"
rules = {"min_clearance": .2, "min_copper_edge_clearance": .3, "min_track_width": .2, "min_via_diameter": .6, "min_through_hole_diameter": .3, "min_hole_to_hole": .25, "min_hole_clearance": .25, "min_text_height": .8, "min_text_thickness": .1,
         "min_resolved_spokes": 1}      # every ground pin also joins the solid inner plane, so one spoke on the outer layers is enough
pro.write_text(json.dumps({"board": {"design_settings": {"rules": rules}}, "meta": {"filename": pro.name, "version": 3}, "net_settings": {"classes": [{"name": "Default", "clearance": .2, "track_width": .25, "via_diameter": .7, "via_drill": .35}], "meta": {"version": 4}}, "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []}, "sheets": [], "text_variables": {}}, indent=2))
r.write(OUT / f"{P}.kicad_sch", "".join(ex))
