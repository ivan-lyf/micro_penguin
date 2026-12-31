#!/usr/bin/env python3
"""Writes the module footprints and the one for the 5 A converter chip. Usage: python3 make_footprints.py <output dir> [KiCad footprints folder]"""
import sys, uuid
from pathlib import Path
D = Path(sys.argv[1]) / "penguin.pretty"; D.mkdir(parents=True, exist_ok=True)
NS = uuid.UUID("5b0b7c1e-7c5e-4a63-9a0f-0a6d5e9c1a12")
def fp(name, desc, pads, body, extra="", ref=(0, 0)):
    n = [0]
    def u(): n[0] += 1; return uuid.uuid5(NS, f"{name}{n[0]}")
    x0, y0, x1, y1 = body
    def rect(b, layer, w): return f'\t(fp_rect (start {b[0]:.2f} {b[1]:.2f}) (end {b[2]:.2f} {b[3]:.2f}) (stroke (width {w}) (type solid)) (fill no) (layer "{layer}") (uuid "{u()}"))'
    o = [f'(footprint "{name}"\n\t(version 20241229)\n\t(generator "make_footprints")\n\t(layer "F.Cu")\n\t(descr "{desc}")\n\t(attr through_hole)',
         f'\t(property "Reference" "REF**" (at {ref[0]} {ref[1]} 0) (layer "F.SilkS") (uuid "{u()}") (effects (font (size 1 1) (thickness 0.15))))',
         f'\t(property "Value" "{name}" (at 0 {y1+1.2:.2f} 0) (layer "F.Fab") (uuid "{u()}") (effects (font (size 1 1) (thickness 0.15))))',
         *[f'\t(fp_line (start {a:.2f} {b:.2f}) (end {c:.2f} {d:.2f}) (stroke (width 0.15) (type solid)) (layer "F.SilkS") (uuid "{u()}"))' for X, sx in ((x0, 1), (x1, -1)) for Y, sy in ((y0, 1), (y1, -1)) for a, b, c, d in ((X, Y, X + sx * 1.5, Y), (X, Y, X, Y + sy * 1.5))],
         rect(body, "F.Fab", .1)]
    # the module stands above the board, so only its pin rows claim space; low parts may sit underneath
    for cx in ({p[1] for p in pads} if name == "XIAO_Socket" else {None}):
        q = [p for p in pads if cx is None or p[1] == cx]; o.append(rect((min(p[1] for p in q) - 1.05, min(p[2] for p in q) - 1.05, max(p[1] for p in q) + 1.05, max(p[2] for p in q) + 1.05), "F.CrtYd", .05))
    for num, x, y, lab, lx, ly in pads:
        o.append(f'\t(pad "{num}" thru_hole {"rect" if num == "1" else "circle"} (at {x:.2f} {y:.2f}) (size 1.7 1.7) (drill 1.0) (layers "*.Cu" "*.Mask") (uuid "{u()}"))')
        if lab: o.append(f'\t(fp_text user "{lab}" (at {x+lx:.2f} {y+ly:.2f} {90 if ly else 0}) (layer "B.SilkS") (uuid "{u()}") (effects (font (size 0.9 0.9) (thickness 0.14)) (justify mirror)))')
    o.append(extra.replace("UUID", str(u()))); o.append(")\n"); (D / f"{name}.kicad_mod").write_text("\n".join(o))
# XIAO: two 7-pin rows 15.24 mm apart, USB-C at the top, board 17.8 x 21 mm
L = ["D0", "D1", "D2", "D3", "D4", "D5", "D6"]; R = ["D7", "D8", "D9", "D10", "3V3", "GND", "5V"]
p = [(str(i + 1), -7.62, -7.62 + 2.54 * i, L[i], 2.2, 0) for i in range(7)] + [(str(i + 8), 7.62, 7.62 - 2.54 * i, R[i], -2.4, 0) for i in range(7)]
fp("XIAO_Socket", "Seeed XIAO on two 1x7 2.54mm sockets, rows 15.24mm apart, USB-C at top", p, (-8.9, -10.5, 8.9, 10.5),
   '\t(fp_text user "USB" (at 0 -8.9 0) (layer "B.SilkS") (uuid "UUID") (effects (font (size 1 1) (thickness 0.15)) (justify mirror)))', ref=(0, -2.5))
# Seen from the component side with the header at the top, pin 1 is on the RIGHT for both modules below.
# Checked against other published GY-521 footprints and Adafruit's own MAX98357A board file.
g = ["VCC", "GND", "SCL", "SDA", "XDA", "XCL", "AD0", "INT"]
fp("GY-521", "GY-521 MPU-6050 module, 8-pin 2.54mm header on the long edge. Module outline varies slightly by maker", [(str(i + 1), 8.89 - 2.54 * i, 0, g[i], 0, 2.7) for i in range(8)], (-10.5, -1.5, 10.5, 14.5), ref=(0, 8))
a = ["LRC", "BCLK", "DIN", "GAIN", "SD", "GND", "VIN"]
fp("MAX98357A_Module", "MAX98357A I2S amplifier module, 7-pin 2.54mm header. Check the pin labels against the module before soldering", [(str(i + 1), 7.62 - 2.54 * i, 0, a[i], 0, 3.0) for i in range(7)], (-9.5, -1.5, 9.5, 17), ref=(0, 9))
# The 5 A converter chip has a metal pad underneath. The 1.5 mm plated hole lets you solder that pad by hand from the back.
# The pad is numbered 7 because it is ground, like pin 7. The 3 A chip without the pad fits on the same pads.
if len(sys.argv) > 2:
    import re
    t = (Path(sys.argv[2]) / "Package_SO.pretty/SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.3mm.kicad_mod").read_text(); name = "SOIC-8_PadUnderneath"
    t = t.replace('footprint "SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.3mm"', f'footprint "{name}"').replace('"SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.3mm"', f'"{name}"').replace('(pad "9"', '(pad "7"')
    t = re.sub(r'\n\t\(pad "" smd.*?\n\t\)', "", t, flags=re.S)
    hole = f'\t(pad "7" thru_hole circle (at 0 0) (size 2.4 2.4) (drill 1.5) (layers "*.Cu" "B.Mask") (zone_connect 1) (uuid "{uuid.uuid5(NS, name)}"))\n'
    i = t.index("\t(model"); (D / f"{name}.kicad_mod").write_text(t[:i] + hole + t[i:])
