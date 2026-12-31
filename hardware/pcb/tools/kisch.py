"""Small helper that writes KiCad 9 schematic files. Used by make_schematic.py."""
import re, uuid, math
from pathlib import Path
NS = uuid.UUID("5b0b7c1e-7c5e-4a63-9a0f-0a6d5e9c1a11")
def uid(*k): return str(uuid.uuid5(NS, "|".join(map(str, k))))
def esc(s): return str(s).replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n")

class Libs:
    def __init__(s, *dirs): s.dirs = [Path(d) for d in dirs]; s.cache = {}
    def _file(s, lib):
        if lib not in s.cache:
            p = next(d / f"{lib}.kicad_sym" for d in s.dirs if (d / f"{lib}.kicad_sym").exists())
            s.cache[lib] = {m[1]: m[0] for m in re.finditer(r'^\t\(symbol "([^"]+)".*?^\t\)', p.read_text(), re.S | re.M)}
        return s.cache[lib]
    def block(s, lid):
        lib, n = lid.split(":"); b = s._file(lib)[n]
        e = re.search(r'\(extends "([^"]+)"', b)
        if e:                      # flatten a derived symbol onto its parent
            p = s._file(lib)[e[1]].replace(f'(symbol "{e[1]}_', f'(symbol "{n}_')
            props = {m[1]: m[0] for m in re.finditer(r'^\t\t\(property "([^"]+)".*?^\t\t\)', b, re.S | re.M)}
            p = re.sub(r'^\t\t\(property "([^"]+)".*?^\t\t\)', lambda m: props.pop(m[1], m[0]), p, flags=re.S | re.M)
            if props:              # properties only the derived symbol has
                p = p.replace(f'\t\t(symbol "{n}_', "\n".join(props.values()) + f'\n\t\t(symbol "{n}_', 1)
            b = p.replace(f'(symbol "{e[1]}"', f'(symbol "{n}"', 1)
        return b.replace(f'(symbol "{n}"', f'(symbol "{lid}"', 1)
    def pins(s, lid):
        return {m[4]: (float(m[1]), float(m[2]), int(m[3])) for m in re.finditer(
            r'\(pin \w+ \w+\s+\(at ([-\d.]+) ([-\d.]+) (\d+)\).*?\(number "([^"]*)"', s.block(lid), re.S)}

class Sheet:
    def __init__(s, libs, name, title, page, project, root, paper="A4"):
        s.l = libs; s.name = name; s.title = title; s.page = page; s.project = project; s.paper = paper
        s.uuid = uid("file", name); s.root = root; s.items = []; s.used = {}; s.n = 0; s.segs = []; s.pts = {}
        s.path = f"/{root}" if name == project else f"/{root}/{uid('sheet', name)}"
        s.parts = []
    def _id(s): s.n += 1; return uid(s.name, s.n)
    def wire(s, *pts):
        for (a, b), (c, d) in zip(pts, pts[1:]):
            s.segs.append(tuple(round(v, 2) for v in (a, b, c, d)))
    def dot(s, *pts): pass         # junction dots are worked out in _wires()
    def _wires(s):
        """Split wires wherever a pin or another wire's end touches them, then add junction dots."""
        ends = set(s.pts) | {p for a, b, c, d in s.segs for p in ((a, b), (c, d))}; out = set(); cnt = dict(s.pts)
        for a, b, c, d in s.segs:
            on = sorted(p for p in ends if min(a, c) <= p[0] <= max(a, c) and min(b, d) <= p[1] <= max(b, d))
            for p, q in zip(on, on[1:]): out.add((p, q))
        for p, q in out:
            for e in (p, q): cnt[e] = cnt.get(e, 0) + 1
        w = [f'\t(wire (pts (xy {p[0]:.2f} {p[1]:.2f}) (xy {q[0]:.2f} {q[1]:.2f})) (stroke (width 0) (type default)) (uuid "{uid(s.name, "w", p, q)}"))' for p, q in sorted(out)]
        return w + [f'\t(junction (at {p[0]:.2f} {p[1]:.2f}) (diameter 0) (color 0 0 0 0) (uuid "{uid(s.name, "j", p)}"))' for p, n in sorted(cnt.items()) if n >= 3]
    def nc(s, a, b): s.items.append(f'\t(no_connect (at {a:.2f} {b:.2f}) (uuid "{s._id()}"))')
    def label(s, net, a, b, ang=0, glob=True):
        j = {0: "left", 90: "left", 180: "right", 270: "right"}[ang]
        k = "global_label" if glob else "label"; sh = "(shape passive) " if glob else ""
        s.items.append(f'\t({k} "{esc(net)}" {sh}(at {a:.2f} {b:.2f} {ang}) (effects (font (size 1.27 1.27)) (justify {j}{"" if glob else " bottom"})) (uuid "{s._id()}"))')
    def text(s, t, a, b, size=1.6, bold=False, w=None):
        s.items.append(f'\t(text "{esc(t)}" (exclude_from_sim no) (at {a:.2f} {b:.2f} 0) (effects (font (size {size} {size}){" (bold yes)" if bold else ""}) (justify left top)) (uuid "{s._id()}"))')
    def box(s, a, b, c, d):
        s.items.append(f'\t(rectangle (start {a:.2f} {b:.2f}) (end {c:.2f} {d:.2f}) (stroke (width 0.2) (type dash)) (fill (type none)) (uuid "{s._id()}"))')
    def pin(s, lid, num, x, y, rot=0):
        px, py, pa = s.l.pins(lid)[num]; r = math.radians(rot)
        return round(x + px * math.cos(r) - py * math.sin(r), 2), round(y - (px * math.sin(r) + py * math.cos(r)), 2), (pa + rot) % 360
    def sym(s, lid, ref, val, x, y, rot=0, fp="", nets=None, props=None, refat=None, valat=None, dnp=False, bom=True, board=True, stub=2.54, hide=False):
        s.used[lid] = 1; I = uid("sym", ref)
        pw = ref.startswith("#")
        ra = refat or (2.54, -1.27); va = valat or (2.54, 1.27)
        def prop(k, v, dx, dy, h=False):
            return (f'\t\t(property "{k}" "{esc(v)}" (at {x+dx:.2f} {y+dy:.2f} {(360-rot)%180 if False else (90 if rot in (90,270) and not pw else 0)}) (effects (font (size 1.27 1.27)) (justify left){" (hide yes)" if h else ""}))')
        o = [f'\t(symbol (lib_id "{lid}") (at {x:.2f} {y:.2f} {rot}) (unit 1) (exclude_from_sim no) (in_bom {"yes" if bom and not pw else "no"}) (on_board {"yes" if board else "no"}) (dnp {"yes" if dnp else "no"}) (uuid "{I}")',
             prop("Reference", ref, *ra, h=pw), prop("Value", val, *va, h=hide), prop("Footprint", fp, 0, 0, True), prop("Datasheet", (props or {}).pop("Datasheet", "") if props else "", 0, 0, True), prop("Description", "", 0, 0, True)]
        for k, v in (props or {}).items(): o.append(prop(k, v, 0, 0, True))
        for n in s.l.pins(lid):
            q = s.pin(lid, n, x, y, rot)[:2]
            if q not in [s.pin(lid, m, x, y, rot)[:2] for m in list(s.l.pins(lid))[:list(s.l.pins(lid)).index(n)]]: s.pts[q] = s.pts.get(q, 0) + 1
            o.append(f'\t\t(pin "{n}" (uuid "{uid(ref, n)}"))')
        o.append(f'\t\t(instances (project "{s.project}" (path "{s.path}" (reference "{ref}") (unit 1))))\n\t)')
        s.items.append("\n".join(o)); s.parts.append(ref)
        done = set()
        for n, net in (nets or {}).items():
            a, b, ang = s.pin(lid, n, x, y, rot)
            if (a, b) in done: continue
            done.add((a, b))
            if net is None: s.nc(a, b); continue
            dx, dy = {0: (-1, 0), 90: (0, 1), 180: (1, 0), 270: (0, -1)}[ang]
            e = (a + dx * stub, b + dy * stub); s.wire((a, b), e)
            if net == "GND" and dx == 0 and dy == 1: s.gnd(*e)
            else: s.label(net, *e, {(-1, 0): 180, (1, 0): 0, (0, 1): 270, (0, -1): 90}[(dx, dy)])
    def gnd(s, a, b):
        s.sym("power:GND", f"#PWR{s.page}{s.n:03d}", "GND", a, b, valat=(-1.8, 4.2), hide=False)
    def flag(s, a, b):
        s.sym("power:PWR_FLAG", f"#FLG{s.page}{s.n:03d}", "PWR_FLAG", a, b, valat=(-4, -4), hide=True)
    def write(s, path, extra=""):
        lib = "\n".join("\t\t" + s.l.block(k).strip().replace("\n", "\n\t") for k in s.used)
        inst = f'\t(sheet_instances (path "/" (page "1")))\n' if s.name == s.project else ""
        Path(path).write_text(f'(kicad_sch\n\t(version 20250114)\n\t(generator "eeschema")\n\t(generator_version "9.0")\n\t(uuid "{s.root if s.name == s.project else s.uuid}")\n\t(paper "{s.paper}")\n'
            f'\t(title_block (title "{esc(s.title)}") (date "2026-12-31") (rev "A") (company "Micro Penguin") (comment 1 "MIT licence"))\n'
            f'\t(lib_symbols\n{lib}\n\t)\n' + "\n".join(s._wires() + s.items) + "\n" + extra + inst + "\t(embedded_fonts no)\n)\n")
