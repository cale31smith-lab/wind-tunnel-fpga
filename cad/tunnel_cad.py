"""
tunnel_cad.py - parametric STL generator for the ECE 287 desktop wind tunnel.

Every part is built along +Z in FLOW direction (upstream at z = 0) and exported
already oriented for printing on a Flashforge AD5X (220 x 220 x 220 mm):
  - ducts print upstream-end down (socket on the bed, plain spigot on top)
  - the fan mount prints plate-down (flipped)
  - saddles and the honeycomb print flat

Joints: each part's plain downstream end (spigot) slides 11.5 mm into the next
part's upstream socket (0.3 mm clearance per side). Screens are trapped between
the spigot end and the socket shoulder. Seal joints with tape. No hardware.

Run:  python tunnel_cad.py          (writes ./stl/*.stl + ./parts.json)
Edit the PARAMETERS block to change the design (e.g. TEST = 60 for a faster,
smaller test section).
"""
import json
import math
import os
import numpy as np
from manifold3d import Manifold, Mesh

# =============================== PARAMETERS (mm) ===============================
S = 130.0          # settling chamber inside width (square)  [rev D: was 150 (B), 180 (A)]
TEST = 60.0        # test section inside width (square)  [rev D: was 70]
FAN_BORE = 116.0   # diffuser exit / fan mount bore diameter
FAN_FRAME = 120.0  # Noctua NF-P12 frame
FAN_HOLE = 105.0   # fan bolt-hole spacing (square)
FAN_DEPTH = 25.0

T_BIG = 1.6        # wall: inlet, screen section, contraction, fan mount
T_SMALL = 1.2      # wall: test section, diffusers
T_SOCK = 1.6       # socket wall
CLR = 0.3          # socket clearance per side
L_SOCK = 12.0      # socket depth
L_SPIG = 11.5      # spigot length (0.5 mm left for a screen)

LIP_R = 12.0       # bellmouth lip radius (rev A/B inlet, kept for reference)
# --- rev C inlet: flat-bottom flanged bellmouth, thicker walls, no sacrificial base ---
T_INLET = 2.4      # inlet body wall = 6 perimeters at 0.4 mm nozzle (spigot stays 1.6 to fit the socket)
LIP_R_C = 20.0     # lip arc radius
LIP_ARC_DEG = 45.0 # arc is cut at 45 deg so no surface overhangs more than 45 deg
FLANGE = 14.0      # flange reaches 14 mm beyond the bore wall (flat ring on the bed)
FLANGE_T = 3.0     # flat flange thickness before the 45 deg chamfer
WIN_H = 40.0       # test-section window height (rev D: was 50, leaves 10 mm of wall above/below inside)
L_INLET = 110.0
L_SCREEN = 40.0
L_CONTR = 140.0    # [rev D: was 160 (B), 190 (A); keeps L/S ~1.07]
L_TEST = 190.0
DIFF_HALF_DEG = 5.6  # [rev B: was 3.5; one-piece diffuser]
L_MOUNT = 20.0
PLATE_T = 5.0

HONEY_CELL = 8.0   # hex pitch, across flats
HONEY_WALL = 0.5
HONEY_L = 48.0
HONEY_CLR = 0.5    # total clearance in the inlet

CORNER_R = 4.0     # inside corner radius, square sections
AXIS_H = 110.0     # tunnel axis height above the table (saddles)
SADDLE_T = 12.0    # saddle thickness
SEG = 12           # points per rounded corner
PRINT_MAX = 220.0

# =============================== geometry helpers ===============================
def ring(w, r, seg=SEG):
    """Rounded square of half-width w and corner radius r, CCW, 4*(seg+1) points."""
    r = min(max(r, 0.0), w - 0.05)
    c = w - r
    pts = []
    for cx, cy, a0 in ((c, c, 0), (-c, c, 90), (-c, -c, 180), (c, -c, 270)):
        for j in range(seg + 1):
            a = math.radians(a0 + 90.0 * j / seg)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def shell(inner, outer, seg=SEG):
    """Closed wall solid between an inner and an outer profile.
    inner/outer: lists of (z, w, r) with matching first and last z."""
    assert abs(inner[0][0] - outer[0][0]) < 1e-9 and abs(inner[-1][0] - outer[-1][0]) < 1e-9
    n = 4 * (seg + 1)
    verts, tris = [], []

    def add_surface(prof, flip):
        base = len(verts)
        for z, w, r in prof:
            for x, y in ring(w, r, seg):
                verts.append((x, y, z))
        for i in range(len(prof) - 1):
            for j in range(n):
                a = base + i * n + j
                b = base + i * n + (j + 1) % n
                c = base + (i + 1) * n + j
                d = base + (i + 1) * n + (j + 1) % n
                if flip:
                    tris.extend([(a, d, b), (a, c, d)])
                else:
                    tris.extend([(a, b, d), (a, d, c)])
        return base

    ob = add_surface(outer, False)
    ib = add_surface(inner, True)
    lo_o, lo_i = ob, ib
    hi_o, hi_i = ob + (len(outer) - 1) * n, ib + (len(inner) - 1) * n
    for j in range(n):
        j1 = (j + 1) % n
        tris.extend([(lo_o + j, lo_i + j, lo_o + j1), (lo_o + j1, lo_i + j, lo_i + j1)])   # bottom
        tris.extend([(hi_o + j, hi_o + j1, hi_i + j), (hi_o + j1, hi_i + j1, hi_i + j)])   # top
    m = Manifold(Mesh(vert_properties=np.array(verts, np.float32), tri_verts=np.array(tris, np.uint32)))
    if m.status().name != "NoError":
        raise RuntimeError(f"shell not manifold: {m.status()}")
    if m.volume() < 0:
        raise RuntimeError("shell inside-out")
    return m


def check_profiles(inner, outer, name):
    """Outer must enclose inner everywhere (sampled)."""
    def at(prof, z):
        for (z0, w0, r0), (z1, w1, r1) in zip(prof, prof[1:]):
            if z0 <= z <= z1 and z1 > z0:
                s = (z - z0) / (z1 - z0)
                return w0 + (w1 - w0) * s
        return prof[-1][1]
    zmin, zmax = inner[0][0], inner[-1][0]
    for k in range(401):
        z = zmin + (zmax - zmin) * k / 400
        if at(outer, z) - at(inner, z) < 0.39:
            raise RuntimeError(f"{name}: wall too thin at z={z:.1f}")


def smooth5(s):
    return s ** 3 * (10 - 15 * s + 6 * s * s)


def hole_y(x, z, d, length=40.0):
    """Cylinder along Y through a wall at (x, z)."""
    return Manifold.cylinder(length, d / 2, d / 2, 32, True).rotate([90, 0, 0]).translate([x, 0, z])


def duct(name, core_in, t, sock_from_t=None, spigot=True):
    """Build a duct part.
    core_in: inner profile (z, w, r) of the core starting at z = 0.
    t: wall thickness of this part.
    sock_from_t: wall thickness of the UPSTREAM part (adds a socket), or None.
    Returns (manifold, info)."""
    z_off = L_SOCK if sock_from_t is not None else 0.0
    core = [(z + z_off, w, r) for z, w, r in core_in]
    z_end = core[-1][0]
    inner, outer = [], []
    if sock_from_t is not None:
        z0, w0, r0 = core[0]
        wi = w0 + sock_from_t + CLR
        ri = r0 + sock_from_t + CLR
        inner += [(0.0, wi, ri), (z_off, wi, ri)]
        outer += [(0.0, wi + T_SOCK, ri + T_SOCK), (z_off, wi + T_SOCK, ri + T_SOCK)]
    if sock_from_t is None:
        inner += core
        outer += [(z, w + t, r + t) for z, w, r in core]
    else:
        # rev D.1: 45 deg collar from the socket's outer wall down to the core wall, so the core
        # wall's first layer sits ON the socket wall (no floating region in the slicer).
        w_sock_out = core[0][1] + sock_from_t + CLR + T_SOCK
        def core_at(z):
            for (z0, w0, r0), (z1, w1, r1) in zip(core, core[1:]):
                if z0 <= z <= z1 and z1 > z0:
                    f = (z - z0) / (z1 - z0)
                    return w0 + (w1 - w0) * f, r0 + (r1 - r0) * f
            return core[-1][1], core[-1][2]
        # rev D.2: inner shoulder is a 45 deg chamfer (no flat ledge) and the outer collar tapers at
        # 1:2, so every layer through the socket-to-wall transition sits fully on the layer below.
        COLLAR_SLOPE = 0.5
        w_in0 = core[0][1] + sock_from_t + CLR
        L_out = (w_sock_out - core[0][1] - t) / COLLAR_SLOPE
        L_in = (w_in0 - core[0][1])
        zs = sorted(set([z for z, _, _ in core] + [z_off + max(L_out, L_in) * k / 16 for k in range(17)]))
        zs = [z for z in zs if z_off <= z <= z_end]
        for z in zs:
            w, r = core_at(z)
            wi_z = max(w, w_in0 - (z - z_off))
            inner.append((z, wi_z, r + (wi_z - w)))
            wo = max(w + t, w_sock_out - COLLAR_SLOPE * (z - z_off))
            outer.append((z, wo, r + (wo - w)))
    if spigot:
        _, we, re_ = core[-1]
        inner.append((z_end + L_SPIG, we, re_))
        outer.append((z_end + L_SPIG, we + t, re_ + t))
    check_profiles(inner, outer, name)
    return shell(inner, outer), {"core_start": z_off, "core_end": z_end}


# =============================== parts ===============================
def inlet():
    R, t = LIP_R, T_BIG
    wc = S / 2 + R
    inner = []
    for k in range(25):                       # lip: quarter circle, mouth (z=0) -> straight
        a = math.radians(90 - 90 * k / 24)
        inner.append((R - R * math.sin(a), wc - R * math.cos(a), CORNER_R + R - R * math.cos(a)))
    inner.append((L_INLET, S / 2, CORNER_R))
    inner.append((L_INLET + L_SPIG, S / 2, CORNER_R))
    # outer: thick rounded rim with a 45 deg chamfer back to the wall (prints lip-down, no supports)
    outer = [(0.0, wc + t, CORNER_R + R + t), (t, wc + t, CORNER_R + R + t),
             (t + R, S / 2 + t, CORNER_R + t), (L_INLET + L_SPIG, S / 2 + t, CORNER_R + t)]
    check_profiles(inner, outer, "inlet")
    m = shell(inner, outer)
    # honeycomb stop ledge, 2 mm wide, chamfered underside
    zl = 48.0 + HONEY_L
    ledge = shell([(zl, S / 2, CORNER_R), (zl + 2, S / 2 - 2, CORNER_R), (zl + 4, S / 2 - 2, CORNER_R)],
                  [(zl, S / 2 + 0.6, CORNER_R + 0.6), (zl + 4, S / 2 + 0.6, CORNER_R + 0.6)])
    return m + ledge, {"core_start": 0.0, "core_end": L_INLET, "honey_z": (48.0, zl)}


def inlet_c():
    """Rev C inlet. Prints mouth-down on a flat ~8 mm wide flange ring (no cut-off base).
    Inner lip = 45 deg arc (R = LIP_R_C): no inner surface leans more than 45 deg.
    Outer = flat flange, 45 deg chamfer up to a 2.4 mm wall, 45 deg step down to a 1.6 mm spigot."""
    R, t = LIP_R_C, T_INLET
    a0 = math.radians(LIP_ARC_DEG)
    zl_end = R * math.sin(a0)                         # where the arc meets the straight bore
    inner = []
    for k in range(25):
        a = a0 * (1 - k / 24)                         # 45 deg at the mouth -> 0 at the bore
        z = zl_end - R * math.sin(a)
        dw = R * (1 - math.cos(a))
        inner.append((z, S / 2 + dw, CORNER_R + dw))
    inner.append((L_INLET, S / 2, CORNER_R))
    inner.append((L_INLET + L_SPIG, S / 2, CORNER_R))
    wF = S / 2 + FLANGE
    z_ch = FLANGE_T + (FLANGE - t)                    # 45 deg chamfer ends here
    z_step = L_INLET - 2.5                            # wall steps 2.4 -> 1.6 below the spigot so the socket rim clears
    outer = [(0.0, wF, CORNER_R + FLANGE), (FLANGE_T, wF, CORNER_R + FLANGE),
             (z_ch, S / 2 + t, CORNER_R + t), (z_step, S / 2 + t, CORNER_R + t),
             (z_step + (t - T_BIG), S / 2 + T_BIG, CORNER_R + T_BIG), (L_INLET + L_SPIG, S / 2 + T_BIG, CORNER_R + T_BIG)]
    check_profiles(inner, outer, "inlet_c")
    m = shell(inner, outer)
    zl = 48.0 + HONEY_L
    ledge = shell([(zl, S / 2, CORNER_R), (zl + 2, S / 2 - 2, CORNER_R), (zl + 4, S / 2 - 2, CORNER_R)],
                  [(zl, S / 2 + 0.6, CORNER_R + 0.6), (zl + 4, S / 2 + 0.6, CORNER_R + 0.6)])
    return m + ledge, {"core_start": 0.0, "core_end": L_INLET, "honey_z": (48.0, zl)}


def screen_section():
    m, info = duct("screen", [(0, S / 2, CORNER_R), (L_SCREEN, S / 2, CORNER_R)], T_BIG, sock_from_t=T_BIG)
    zc = info["core_start"] + L_SCREEN / 2
    m = m - hole_y(0, zc, 3.2).translate([0, S / 2, 0])          # static tap, top wall (+Y)
    return m, info


def contraction():
    prof = []
    for k in range(49):
        s = k / 48
        prof.append((s * L_CONTR, S / 2 - (S / 2 - TEST / 2) * smooth5(s), CORNER_R if s < 0.5 else CORNER_R - 1 * smooth5(2 * s - 1)))
    return duct("contraction", prof, T_BIG, sock_from_t=T_BIG)


def test_section(window=True):
    a = TEST / 2
    m, info = duct("test", [(0, a, 3.0), (L_TEST, a, 3.0)], T_SMALL, sock_from_t=T_BIG)
    z0 = info["core_start"]
    m = m - hole_y(0, z0 + 20, 3.2).translate([0, a, 0])         # wall tap (top)
    m = m - hole_y(0, z0 + 45, 4.2).translate([0, a, 0])         # pitot port (top)
    m = m - hole_y(0, z0 + 120, 5.2).translate([0, -a, 0])       # model sting (floor)
    if window:
        win = Manifold.cube([20, WIN_H, 150], True).translate([a + 5, 0, z0 + 95])   # +X side wall
        m = m - win
    return m, info


def diffuser_pieces():
    De = 2 * TEST / math.sqrt(math.pi)
    Ld = (FAN_BORE - De) / 2 / math.tan(math.radians(DIFF_HALF_DEG))
    n = max(1, math.ceil((Ld + L_SOCK + L_SPIG) / (PRINT_MAX - 5)))
    Lp = Ld / n
    out = []
    for k in range(n):
        prof = []
        for i in range(25):
            s = (k * Lp + Lp * i / 24) / Ld
            w = TEST / 2 + (FAN_BORE / 2 - TEST / 2) * s
            r = 3.0 + (FAN_BORE / 2 - 3.0) * s
            prof.append((Lp * i / 24, w, r))
        m, info = duct(f"diffuser{k}", prof, T_SMALL, sock_from_t=T_SMALL)
        out.append((m, info))
    return out, Ld, Lp


def fan_mount():
    w = FAN_BORE / 2
    m, info = duct("mount", [(0, w, w), (L_MOUNT, w, w)], T_BIG, sock_from_t=T_SMALL, spigot=False)
    zt = info["core_end"]
    plate = Manifold.cube([FAN_FRAME, FAN_FRAME, PLATE_T], True).translate([0, 0, zt + PLATE_T / 2 - 0.01])
    plate = plate - Manifold.cylinder(PLATE_T * 3, w, w, 128, True).translate([0, 0, zt])
    for sx in (-1, 1):
        for sy in (-1, 1):
            plate = plate - Manifold.cylinder(PLATE_T * 3, 2.25, 2.25, 24, True).translate([sx * FAN_HOLE / 2, sy * FAN_HOLE / 2, zt])
    m = m + plate
    info["plate_top"] = zt + PLATE_T
    return m, info


def honeycomb():
    side = S - HONEY_CLR
    block = Manifold.cube([side, side, HONEY_L], True).translate([0, 0, HONEY_L / 2])
    R_hole = (HONEY_CELL - HONEY_WALL) / math.sqrt(3)       # circumradius of each hex hole
    Rp = HONEY_CELL / math.sqrt(3)
    lim = side / 2 - 1.2                                   # keep a 1.2 mm frame
    cells = []
    for i in range(-60, 61):
        x = i * 1.5 * Rp
        if abs(x) - R_hole > lim:
            continue
        for j in range(-60, 61):
            y = j * HONEY_CELL + (HONEY_CELL / 2 if i % 2 else 0)
            if abs(y) - HONEY_CELL / 2 > lim:
                continue
            cells.append(Manifold.cylinder(HONEY_L + 2, R_hole, R_hole, 6, False).translate([x, y, -1]))
    # partial cells at the edge are cut too; only a 1.2 mm frame is left solid
    inner = Manifold.cube([2 * lim, 2 * lim, HONEY_L + 4], True).translate([0, 0, HONEY_L / 2])
    holes = Manifold.compose(cells) ^ inner
    return block - holes, {"cells": len(cells)}


def saddle(name, half_out, corner_r, cup):
    """U-saddle: printed flat, 20 mm thick, holds a section of half-width half_out at AXIS_H."""
    width = 2 * half_out + 16
    top = AXIS_H - half_out + cup
    block = Manifold.cube([width, top, SADDLE_T], False).translate([-width / 2, 0, 0])
    pts = ring(half_out + 0.3, corner_r + 0.3, SEG)
    cut = _cross(pts).extrude(30).translate([0, AXIS_H, -5])
    return block - cut, {}


def _cross(pts):
    from manifold3d import CrossSection
    return CrossSection([pts])


# =============================== export ===============================
def to_print(m, flip=False):
    """Center on the bed, sit on z = 0."""
    if flip:
        m = m.rotate([180, 0, 0])
    lo, hi = np.array(m.bounding_box()[:3]), np.array(m.bounding_box()[3:])
    return m.translate([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])


def write_stl(m, path):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    f = np.asarray(mesh.tri_verts).astype(np.int64)
    tri = v[f]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    nrm = (nrm / np.where(ln == 0, 1, ln)).astype(np.float32)
    rec = np.zeros(len(f), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = nrm, tri
    with open(path, "wb") as fh:
        fh.write(b"ECE287 desktop wind tunnel".ljust(80, b" "))
        fh.write(np.uint32(len(f)).tobytes())
        fh.write(rec.tobytes())


def build(outdir="stl"):
    os.makedirs(outdir, exist_ok=True)
    parts = []
    placed = []                         # (name, manifold in flow coordinates, z offset) for the assembly preview

    def add(fname, title, m, info, z_global, flip=False, orient="", place=True, extra=None):
        pm = to_print(m, flip)
        write_stl(pm, os.path.join(outdir, fname))
        lo, hi = np.array(pm.bounding_box()[:3]), np.array(pm.bounding_box()[3:])
        size = (hi - lo).round(1).tolist()
        parts.append({"file": fname, "title": title, "size_xyz_mm": size,
                      "fits": bool(max(size) <= PRINT_MAX), "volume_cm3": round(pm.volume() / 1000, 1),
                      "grams_pla": round(pm.volume() / 1000 * 1.24), "tris": pm.num_tri(),
                      "genus": pm.genus(), "orient": orient, **(extra or {})})
        if place:
            placed.append((fname, m, z_global))

    z = 0.0
    m, info = inlet_c()
    add("01_inlet.stl", "Inlet bellmouth + settling chamber (flanged, 2.4 mm wall)", m, info, z, orient="Flat flange down. No supports. 6 wall loops.")
    hz = info["honey_z"]
    z_next = z + info["core_end"]

    hm, hinfo = honeycomb()
    add("02_honeycomb.stl", "Honeycomb insert", hm, hinfo, hz[0], orient="Flat. 1 wall line, 0 % infill, 'detect thin walls' on.",
        extra={"cells": hinfo["cells"]})

    m, info = screen_section()
    add("03_screen_section.stl", "Screen section", m, info, z_next, orient="Socket (wider end) down.")
    z_next += info["core_end"]

    m, info = contraction()
    add("04_contraction.stl", "Contraction", m, info, z_next, orient="Wide (socket) end down. No supports.")
    z_next += info["core_end"]

    m, info = test_section(window=True)
    add("05_test_section_window.stl", f"Test section, 150 x {WIN_H:.0f} mm window", m, info, z_next, orient="Socket end down. Window bridge is 40 mm.")
    ms, _ = test_section(window=False)
    add("05b_test_section_solid.stl", "Test section, no window (print in clear PETG)", ms, info, z_next, orient="Socket end down.", place=False)
    z_test = z_next
    z_next += info["core_end"]

    pieces, Ld, Lp = diffuser_pieces()
    for k, (m, info) in enumerate(pieces):
        fn = "06_diffuser.stl" if len(pieces) == 1 else f"0{6 + k}_diffuser_{'ABC'[k]}.stl"
        tl = "Diffuser (one piece)" if len(pieces) == 1 else f"Diffuser {'ABC'[k]} ({k + 1} of {len(pieces)})"
        add(fn, tl, m, info, z_next, orient="Socket (narrow) end down.")
        z_next += info["core_end"]

    m, info = fan_mount()
    idx = 6 + len(pieces)
    add(f"{idx:02d}_fan_mount.stl", "Fan mount (105 x 105 mm bolt pattern)", m, info, z_next, flip=True, orient="Plate down (file is already flipped).")
    z_fan = z_next + info["plate_top"]

    sad = [("saddle_inlet", S / 2 + T_INLET, CORNER_R + T_INLET, 40, 60.0),
           ("saddle_test", TEST / 2 + T_SMALL, 3.0 + T_SMALL, 20, z_test + L_SOCK + 140),
           ("saddle_fan", FAN_FRAME / 2, 1.0, 15, z_fan + 2.5)]
    for k, (nm, h, r, cup, zpos) in enumerate(sad):
        m, _ = saddle(nm, h, r, cup)
        add(f"{idx + 1 + k:02d}_{nm}.stl", f"Stand saddle ({nm.split('_')[1]})", m, {}, zpos, orient="Flat (12 mm tall). 15 % infill.", place=False)

    summary = {"parts": parts, "overall_length_mm": round(z_fan + FAN_DEPTH, 1), "diffuser_length_mm": round(Ld, 1),
               "diffuser_pieces": len(pieces), "contraction_ratio": round((S / TEST) ** 2, 2),
               "params": {k: v for k, v in globals().items() if k.isupper() and isinstance(v, (int, float))}}
    with open("parts.json", "w") as fh:
        json.dump(summary, fh, indent=2)
    return summary, placed, z_fan


if __name__ == "__main__":
    s, _, _ = build()
    for p in s["parts"]:
        print(f"{p['file']:34s} {str(p['size_xyz_mm']):26s} fits={p['fits']!s:5s} {p['grams_pla']:4d} g  genus={p['genus']}")
    print("overall length", s["overall_length_mm"], "mm; diffuser", s["diffuser_length_mm"], "mm in", s["diffuser_pieces"], "pieces")
