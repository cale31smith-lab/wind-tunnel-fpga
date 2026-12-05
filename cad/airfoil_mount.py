"""Half-scale SD7037 test airfoil + glue-in tab + sting adapter for the rev D.1 tunnel (60 x 60 mm test section).
Tunnel frame for the assembly: x = flow, y = span (horizontal), z = up from the test-section floor (inside)."""
import numpy as np, math, json, sys
from manifold3d import Manifold, CrossSection
sys.path.insert(0, "/home/claude/tunnel_cad"); import tunnel_cad as tc

SCALE = 0.5
TE_MIN = 0.6          # printable trailing edge (mm)
SPAN = 76.2 * SCALE   # 38.1
TAB_T = 2.4           # tab thickness (span direction)
GAP = 2.6             # fork gap / pocket width
PIV_BELOW = 6.0       # pivot hole centre below the chord line
PIV_D = 3.2           # M3 clearance
TAB_R = 3.5           # rounded tab end around the pivot
CHEEK_T = 1.8
CHEEK_R = 4.0         # cheek top radius about the pivot (stays clear of the wing at any angle)
H_CHORD = tc.TEST / 2  # chord line on the tunnel centreline (30 mm above the floor)
M5_PILOT = 4.2        # M5 bolt self-taps into PLA

up = np.load("/home/claude/airfoil_in/upper.npy"); lo = np.load("/home/claude/airfoil_in/lower.npy")
c0 = 50.8
xs = 0.5 * (1 - np.cos(np.linspace(0, math.pi, 121))) * c0          # cosine spacing, dense at LE/TE
yu = np.interp(xs, up[:, 0], up[:, 1]); yl = np.interp(xs, lo[:, 0], lo[:, 1])
yu[0] = yl[0] = 0.5 * (yu[0] + yl[0])
yu[-1], yl[-1] = 0.156, -0.344                                          # exact TE from the STEP file
x = xs * SCALE; yu *= SCALE; yl *= SCALE; C = c0 * SCALE
# thicken the aft 40 % so the TE is TE_MIN thick (symmetric about the camber line)
te_now = yu[-1] - yl[-1]; add = (TE_MIN - te_now) / 2
s = np.clip((x / C - 0.6) / 0.4, 0, 1) ** 1.5
yu = yu + add * s; yl = yl - add * s
PROFILE = np.vstack([np.c_[x, yu], np.c_[x[::-1], yl[::-1]][1:-1]])
XP = 0.25 * C                                                          # pivot at quarter chord

def at(xq, arr): return float(np.interp(xq, x, arr))

def wing_print():
    """Wing in its own frame: profile in XY (x chord, y up from chord line), span along Z (prints standing on a tip)."""
    w = CrossSection([PROFILE[::-1].tolist()]).extrude(SPAN)   # CCW winding
    # blind glue pocket for the tab: opens on the lower surface at mid-span, quarter chord
    x0, x1 = XP - 3.15, XP + 3.15
    top = min(at(xx, yu) for xx in np.linspace(x0, x1, 15)) - 0.6
    pocket = Manifold.cube([x1 - x0, top + 5, GAP]).translate([x0, -5, SPAN / 2 - GAP / 2])
    return w - pocket, top

def tab_print(pocket_top):
    """Flat tab, XY = (chord, up), thickness TAB_T in Z. Glues into the pocket; pivot hole PIV_BELOW under the chord."""
    t_top = pocket_top - 0.15
    rect = CrossSection.square([6.0, t_top + PIV_BELOW]).translate([XP - 3.0, -PIV_BELOW])
    end = CrossSection.circle(TAB_R, 48).translate([XP, -PIV_BELOW])
    hole = CrossSection.circle(PIV_D / 2, 32).translate([XP, -PIV_BELOW])
    return ((rect + end) - hole).extrude(TAB_T), t_top

def adapter():
    """Sting adapter in tunnel frame. Sits on the floor, M5 bolt from under the floor self-taps into it."""
    zp = H_CHORD - PIV_BELOW                                            # 24.0
    base = Manifold.cylinder(4.0, 6.0, 6.0, 48)                          # round foot, d12, 4 mm
    post = Manifold.cube([8.0, 2 * CHEEK_T + GAP, 12.0 - 4.0], True).translate([0, 0, 8.0])
    cheek2d = (CrossSection.square([8.0, zp - 12.0]).translate([-4.0, 12.0]) + CrossSection.circle(CHEEK_R, 48).translate([0, zp]))
    cheek = cheek2d.extrude(CHEEK_T)                                    # XY plane -> rotate so it stands in x-z
    cheek = cheek.rotate([90, 0, 0])                                     # now spans y in [-CHEEK_T, 0]
    c1 = cheek.translate([0, -GAP / 2, 0]); c2 = cheek.translate([0, GAP / 2 + CHEEK_T, 0])
    a = base + post + c1 + c2
    a -= Manifold.cylinder(10.0, M5_PILOT / 2, M5_PILOT / 2, 32)          # blind pilot from the bottom
    a -= Manifold.cylinder(20, PIV_D / 2, PIV_D / 2, 32).rotate([90, 0, 0]).translate([0, 10, zp])
    return a, zp

def wing_in_tunnel(wing, alpha_deg):
    """Place the printed wing in tunnel coordinates at angle of attack alpha (nose up +)."""
    m = wing.rotate([90, 0, 0])                    # profile y -> tunnel z, span z -> tunnel -y
    m = m.translate([-XP, SPAN / 2, PIV_BELOW])     # pivot to origin
    m = m.rotate([0, alpha_deg, 0])                # nose up (+)
    return m.translate([0, 0, H_CHORD - PIV_BELOW])

def tab_in_tunnel(tab, alpha_deg):
    m = tab.rotate([90, 0, 0]).translate([-XP, TAB_T / 2, PIV_BELOW])
    return m.rotate([0, alpha_deg, 0]).translate([0, 0, H_CHORD - PIV_BELOW])


# ---------------- rev 2 sting adapter (Dec 4): stronger foot, longer solid column ----------------
FOOT_D2, FOOT_H2 = 16.0, 5.0          # wider, thicker foot
COL_D2, COL_TOP2 = 12.0, 16.0         # solid round column up to 16 mm (was a 6 mm-wide post to 12 mm)
CHEEK_T2 = 2.4                        # thicker fork walls
M5_PILOT2, M5_DEPTH2 = 4.6, 12.0      # threads in by hand; 4 mm of solid plastic left above the hole

def adapter_v2():
    zp = H_CHORD - PIV_BELOW                                            # pivot stays at 24 mm
    foot = Manifold.cylinder(FOOT_H2, FOOT_D2 / 2, FOOT_D2 / 2, 64)
    col = Manifold.cylinder(COL_TOP2 - FOOT_H2, COL_D2 / 2, COL_D2 / 2, 64).translate([0, 0, FOOT_H2])
    cheek2d = (CrossSection.square([8.0, zp - COL_TOP2 + 0.01]).translate([-4.0, COL_TOP2 - 0.01])
               + CrossSection.circle(CHEEK_R, 48).translate([0, zp]))
    cheek = cheek2d.extrude(CHEEK_T2).rotate([90, 0, 0])
    c1 = cheek.translate([0, -GAP / 2, 0]); c2 = cheek.translate([0, GAP / 2 + CHEEK_T2, 0])
    a = foot + col + c1 + c2
    a -= Manifold.cylinder(M5_DEPTH2, M5_PILOT2 / 2, M5_PILOT2 / 2, 32)
    a -= Manifold.cylinder(30, PIV_D / 2, PIV_D / 2, 32).rotate([90, 0, 0]).translate([0, 15, zp])
    return a, zp
