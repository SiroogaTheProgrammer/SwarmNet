"""STX printable parts in build123d: the 80 cm single-motor test aircraft (TWX layout, smaller).

The wing, tail and fin come from the fleet file (fleet/models/STX/rev-NNN.toml). Construction
details are the constants below; bought-part sizes (SG90/MG90S, 2212 motor, inserts) are from
datasheets and listings: check them with calipers before printing.

How it goes together:
- Fuselage: four PLA sections with a 1 mm wall, printed standing on their front face with no
  supports, all four on one plate. Each has a 10 mm coupler at the back that is glued into the
  next one. The battery floor, servo trays, firewall (with its insert bosses) and saddle rails
  are printed in, and every hatch, slot and rod hole is printed open (BOM.md, Build steps).
- Wing: four segments slid onto one 8 mm carbon tube and glued, with a 3 mm rear rod. It sits on
  saddle rails and is held by rubber bands over two 3 mm carbon dowels, so it knocks off in a
  crash instead of breaking.
- Ailerons (outer segments) are driven by 2 mm steel-wire torque rods from one MG90S in the
  fuselage under the wing: the wires run along the hinge line in an open groove, drop into the
  hatch at the root, and short links join them to the servo arm.
- Elevator and rudder: two MG90S in tandem on a tray in FUS_2, pushrods in tunnels.
- Motor: a 2212 1400 kV on a PETG plate screwed to four inserts in the glued-in firewall.

Run with the CAD environment (build123d is not a project dependency):
    cad/.venv/bin/python cad/stx/parts.py --check
Writes cad/stx/out/rev-NNN/print/*.stl, ref/*.stl, features/, STX_rev-NNN.step and BOM.md.
Axes: millimetres, X = -station from the fuselage front (the firewall), Y right, Z up.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

from build123d import Axis, Edge, Face, Pos, Vector, Wire, revolve

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from airframe import (  # noqa: E402  (cad/airframe.py)
    HINGE_GAP,
    INSERT_DEPTH,
    INSERT_HOLE,
    M3_CLEAR,
    M3_HEAD,
    ROD_FIT,
    SERVO_TAB_H0,
    Build,
    P,
    Section,
    cyl,
    finish,
    fuse,
    hinge_slots,
    horn,
    load,
    loft,
    prism,
    prop,
    revolve_profile,
    servo_body,
    servo_pocket,
    slab,
    spinner,
    surface,
    tail_sections,
)

ROOT = Path(__file__).resolve().parents[2]

# ------------------------------------------------------------------ bought parts
SERVO_ARM = 8.0  # pushrod hole radius on the tail servo arms
AIL_ARM = 10.0  # aileron servo: double arm, link holes at +-10 mm
# 2212 1400 kV: 16/19 mm M3 pattern, ~27.8 mm bell, ~26 mm tall, M5 prop shaft.
MOTOR_D, MOTOR_L = 27.8, 26.0
MOTOR_HOLES = [(8.0, 0.0), (-8.0, 0.0), (0.0, 9.5), (0.0, -9.5)]
PROP_D, PROP_PITCH = 203.2, 101.6  # 8x4, fixed
SPINNER_D, SPINNER_L = 30.0, 25.0
WIRE = 2.0  # steel aileron torque rods
WIRE_HOLE = 2.3

# ------------------------------------------------------------------ fuselage
FUS_R = 30.4  # 61 mm tube: room for a 3S 4200 mAh LiPo (about 140 x 45 x 25 mm)
NOSE_R = 28.0  # at the firewall
NOSE_LEN = 48.0
TAPER_FROM = 368.0
FUS_LEN = 672.0
TAIL_R = 8.0
BIG = 80.0  # half size of the boxes that trim fuselage parts (anything over the radius)
FUS_WALL = 1.0  # two perimeters
FUS_CUTS = [0.0, 200.0, 400.0, 535.0, FUS_LEN]  # <= 210 mm tall with the coupler
SPIGOT, FIT = 10.0, 0.15  # glued coupler: length, gap

PLATE_T = 4.0  # PETG motor plate in front of the firewall (station 0)
PLATE_SCREW_R = 18.0  # 4 x M3 at 45 deg into inserts in the firewall
FIREWALL = (3.0, 12.0)  # printed-in nose disc: thickness, insert boss length
BATTERY_FLOOR = (52.0, 196.0, -16.0, 2.0)  # stations, top z, thickness: the LiPo sits 55-195
STRAP_X = 125.0
STRAP_SLOT = (23.0, 26.5, -22.0, -14.0)  # battery strap slots: |y| from, to; z from, to
# top openings: stations, half width, lowest z. HATCH (under the wing): battery in, aileron servo
HATCH = (150.0, 300.0, 24.0, 13.0)  # 48 mm wide: the LiPo goes in here
HATCH2 = (330.0, 394.0, 16.0, 16.0)  # top opening over the tail servos (tape it shut)
RAILS = (3.0, 157.0, 29.0)  # behind the LE: from, to; outer |y| (4 mm walls)
DOWELS = (126.0, 306.0, 16.0, 3.0, 90.0)  # band dowels: stations, z, rod, length
AIL_SERVO = (250.0, -16.0)  # centre station, case-bottom z (upright, shaft aft)
TAIL_TRAY = (330.0, 394.0, 1.1, 2.5)  # stations, top z, thickness
TAIL_SERVOS = {"ELEV": (346.0, 1), "RUD": (380.0, -1)}  # centre station, arm side
PUSHROD_TUNNEL = 5.0

# ------------------------------------------------------------------ wing and tail
WING_SEG = 200.0
AIL_HINGE = 0.75
AIL_FROM = 204.0  # aileron from this |y| to the tip; the outer segment keeps a root rib
MAIN_SPAR = (0.25, 8.0)  # chord fraction, tube OD (one tube, full span)
REAR_ROD = (0.55, 3.0)
WIRE_DROP = 16.0  # |y| where the torque rods drop into the hatch
WIRE_END = 219.0  # |y| where they bend aft into the aileron
CA_HINGE_W = 15.0

TAIL_HINGE = 0.65
CTRL_CLEAR = 3.0
STAB_SPAR = (0.30, 4.0, 136.0)  # chord fraction, rod, half length
STAB_ROD = (0.55, 2.0, 128.0)
ELEV_JOINER = (2.0, 6.0, 96.0)  # rod, mm aft of the hinge, half length (turns in the fuselage)
FIN_TONGUE = (544.0, 613.0, 5.0, 4.0)  # stations, bottom z, thickness
FIN_ROD = (0.30, 2.0)
RUDDER_ROD = (0.72, 1.5)


# ------------------------------------------------------------------ fuselage geometry
def fus_r(s, grow=0.0):
    if s < NOSE_LEN:
        u = max(s, 0.0) / NOSE_LEN
        r = NOSE_R + (FUS_R - NOSE_R) * (1 - (1 - u) ** 2)
    elif s <= TAPER_FROM:
        r = FUS_R
    else:
        u = min(1.0, (s - TAPER_FROM) / (FUS_LEN - TAPER_FROM))
        r = FUS_R - (FUS_R - TAIL_R) * u**1.6
    return r + grow


def fus_in(s):
    return fus_r(s) - FUS_WALL


def fus_stations():
    # spline knots every 25 mm from 30: no feature station lands on one (OCC dislikes that)
    nose = [NOSE_LEN * i / 6 for i in range(6)]
    return nose + [NOSE_LEN + 25 * i for i in range(int((FUS_LEN - NOSE_LEN) / 25) + 1)] + [FUS_LEN]


def fus_outer(grow=0.0):
    pts = [(s, fus_r(s, grow)) for s in fus_stations()]
    if grow:
        pts = [(-grow, pts[0][1])] + pts[1:] + [(FUS_LEN + grow, pts[-1][1])]
    return revolve_profile(pts)


def fus_inner(wall=FUS_WALL):
    """Inside of the skin (open at the firewall), or the mid-wall surface (wall = FUS_WALL / 2)."""
    end = FUS_LEN - wall
    pts = [(-1.0, fus_r(0) - wall)] + [(s, fus_r(s) - wall) for s in fus_stations() if 0 < s < end - 1]
    return revolve_profile(pts + [(end, fus_r(end) - wall)])


def ring(pts):
    """Solid of revolution about X from a closed (station, radius) polygon."""
    pts3 = [(-s, 0.0, r) for s, r in pts]
    edges = [Edge.make_line(p, q) for p, q in zip(pts3, pts3[1:] + pts3[:1], strict=False)]
    return revolve(Face(Wire(edges)), Axis.X, 360)


def coupler_r(s):
    return fus_in(s) - FIT


def coupler_step(cut):
    return fus_r(cut) - coupler_r(cut)  # the 45 degree step, as long as it is deep


def coupler(cut, wall=None):
    """The aft end of a section: a 45 degree step and a SPIGOT long sleeve that slides into the
    next section. Solid (the tube body) or, with wall, just the printed wall."""
    st = coupler_step(cut)
    out = [(cut - st, fus_r(cut - st)), (cut, coupler_r(cut)), (cut + SPIGOT, coupler_r(cut + SPIGOT))]
    if wall is None:
        return ring([(cut - st, 0.0)] + out + [(cut + SPIGOT, 0.0)])
    return ring(out + [(s, r - wall) for s, r in reversed(out)])


# ------------------------------------------------------------------ build
def build(data, only=None) -> Build:
    B = Build()
    W, S, F = surface(data, "wing"), surface(data, "htail"), surface(data, "fin")
    if abs(W.get("dihedral_deg", 0.0)) > 1e-9 or W["root_chord"] != W["tip_chord"]:
        sys.exit("stx/parts.py builds a flat rectangular wing on one straight tube")

    def want(n):
        return only is None or n in only

    c, xle, zw, inc = W["root_chord"], W["x"], W.get("z", 0.0), W.get("incidence_deg", 0.0)
    half = W["span"] / 2
    nseg = round(half / WING_SEG)

    def wsec(y):
        return Section(W["airfoil"], y, xle, c, zw, inc, te_min=0.6)

    ref = wsec(0.0)
    hs = xle + AIL_HINGE * c  # aileron hinge line (centre of the gap)
    wire_pt = ref.camber(AIL_HINGE)

    # ---------------- wing carbon, torque-rod grooves
    mp, rp = ref.camber(MAIN_SPAR[0]), ref.camber(REAR_ROD[0])
    main_hole = B.f("carbon", cyl((mp[0], -half, mp[2]), (mp[0], half, mp[2]), MAIN_SPAR[1] + ROD_FIT))
    rear_hole = B.f("carbon", cyl((rp[0], -half + 5, rp[2]), (rp[0], half - 5, rp[2]), REAR_ROD[1] + ROD_FIT))
    B.carbon += [
        ("wing main spar (one piece)", f"tube {MAIN_SPAR[1]:.0f}x{MAIN_SPAR[1] - 2:.0f}", W["span"]),
        ("wing rear rod", f"rod {REAR_ROD[1]:.0f}", W["span"] - 10),
    ]
    wing_env = loft([wsec(-half), wsec(half)])

    wire_cut = {}
    for sy, tag in ((1, "R"), (-1, "L")):
        run = cyl(
            (wire_pt[0], sy * (WIRE_DROP - 2), wire_pt[2]), (wire_pt[0], sy * WIRE_END, wire_pt[2]), WIRE_HOLE
        )
        # open groove to the lower skin over the inner segment, so the bent wire can be laid in
        groove = slab(
            hs - WIRE_HOLE / 2,
            hs + WIRE_HOLE / 2,
            sy * (WIRE_DROP - 2),
            sy * WING_SEG,
            wire_pt[2] - 24,
            wire_pt[2],
        )
        drop = cyl((wire_pt[0], sy * WIRE_DROP, wire_pt[2]), (wire_pt[0], sy * WIRE_DROP, 19.0), WIRE_HOLE)
        aft = cyl(
            (-hs, sy * (WIRE_END - 1), wire_pt[2]), (-(hs + 24), sy * (WIRE_END - 1), wire_pt[2]), WIRE_HOLE
        )
        wire_cut[tag] = B.f("pushrod", run + groove + drop + aft)
        B.hw["2 mm steel wire, 270 mm (aileron torque rod, bend to shape)"] += 1

    # ---------------- wing segments and ailerons
    for sy, tag in ((1, "R"), (-1, "L")):
        for k in range(nseg):
            y0, y1 = sy * k * WING_SEG, sy * (k + 1) * WING_SEG
            ail = k == nseg - 1
            name = f"WING_{tag}{k + 1}"
            hinge_pts = [(-hs, sy * d, wire_pt[2]) for d in (264.0, 360.0)]
            slots = B.f("slot", hinge_slots(hinge_pts, (-1, 0, 0), (0, 1, 0), CA_HINGE_W)) if ail else None
            if want(name):
                body = loft([wsec(y0), wsec(y1)])
                if ail:  # aileron bay behind the hinge; a full-chord root rib stays
                    bay_y = sorted((sy * (AIL_FROM - 0.75), sy * (half + 5)))
                    body -= slab(hs - HINGE_GAP / 2, xle + c + 5, *bay_y, zw - 48, zw + 48)
                    body -= slots
                body = body - main_hole - rear_hole - wire_cut[tag]
                B.add(name, body, "solid")
            if ail:
                aname = f"AILERON_{tag}"
                if want(aname):
                    body = loft([wsec(sy * AIL_FROM), wsec(y1)], AIL_HINGE + HINGE_GAP / c / 2, 1.0)
                    B.add(aname, body - slots - wire_cut[tag], "solid")
                B.hw["CA hinge 12x20 mm"] += 2
    B.hw["CA glue (wing segments on the spar)"] = 1

    # ---------------- fuselage: 1 mm wall, floor, trays, firewall and saddle rails printed in
    # Every section prints standing on its front face with no supports: the trays and floor run
    # along the tube, so they print as walls; FUS_1's firewall is the first layers on the bed.
    outer = fus_outer()
    clear = fus_outer(CTRL_CLEAR)
    inside = fus_inner()  # inner face of the wall
    fit = fus_inner(FUS_WALL / 2)  # printed-in parts run into the middle of the wall

    def lead_in(plate, s0, z):
        # a V notch in the front edge: standing on the nose, each layer grows 45 degrees in from
        # the walls instead of bridging across the tube
        h = math.sqrt(max(fus_r(s0) ** 2 - z**2, 1.0))
        v = prism([P(s0 - 1, h + 1, -BIG), P(s0 - 1, -h - 1, -BIG), P(s0 + h, 0, -BIG)], (0, 0, 2 * BIG))
        return plate - v

    s0, s1, zt, t = BATTERY_FLOOR
    floor = lead_in(slab(s0, s1, -BIG, BIG, zt - t, zt) & fit, s0, zt)
    # aileron servo tray: tabs rest on it, shaft up and aft
    a_s, a_zb = AIL_SERVO
    tray_top = a_zb + SERVO_TAB_H0
    ail_front = max(a_s - 21, FUS_CUTS[1] + SPIGOT + 1)  # clear of FUS_1's coupler
    ail_tray = slab(ail_front, a_s + 21, -BIG, BIG, tray_top - 2.5, tray_top) & fit
    ail_tray = lead_in(ail_tray, ail_front, tray_top)
    s0, s1, zt, t = TAIL_TRAY
    tail_tray = lead_in(slab(s0, s1, -BIG, BIG, zt - t, zt) & fit, s0, zt)
    # firewall: a cup glued into the open nose, four insert bosses for the motor plate
    plate_pts = [
        (PLATE_SCREW_R * math.cos(math.radians(a)), PLATE_SCREW_R * math.sin(math.radians(a)))
        for a in (45, 135, 225, 315)
    ]
    fw_t, fw_l = FIREWALL
    firewall = fit & slab(-1, fw_t, -BIG, BIG, -BIG, BIG)
    firewall = firewall + (fuse([cyl(P(0, y, z), P(fw_l, y, z), 8.0) for y, z in plate_pts]) & fit)
    firewall = firewall & slab(0, fw_l, -BIG, BIG, -BIG, BIG)
    # saddle rails: 4 mm walls on the tube, up to just under the wing. The front end rises from
    # the skin at 45 degrees, so it grows out of the tube when the section stands on its front.
    r0, r1, yb = xle + RAILS[0], xle + RAILS[1], RAILS[2]
    seat = Pos(0, 0, -0.05) * wing_env
    side = [(r0, 0.0), (r1, 0.0), (r1, BIG), (r0 + BIG - 12.0, BIG), (r0, 12.0)]  # station, z
    walls = (
        fuse([prism([P(st, sy * (yb - 4), z) for st, z in side], (0, sy * 4, 0)) for sy in (1, -1)])
        - fit
        - seat
    )
    above = [r for r in walls.solids() if r.bounding_box().min.Z >= 35]
    walls = walls - fuse(above) if above else walls
    B.hw["CA glue (fuselage joints)"] = 1

    # cutters: every opening and hole is printed open
    cut = wing_env
    for box in (
        slab(HATCH[0], HATCH[1], -HATCH[2], HATCH[2], HATCH[3], BIG),
        slab(HATCH2[0], HATCH2[1], -HATCH2[2], HATCH2[2], HATCH2[3], BIG),
        slab(STRAP_X - 12, STRAP_X + 12, STRAP_SLOT[0], STRAP_SLOT[1], STRAP_SLOT[2], STRAP_SLOT[3]),
        slab(STRAP_X - 12, STRAP_X + 12, -STRAP_SLOT[1], -STRAP_SLOT[0], STRAP_SLOT[2], STRAP_SLOT[3]),
    ):
        cut += B.f("equipment", box)
    d0, d1, dz, dd, dl = DOWELS
    dowel_cut = fuse(
        [B.f("carbon", cyl(P(s, -dl / 2, dz), P(s, dl / 2, dz), dd + ROD_FIT)) for s in (d0, d1)]
    )
    for s in (d0, d1):
        B.carbon.append((f"wing band dowel at {s:.0f}", f"rod {dd:.0f}", dl))
    B.hw["rubber bands, 2 mm x 80 mm (wing hold-down)"] += 4
    plate_inserts = fuse([cyl(P(-0.1, y, z), P(INSERT_DEPTH + 0.5, y, z), INSERT_HOLE) for y, z in plate_pts])
    firewall = firewall - B.f("insert", plate_inserts)
    firewall = firewall - B.f("wiring", cyl(P(-1, 0, 0), P(fw_t + 1, 0, 0), 10.0))
    B.hw["M3 heat-set insert"] += 4

    # aileron servo: upright, shaft aft, double arm along y; links to the dropped wire ends
    origin = P(a_s, 0, a_zb)
    a_body, a_shaft = servo_body(origin, (-1, 0, 0), (0, 0, 1), 1)
    cut += B.f("servo", servo_pocket(origin, (-1, 0, 0), (0, 0, 1)))
    if want("REF_SERVO_AIL"):
        B.add("REF_SERVO_AIL", a_body, "ref")
    for sy, tag in ((1, "R"), (-1, "L")):
        arm = Vector(a_shaft.X, sy * AIL_ARM, a_shaft.Z - 1.5)
        end = Vector(-hs, sy * WIRE_DROP, 21.0)
        B.pushrods.append((f"aileron link {tag} (servo arm to wire end)", (end - arm).length))

    # tail servos in tandem, arms out to the side
    tail_arms = {}
    for nm, (sc, sy) in TAIL_SERVOS.items():
        origin = P(sc, 0, TAIL_TRAY[2] - SERVO_TAB_H0)
        body, shaft = servo_body(origin, (-1, 0, 0), (0, 0, 1), 1)
        cut += B.f("servo", servo_pocket(origin, (-1, 0, 0), (0, 0, 1)))
        if want(f"REF_SERVO_{nm}"):
            B.add(f"REF_SERVO_{nm}", body, "ref")
        tail_arms[nm] = Vector(shaft.X, sy * SERVO_ARM, shaft.Z - 1.5)
    B.hw["MG90S servo (metal gear, SG90 body)"] += 3

    # stab, fin and their rods
    stab_secs, fsecs = tail_sections(S, F, te_min=0.6)
    sref = stab_secs["R"][0]
    sp, rodp = sref.camber(STAB_SPAR[0]), sref.camber(STAB_ROD[0])
    stab_spar_hole = B.f(
        "carbon", cyl((sp[0], -STAB_SPAR[2], sp[2]), (sp[0], STAB_SPAR[2], sp[2]), STAB_SPAR[1] + ROD_FIT)
    )
    stab_rod_hole = B.f(
        "carbon",
        cyl((rodp[0], -STAB_ROD[2], rodp[2]), (rodp[0], STAB_ROD[2], rodp[2]), STAB_ROD[1] + ROD_FIT),
    )
    e_hinge_root = sref.x_le + TAIL_HINGE * sref.c + HINGE_GAP / 2
    ej_s = e_hinge_root + ELEV_JOINER[1]
    ej_z = sref.camber(sref.frac(ej_s))[2]
    elev_joiner_fus = B.f("carbon", cyl(P(ej_s, -40, ej_z), P(ej_s, 40, ej_z), ELEV_JOINER[0] + 0.6))
    elev_joiner = B.f(
        "carbon", cyl(P(ej_s, -ELEV_JOINER[2], ej_z), P(ej_s, ELEV_JOINER[2], ej_z), ELEV_JOINER[0] + ROD_FIT)
    )
    B.carbon += [
        ("stab spar", f"rod {STAB_SPAR[1]:.0f}", 2 * STAB_SPAR[2]),
        ("stab rear rod", f"rod {STAB_ROD[1]:.0f}", 2 * STAB_ROD[2]),
        ("elevator joiner", f"rod {ELEV_JOINER[0]}", 2 * ELEV_JOINER[2]),
    ]
    ft0, ft1, fz0, ftk = FIN_TONGUE
    tongue = slab(ft0, ft1, -ftk / 2, ftk / 2, fz0, 32)
    cut += stab_spar_hole + stab_rod_hole + elev_joiner_fus
    cut += B.f("slot", slab(ft0 - 0.3, ft1 + 0.3, -ftk / 2 - 0.3, ftk / 2 + 0.3, fz0 - 0.3, 48))
    B.hw["CA glue (stab halves and fin tongue)"] = 1

    # horns: elevator (right, below) and rudder (left side); pushrod tunnels
    y_eh = fus_r(ej_s) + CTRL_CLEAR + 7
    es = stab_secs["R"]
    frac_y = y_eh / es[1].span
    e_sec = Section(
        S["airfoil"],
        y_eh,
        es[0].x_le + (es[1].x_le - es[0].x_le) * frac_y,
        es[0].c + (es[1].c - es[0].c) * frac_y,
        S.get("z", 0.0),
        te_min=0.6,
    )
    e_hinge = e_sec.x_le + TAIL_HINGE * e_sec.c + HINGE_GAP / 2
    ep = e_sec.lower(e_sec.frac(e_hinge + 8))
    eh_solid, eh_slot, eh_hole, eh_holes = horn(
        (-e_hinge, y_eh, ep[2]), (-1, 0, 0), (0, 0, -1), (0, 1, 0), ej_s - e_hinge
    )
    fin_tip_le = F["x"] + F["span"] * math.tan(math.radians(F.get("sweep_deg", 0.0)))
    zr = fus_r(F["x"] + F["root_chord"]) + 22.0
    fr = (zr - F.get("z", 0.0)) / F["span"]
    r_sec = Section(
        F["airfoil"],
        zr - F.get("z", 0.0),
        F["x"] + (fin_tip_le - F["x"]) * fr,
        F["root_chord"] + (F["tip_chord"] - F["root_chord"]) * fr,
        F.get("z", 0.0),
        vertical=True,
        te_min=0.6,
    )
    r_hinge = r_sec.x_le + TAIL_HINGE * r_sec.c + HINGE_GAP / 2
    rp_ = r_sec.upper(r_sec.frac(r_hinge + 8))
    rh_solid, rh_slot, rh_hole, rh_holes = horn(
        (-r_hinge, rp_[1], zr),
        (-1, 0, 0),
        (0, -1, 0),
        (0, 0, 1),
        r_sec.x_le + RUDDER_ROD[0] * r_sec.c - r_hinge,
    )
    for nm, arm, hole in (("elevator", tail_arms["ELEV"], eh_hole), ("rudder", tail_arms["RUD"], rh_hole)):
        cut += B.f("pushrod", cyl(arm, hole, PUSHROD_TUNNEL))
        B.pushrods.append((nm, (hole - arm).length))
    for s_ in (eh_slot, rh_slot):
        B.f("slot", s_)
    for h_ in (eh_holes, rh_holes):
        B.f("pushrod", h_)
    if want("HORN_ELEV"):
        B.add("HORN_ELEV", eh_solid, "petg")
    if want("HORN_RUD"):
        B.add("HORN_RUD", rh_solid, "petg")

    # fuselage sections: glued 10 mm couplers
    shell = (outer - inside) + floor + ail_tray + tail_tray + firewall + walls
    if shell.volume > 0.3 * outer.volume:
        sys.exit("fuselage boolean filled the tube (OCC); change the order of the additions")
    for i, (a, b) in enumerate(zip(FUS_CUTS, FUS_CUTS[1:], strict=False)):
        name = f"FUS_{i + 1}"
        lo = a - 5 if i == 0 else a
        if b < FUS_LEN:  # a 45 degree step down to the coupler that slides into the next section
            sec = (shell & slab(lo, b - coupler_step(b), -BIG, BIG, -BIG, BIG)) + coupler(b, FUS_WALL)
        else:
            sec = shell & slab(lo, b, -BIG, BIG, -BIG, BIG)
        if want(name):
            B.add(name, (sec - dowel_cut) - cut, "shell")  # dowels first: the other order is invalid
            B.orient[name] = {"rotate-y": 90}  # stand on the front face, coupler up
    B.notes += [
        "FUS_1..4 print standing on their front face, all four on one plate, no supports. Every "
        "hatch, slot and hole is printed open; the floor, servo trays, saddle rails and firewall "
        "are part of the sections.",
        "Clean-up: the brim, and run a drill of the right size through the rod holes if a rod is "
        f"tight: band dowels {DOWELS[3] + ROD_FIT:.1f} mm, stab spar {STAB_SPAR[1] + ROD_FIT:.1f} mm, "
        f"stab rod {STAB_ROD[1] + ROD_FIT:.1f} mm.",
        "Push the 4 heat-set inserts into the firewall; glue the 10 mm couplers (the sections do "
        "not come apart).",
        f"The 3S LiPo goes in through the wing hatch and slides forward on the floor to "
        f"{BATTERY_FLOOR[0] + 3:.0f} mm behind the nose; a strap through the slots at "
        f"{STRAP_X:.0f} mm holds it. Check the balance point before every first flight.",
    ]

    # ---------------- stab, elevators, fin, rudder
    for sy, tag in ((1, "R"), (-1, "L")):
        secs = stab_secs[tag]
        g = HINGE_GAP / S["root_chord"]
        hp = [(-(secs[0].x_le + TAIL_HINGE * secs[0].c + HINGE_GAP / 2), sy * d, 0.0) for d in (30.0, 70.0)]
        slots = B.f("slot", hinge_slots(hp, (-1, 0, 0), (0, 1, 0), CA_HINGE_W))
        B.hw["CA hinge 12x20 mm"] += 2
        if want(f"STAB_{tag}"):
            body = loft(secs, 0.0, TAIL_HINGE - g / 2) - outer - stab_spar_hole - stab_rod_hole - slots
            B.add(f"STAB_{tag}", body, "solid")
        if want(f"ELEVATOR_{tag}"):
            body = loft(secs, TAIL_HINGE + g / 2, 1.0) - clear - elev_joiner - slots
            if tag == "R":
                body -= eh_slot
            B.add(f"ELEVATOR_{tag}", body, "solid")
    g = HINGE_GAP / F["root_chord"]
    fa, fb = Vector(fsecs[0].camber(FIN_ROD[0])), Vector(fsecs[1].camber(FIN_ROD[0]))
    fr0 = fa + (fb - fa) * ((fz0 + 1 - fa.Z) / (fb.Z - fa.Z))
    fin_rod = B.f("carbon", cyl(fr0, fb - (fb - fa).normalized() * 3, FIN_ROD[1] + ROD_FIT))
    rud_rod = B.f(
        "carbon", cyl(fsecs[0].camber(RUDDER_ROD[0]), fsecs[1].camber(RUDDER_ROD[0]), RUDDER_ROD[1] + ROD_FIT)
    )
    B.carbon += [
        ("fin rod", f"rod {FIN_ROD[1]:.0f}", math.ceil((fb - fr0).length) - 3),
        ("rudder torque rod", f"rod {RUDDER_ROD[1]}", math.ceil(F["span"])),
    ]
    fhp = []
    for z in (30.0, 55.0, 80.0):
        fr_ = (z - F.get("z", 0.0)) / F["span"]
        le = F["x"] + (fin_tip_le - F["x"]) * fr_
        ch = F["root_chord"] + (F["tip_chord"] - F["root_chord"]) * fr_
        fhp.append(P(le + TAIL_HINGE * ch + HINGE_GAP / 2, 0, z))
    fslots = B.f("slot", hinge_slots(fhp, (-1, 0, 0), (0, 0, 1), CA_HINGE_W))
    B.hw["CA hinge 12x20 mm"] += 3
    if want("FIN"):
        body = (loft(fsecs, 0.0, TAIL_HINGE - g / 2) - outer) + tongue
        B.add("FIN", body - fin_rod - fslots, "solid")
    if want("RUDDER"):
        B.add("RUDDER", loft(fsecs, TAIL_HINGE + g / 2, 1.0) - clear - rud_rod - fslots - rh_slot, "solid")

    # ---------------- motor plate, motor, prop
    if want("MOTOR_MOUNT"):
        plate = cyl(P(-PLATE_T, 0, 0), P(0, 0, 0), 2 * NOSE_R)
        plate -= B.f("wiring", cyl(P(-PLATE_T - 1, 0, 0), P(1, 0, 0), 10.0))
        for y, z in MOTOR_HOLES:
            plate -= B.f("screw", cyl(P(-PLATE_T - 1, y, z), P(1, y, z), M3_CLEAR))
            plate -= B.f("screw", cyl(P(-2.0, y, z), P(1, y, z), M3_HEAD))  # heads behind the plate
        for y, z in plate_pts:
            plate -= B.f("screw", cyl(P(-PLATE_T - 1, y, z), P(1, y, z), M3_CLEAR))
            plate -= B.f("screw", cyl(P(-PLATE_T - 1, y, z), P(-2.0, y, z), M3_HEAD))  # under the motor
        B.add("MOTOR_MOUNT", plate, "petg")
    B.hw["M3x6 socket head (motor to plate, fit the plate first)"] += 4
    B.hw["M3x8 socket head (plate to firewall)"] += 4
    hub = -PLATE_T - MOTOR_L
    if want("REF_MOTOR"):
        B.add(
            "REF_MOTOR",
            cyl(P(-PLATE_T, 0, 0), P(hub, 0, 0), MOTOR_D) + cyl(P(hub, 0, 0), P(hub - 14, 0, 0), 5.0),
            "ref",
        )
    if want("REF_PROP"):
        spin = spinner(hub - 4, SPINNER_D, SPINNER_L)
        B.add("REF_PROP", spin + prop(P(hub - 8, 0, 0), 1, PROP_D, PROP_PITCH, shaft=5.0), "ref")
    B.hw["2212 1400 kV motor + 30 A ESC (3S)"] += 1
    prop_name = f"{PROP_D / 25.4:.0f}x{PROP_PITCH / 25.4:.0f}"
    B.hw[f"{prop_name} prop + {SPINNER_D:.0f} mm spinner (spares: it takes the landings)"] += 1

    # ---------------- carbon as reference solids (clearance check)
    def refrod(name, p0, p1, d):
        if want(name):
            B.add(name, cyl(p0, p1, d), "ref")

    refrod("REF_SPAR_MAIN", (mp[0], -half, mp[2]), (mp[0], half, mp[2]), MAIN_SPAR[1])
    refrod("REF_REAR_ROD", (rp[0], -half + 5, rp[2]), (rp[0], half - 5, rp[2]), REAR_ROD[1])
    for s, nm in ((d0, "REF_DOWEL_F"), (d1, "REF_DOWEL_R")):
        refrod(nm, P(s, -dl / 2, dz), P(s, dl / 2, dz), dd)
    refrod("REF_STAB_SPAR", (sp[0], -STAB_SPAR[2], sp[2]), (sp[0], STAB_SPAR[2], sp[2]), STAB_SPAR[1])
    refrod("REF_STAB_ROD", (rodp[0], -STAB_ROD[2], rodp[2]), (rodp[0], STAB_ROD[2], rodp[2]), STAB_ROD[1])
    refrod("REF_ELEV_JOINER", P(ej_s, -ELEV_JOINER[2], ej_z), P(ej_s, ELEV_JOINER[2], ej_z), ELEV_JOINER[0])
    refrod("REF_FIN_ROD", fr0 + (fb - fr0).normalized() * 0.5, fb - (fb - fa).normalized() * 3, FIN_ROD[1])
    refrod("REF_RUDDER_ROD", fsecs[0].camber(RUDDER_ROD[0]), fsecs[1].camber(RUDDER_ROD[0]), RUDDER_ROD[1])
    for sy, tag in ((1, "R"), (-1, "L")):  # the bent torque wires
        if want(f"REF_WIRE_{tag}"):
            w0 = Vector(wire_pt[0], sy * WIRE_DROP, 13.0)
            w1 = Vector(wire_pt[0], sy * WIRE_DROP, wire_pt[2])
            w2 = Vector(wire_pt[0], sy * (WIRE_END - 1), wire_pt[2])
            w3 = Vector(-(hs + 14), sy * (WIRE_END - 1), wire_pt[2])
            B.add(f"REF_WIRE_{tag}", cyl(w0, w1, WIRE) + cyl(w1, w2, WIRE) + cyl(w2, w3, WIRE), "ref")
    for h, surf in (("HORN_ELEV", "ELEVATOR_R"), ("HORN_RUD", "RUDDER")):
        if h in B.parts and surf in B.parts:
            B.parts[h] = (B.parts[h][0] - B.parts[surf][0], "petg")
    return B


def shape(data) -> dict:
    """Outer shape at full scale for the balance mini (cad/minis.py): no holes or internals."""
    W, S, F = surface(data, "wing"), surface(data, "htail"), surface(data, "fin")
    half = W["span"] / 2

    def wsec(y):
        return Section(W["airfoil"], y, W["x"], W["root_chord"], W.get("z", 0.0), W.get("incidence_deg", 0.0))

    stab, fin = tail_sections(S, F)
    hub = -PLATE_T - MOTOR_L
    return {
        "fuselage": fus_outer() + cyl(P(-PLATE_T, 0, 0), P(0.5, 0, 0), 2 * NOSE_R),
        "wing": loft([wsec(-half), wsec(half)]),
        "stab": loft(stab["R"]) + loft(stab["L"]),
        "fin": loft(fin),
        "saddle": slab(W["x"] + 5, W["x"] + 0.75 * W["root_chord"], -RAILS[2], RAILS[2], 0, W.get("z", 0.0)),
        "motor": cyl(P(-PLATE_T + 0.5, 0, 0), P(hub, 0, 0), MOTOR_D),
        "spinner": spinner(hub - 4, SPINNER_D, SPINNER_L) + cyl(P(hub - 4.5, 0, 0), P(hub + 0.5, 0, 0), 8.0),
        "props": [(P(hub - 8, 0, 0), PROP_D)],
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--rev", type=int)
    ap.add_argument("--only", nargs="*", help="part names to build (default: all)")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--no-export", action="store_true")
    ap.add_argument("--check", action="store_true", help="check every pair of parts for overlap")
    args = ap.parse_args(argv)
    data = load("STX", args.rev)
    rev = data["model"]["revision"]
    B = build(data, set(args.only) if args.only else None)
    print(f"STX rev {rev} from {data['_path'].relative_to(ROOT)}")
    out = args.out or Path(__file__).parent / "out" / f"rev-{rev:03d}"
    note = "hole to hole; 1.2 mm wire with Z-bends"
    return finish(B, "STX", rev, out, args, "cad/stx/parts.py", note)


if __name__ == "__main__":
    sys.exit(main())
