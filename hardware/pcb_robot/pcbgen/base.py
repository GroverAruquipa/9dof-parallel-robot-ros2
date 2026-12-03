"""Base board: structure (servo cage slots) + controller + servo power and bus.

Copper:
  F.Cu  GND pour over the whole board, controller routing, bus signal tree.
  B.Cu  +12V pour over the whole board (servo supply), GND pour under the
        logic part of the controller.
Each servo has its own 3-pin 2.5 mm connector (1 GND, 2 +12V, 3 SIG) next to
the back face of its cage.
"""

import math
import os
import sys

import numpy as np
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'design'))

import cluster
import controller as C
from kicadlib import Board
from parts import (SIDE_TABS, SIDE_U0, SIDE_U1, SLOT, SERVO_H, SERVO_W, T, TAB_L)
from router import Router, to_mm
from rss_kinematics import RSSRobot
from evaluate import FACE_TO_BALL

PLATE_OFFSET = SERVO_W / 2 + 0.135 + T / 2     # side plate mid-plane from the shaft axis
CONN_BEHIND = SERVO_H + 12.0                    # connector distance behind the shaft face


def servo_frames(geo):
    """Per leg: shaft face point F (plan), u direction (into the body), h direction."""
    rob = RSSRobot(geo)
    frames = []
    for i, leg in enumerate(geo['legs']):
        n = rob.nrm[i][:2]
        h = rob.h[i][:2]
        S = rob.S[i][:2]
        side = leg['side']
        F = S + side * FACE_TO_BALL * n
        frames.append(dict(name=leg['name'], F=F, u=side * n, h=h, S=S))
    return frames


def footprint_of_cage(fr):
    """Plan footprint of a servo cage (plates included)."""
    pts = []
    for uu in (SIDE_U0, SIDE_U1):
        for hh in (-PLATE_OFFSET - T, PLATE_OFFSET + T):
            p = fr['F'] + fr['u'] * uu + fr['h'] * hh
            pts.append(tuple(p))
    return Polygon(pts).convex_hull


def build(geo, out_dir, cluster_angle_deg, r_board, flat_dist, feet_angles, route_sig=True, cluster_offset=0.0):
    B = Board('Base: 9-DoF PCB parallel robot')
    frames = servo_frames(geo)

    # ------------------------------------------------------------ outline
    th = math.radians(cluster_angle_deg)
    nrm = np.array([math.cos(th), math.sin(th)])
    shape = Point(0, 0).buffer(r_board, 256)
    if flat_dist is not None:
        from shapely import affinity
        half = affinity.rotate(box(-1000, flat_dist, 1000, 1000), cluster_angle_deg - 90, origin=(0, 0))
        shape = shape.difference(half)

    slots = []
    pads = []
    for fr in frames:
        for o in (-PLATE_OFFSET, PLATE_OFFSET):
            for u0, u1 in SIDE_TABS:
                um = (u0 + u1) / 2
                c = fr['F'] + fr['u'] * um + fr['h'] * o
                L = TAB_L + SLOT + 0.2
                p0, p1 = c - fr['u'] * L / 2, c + fr['u'] * L / 2
                slots.append(LineString([tuple(p0), tuple(p1)]).buffer(SLOT / 2, cap_style=1))
                pads.append((c, fr['u'], fr['h']))
    shape = shape.difference(unary_union(slots))
    B.outline_from_shapely(shape)

    # structural solder pads beside each slot, both faces
    for k, (c, u, h) in enumerate(pads):
        ang = math.degrees(math.atan2(u[1], u[0]))
        for s in (-1, 1):
            p = c + h * s * (SLOT / 2 + 1.25)
            for back in (False, True):
                B.solder_pad(tuple(p), TAB_L - 1.0, 1.6, angle=ang, back=back, ref=f'SP{k}{s}{int(back)}')

    # servo outlines and labels on silkscreen
    for fr in frames:
        poly = footprint_of_cage(fr)
        B.polyline(list(poly.exterior.coords)[:-1], pcbnew.F_SilkS, 0.15)
        lab = fr['F'] + fr['u'] * (SERVO_H / 2)
        B.text(fr['name'].upper(), tuple(lab), 2.5)
        sh = fr['F'] - fr['u'] * 2.0
        B.text('shaft', tuple(sh), 1.0)

    # ------------------------------------------------------- controller
    origin = tuple(nrm * (flat_dist if flat_dist is not None else cluster_offset))
    ang = cluster_angle_deg - 90
    fps = cluster.place(B, origin, ang)

    # servo connectors
    conns = []
    for k, fr in enumerate(frames):
        p = fr['F'] + fr['u'] * CONN_BEHIND - fr['h'] * 2.5
        a = math.degrees(math.atan2(fr['h'][1], fr['h'][0]))
        f = B.fp('Connector_Molex', 'Molex_SPOX_5267-03A_1x03_P2.50mm_Vertical', f'J{10 + k}',
                 tuple(p), a, value='5267-03A (servo)')
        for pad in f.Pads():
            pad.SetNet(B.net({'1': 'GND', '2': '+12V', '3': 'SERVO_SIG'}[pad.GetNumber()]))
        conns.append(f)
        for num, lbl in (('1', 'G'), ('2', 'V'), ('3', 'S')):
            for pad in f.Pads():
                if pad.GetNumber() == num:
                    pp = np.array(to_mm(pad.GetPosition())) - fr['u'] * 3.2
                    B.text(lbl, tuple(pp), 1.0)

    # +12V stitching vias in the +12V F.Cu zone of the controller
    z12 = [z for z in B.b.Zones() if z.GetNetname() == '+12V' and z.GetLayer() == pcbnew.F_Cu][0]
    ol = z12.Outline().Outline(0)
    zpoly = Polygon([to_mm(ol.CPoint(k)) for k in range(ol.PointCount())])
    busy = []
    for f in B.b.GetFootprints():
        for pad in f.Pads():
            ol2 = pad.GetEffectivePolygon().Outline(0)
            busy.append(Polygon([to_mm(ol2.CPoint(k)) for k in range(ol2.PointCount())]).buffer(0.9))
    free = zpoly.buffer(-1.0).difference(unary_union(busy))
    minx, miny, maxx, maxy = free.bounds
    vias = []
    for x in np.arange(minx, maxx, 1.8):
        for y in np.arange(miny, maxy, 1.8):
            if free.contains(Point(x, y).buffer(0.5)) and all(math.dist((x, y), v) > 1.7 for v in vias):
                vias.append((x, y))
    for v in vias[:24]:
        B.via(v, '+12V', 0.9, 0.45)

    # ------------------------------------------------------------- mechanics
    for k, a in enumerate(feet_angles):
        p = (0.93 * r_board * math.cos(math.radians(a)), 0.93 * r_board * math.sin(math.radians(a)))
        B.hole(p, 3.2, ref=f'MH{k + 1}')
        B.keepout(list(Point(p).buffer(4.5, 16).exterior.coords)[:-1])
    B.text('9-DoF PCB PARALLEL ROBOT  5RSS-S-4RSS', (0, -12), 2.5)
    B.text('12 V  STS3215 x9', (0, -17), 2.0)

    # ----------------------------------------------------------- routing
    fails = cluster.route(B, origin, ang)
    if route_sig:
        R = Router(B, (-r_board - 2, -r_board - 2, r_board + 2, r_board + 2), pitch=0.5, clearance=0.3)
        fails['SERVO_SIG_tree'] = R.route_net('SERVO_SIG', width=0.3, via_d=0.7, via_drill=0.35,
                                              layer_cost=(1.0, 4.0))

    # ------------------------------------------------------------ copper pours
    outline = list(Point(0, 0).buffer(r_board + 1, 64).exterior.coords)[:-1]
    B.zone(outline, pcbnew.F_Cu, 'GND', clearance=0.3, priority=0)
    B.zone(outline, pcbnew.B_Cu, '+12V', clearance=0.3, priority=0)
    logic = cluster.region_poly(origin, ang)
    lx = [cluster.local_to_board(p, origin, ang) for p in
          [(C.REGION[0], C.REGION[1]), (18.0, C.REGION[1]), (18.0, C.REGION[3]), (C.REGION[0], C.REGION[3])]]
    B.zone(lx, pcbnew.B_Cu, 'GND', clearance=0.3, priority=2)

    path = os.path.join(out_dir, 'base.kicad_pcb')
    B.save(path)
    return B, fails, path
