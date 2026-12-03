"""Mechanical FR4 parts: servo cage side plate, crank, platform stud tab, finger.

Every part is an independent 2-layer 1.6 mm board (no components), so each
one is a separate JLCPCB order.  Structural joints are tab-and-slot, fixed
with solder on the exposed copper pads (both faces) and, for the servo cage,
with M3 x 25 mm hex standoffs.
"""

import math

import numpy as np
from shapely.geometry import Polygon, Point, box
from shapely.ops import unary_union

import pcbnew
from kicadlib import Board

T = 1.6            # FR4 thickness
SLOT = 1.75        # slot width for a 1.6 mm tab
TAB_L = 10.0       # tab length

# STS3215 (Feetech drawing ST-3215-C044)
SERVO_L, SERVO_W, SERVO_H, SHAFT_FROM_END = 45.23, 24.73, 35.0, 10.0
STANDOFF_AF = 5.5  # M3 hex standoff, 25 mm long, across flats
H_SHAFT = SERVO_L - SHAFT_FROM_END   # shaft height above the base top

# side plate in local coordinates (u along the servo depth from the shaft
# face into the body, v height above the base top face)
SIDE_U0, SIDE_U1, SIDE_V1 = -6.0, SERVO_H + 6.8, SERVO_L + 7.2
SIDE_HOLES = {                       # M3 standoffs (servo stops)
    'front': (-3.2, 5.5),
    'back_hi': (SERVO_H + 3.4, 42.0),
    'back_lo': (SERVO_H + 3.4, 31.0),
    'top_front': (7.0, SERVO_L + 3.4),
    'top_back': (28.0, SERVO_L + 3.4),
}
SIDE_TABS = [(3.0, 3.0 + TAB_L), (22.0, 22.0 + TAB_L)]   # u ranges of the tabs


def rounded(poly, r=1.0):
    return poly.buffer(-r, join_style=1).buffer(r, join_style=1)


def side_plate(out):
    b = Board('STS3215 cage side plate')
    body = box(SIDE_U0, 0, SIDE_U1, SIDE_V1)
    # relief over the shaft so the horn and crank pass freely
    horn = Point(0, H_SHAFT).buffer(13.0)
    body = body.difference(box(SIDE_U0 - 1, H_SHAFT - 13, 0.5, SIDE_V1 + 1).intersection(horn.buffer(0.01)))
    body = rounded(body, 1.5)
    tabs = [box(u0, -T, u1, 0.01) for u0, u1 in SIDE_TABS]
    shape = unary_union([body] + tabs).simplify(0.01)
    b.outline_from_shapely(shape)
    for k, (name, (u, v)) in enumerate(SIDE_HOLES.items()):
        b.hole((u, v), 3.2, ref=f'H{k + 1}')
    for k, (u0, u1) in enumerate(SIDE_TABS):
        for back in (False, True):
            b.solder_pad(((u0 + u1) / 2, 1.6), TAB_L - 1.0, 2.0, back=back, ref=f'SP{k}{int(back)}')
    # servo outline on silkscreen for orientation
    b.polyline([(0, 0), (SERVO_H, 0), (SERVO_H, SERVO_L), (0, SERVO_L)], pcbnew.F_SilkS, 0.15)
    b.circle((0, H_SHAFT), 1.0, pcbnew.F_SilkS, 0.15)
    b.text('STS3215 SIDE', (SERVO_H / 2, 22), 2.0)
    b.text('shaft face', (2.5, 12), 1.0, angle=90)
    b.save(out)
    return b


def crank(out, c):
    """Crank bolted on the servo horn; ball stud (M3) at distance c."""
    b = Board('Crank c = %.1f mm' % c)
    hub = Point(0, 0).buffer(12.0)
    arm = box(0, -5.0, c, 5.0)
    tip = Point(c, 0).buffer(5.5)
    shape = rounded(unary_union([hub, arm, tip]), 0.8)
    # horn fixing: four radial slots (M2 / M2.5) from r = 5.5 to 9.5 mm,
    # centre hole for the horn screw head
    holes = [Point(0, 0).buffer(3.4)]
    for ang in (45, 135, 225, 315):
        a = math.radians(ang)
        p0 = (5.5 * math.cos(a), 5.5 * math.sin(a))
        p1 = (9.5 * math.cos(a), 9.5 * math.sin(a))
        from shapely.geometry import LineString
        holes.append(LineString([p0, p1]).buffer(1.35))
    holes.append(Point(c, 0).buffer(1.6))
    shape = shape.difference(unary_union(holes))
    b.outline_from_shapely(shape)
    b.text('c=%.1f' % c, (c / 2 + 1.5, 0), 1.2)
    b.save(out)
    return b


def stud_tab(out, height):
    """Vertical tab under the platform holding a ball stud at depth height."""
    b = Board('Platform stud tab')
    w = 14.0
    body = rounded(box(-w / 2, -height - 5.5, w / 2, 0), 1.0)
    tabs = [box(-w / 2 + 1.0, -0.01, -w / 2 + 1.0 + 4.5, T), box(w / 2 - 5.5, -0.01, w / 2 - 1.0, T)]
    shape = unary_union([body] + tabs).difference(Point(0, -height).buffer(1.6))
    b.outline_from_shapely(shape)
    for back in (False, True):
        b.solder_pad((0, -1.6), 6.0, 2.0, back=back, ref='SP%d' % int(back))
    b.text('TAB', (0, -height + 3.5), 1.2)
    b.save(out)
    return b


def finger(out, length):
    """Gripper finger hanging under a platform (in the plane normal to x)."""
    b = Board('Gripper finger')
    w = 20.0
    body = Polygon([(-w / 2, 0), (w / 2, 0), (w / 2, -length + 12), (w / 2 - 4, -length),
                    (-w / 2 + 4, -length), (-w / 2, -length + 12)])
    body = rounded(body, 1.5)
    tabs = [box(-w / 2 + 1.5, -0.01, -w / 2 + 6.5, T), box(w / 2 - 6.5, -0.01, w / 2 - 1.5, T)]
    shape = unary_union([body] + tabs)
    # lightening holes
    for k in range(3):
        shape = shape.difference(Point(0, -10 - 12 * k).buffer(3.0))
    b.outline_from_shapely(shape)
    for back in (False, True):
        b.solder_pad((0, -1.6), 6.0, 2.0, back=back, ref='SP%d' % int(back))
    # grip pads (exposed copper with silk texture) near the tip
    b.zone([(-w / 2 + 2, -length + 2), (w / 2 - 2, -length + 2), (w / 2 - 2, -length + 14), (-w / 2 + 2, -length + 14)],
           pcbnew.F_Cu, None)
    b.text('FINGER', (0, -46), 1.2)
    b.save(out)
    return b
