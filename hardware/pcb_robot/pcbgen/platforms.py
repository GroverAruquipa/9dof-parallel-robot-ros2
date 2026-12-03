"""Platform 1 and platform 2 boards (gripper halves).

Frame of each platform: origin at the centre of the central ball joint, z up,
plate bottom face at z = PLATE_Z.  Stud tabs hang under the plate; the ball
of each M3 ball stud is at a_i.  Two fingers per platform hang under the plate
near the joint line x = 0, so that the relative rotation of the platforms
about y opens and closes the gripper.
"""

import math

import numpy as np
from shapely.geometry import LineString, Point, box, MultiPoint
from shapely.ops import unary_union
from shapely import affinity

import pcbnew
from kicadlib import Board
from parts import SLOT, T, rounded

PLATE_Z = 6.0          # plate bottom above the ball-joint centre
STUD_OFFSET = 5.5      # tab mid-plane to ball centre
TAB_W = 14.0
TAB_SLOTS = (-3.75, 3.75)        # slot centres along the tab (tab parts 4.5 mm)
FINGER_X = 5.0                   # finger mid-plane |x|
FINGER_Y = (20.0, -20.0)         # finger centres
FINGER_SLOTS = (-6.0, 6.0)       # finger tab centres along y
JOINT_TAB_X = {1: -STUD_OFFSET, 2: 12.0}   # ball stud on P1, ball cup screw on P2
PLATE_GAP = 2.0                  # |x| free strip between the plates


def slot_shape(c, d, length):
    """Slot of width SLOT centred at c along unit direction d."""
    p0 = np.asarray(c) - d * length / 2
    p1 = np.asarray(c) + d * length / 2
    return LineString([tuple(p0), tuple(p1)]).buffer(SLOT / 2, cap_style=2)


def tabs_of(geo, s_axes, plat):
    """Tab descriptors (centre in plan, direction along the tab) of a platform."""
    tabs = []
    for i, leg in enumerate(geo['legs']):
        if leg['platform'] != plat:
            continue
        phi = math.radians(leg['phi_deg'])
        a = np.array([geo['r_p'] * math.cos(phi), geo['r_p'] * math.sin(phi)])
        s = np.asarray(s_axes[i][:2], dtype=float)
        s /= np.linalg.norm(s)
        # ball on the outer side of the tab: tab towards the platform centre
        if s @ a < 0:
            s = -s
        centre = a - STUD_OFFSET * s
        d = np.array([-s[1], s[0]])
        tabs.append(dict(name=leg['name'], centre=centre, dir=d, s=s, ball=a, length=4.5 + 0.6))
    return tabs


def platform_board(out, geo, s_axes, plat):
    b = Board(f'Platform {plat}')
    sign = -1 if plat == 1 else 1
    slots = []
    pads = []
    keep = []
    for t in tabs_of(geo, s_axes, plat):
        for o in TAB_SLOTS:
            slots.append(slot_shape(t['centre'] + o * t['dir'], t['dir'], t['length']))
        keep.append(LineString([tuple(t['centre'] - t['dir'] * TAB_W / 2),
                                tuple(t['centre'] + t['dir'] * TAB_W / 2)]).buffer(6.0))
        pads.append((t['centre'], t['dir'], (-1, 1)))
    # central joint tab (normal x)
    jx = JOINT_TAB_X[plat]
    for o in TAB_SLOTS:
        slots.append(slot_shape((jx, o), np.array([0.0, 1.0]), 5.1))
    keep.append(box(jx - 5, -10, jx + 5, 10))
    pads.append((np.array([jx, 0.0]), np.array([0.0, 1.0]), (1,) if plat == 1 else (-1, 1)))
    # fingers (normal x)
    fx = sign * FINGER_X
    for fy in FINGER_Y:
        for o in FINGER_SLOTS:
            slots.append(slot_shape((fx, fy + o), np.array([0.0, 1.0]), 5.6))
        keep.append(box(fx - 5, fy - 12, fx + 5, fy + 12))
        pads.append((np.array([fx, fy]), np.array([0.0, 1.0]), (1,) if plat == 1 else (-1,)))
    hull = unary_union(keep).convex_hull
    if plat == 1:
        hull = hull.intersection(box(-500, -500, -PLATE_GAP, 500))
    else:
        hull = hull.intersection(box(PLATE_GAP, -500, 500, 500))
    shape = rounded(hull, 3.0)
    # lightening holes far from the slots
    clear = unary_union([sl.buffer(5.0) for sl in slots])
    inner = shape.buffer(-7.0).difference(clear)
    for g in ([inner] if inner.geom_type == 'Polygon' else list(inner.geoms)):
        if g.area > 120:
            hole = rounded(g.buffer(-1.0), 2.5)
            if not hole.is_empty and hole.geom_type == 'Polygon':
                shape = shape.difference(hole)
    shape = shape.difference(unary_union(slots))
    b.outline_from_shapely(shape)
    # solder pads along every slot pair (top face, where the tabs come out)
    for k, (c, d, sides) in enumerate(pads):
        ang = math.degrees(math.atan2(d[1], d[0]))
        nrm = np.array([-d[1], d[0]])
        for side in sides:
            p = c + side * nrm * (SLOT / 2 + 1.25)
            b.solder_pad(tuple(p), 10.0, 1.6, angle=ang, ref=f'SP{k}{side}')
    for t in tabs_of(geo, s_axes, plat):
        b.text(t['name'], tuple(t['centre'] - t['s'] * 5.0), 1.5)
    b.text(f'PLATFORM {plat}', (sign * 30, 0), 2.0)
    b.text('ball stud' if plat == 1 else 'ball cup', (jx, -12), 1.0)
    b.save(out)
    return b, shape
