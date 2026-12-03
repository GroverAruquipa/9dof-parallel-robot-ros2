"""Placement and routing of the controller cluster on a board."""

import math

import pcbnew

import controller as C
from router import Router


def local_to_board(p, origin, ang_deg):
    a = math.radians(ang_deg)
    x, y = p
    return (origin[0] + x * math.cos(a) - y * math.sin(a), origin[1] + x * math.sin(a) + y * math.cos(a))


def place(B, origin, ang_deg):
    fps = {}
    for ref, (lib, name, value, lcsc, pos, rot, pins) in C.PARTS.items():
        f = B.fp(lib, name, ref, local_to_board(pos, origin, ang_deg), rot + ang_deg, value=value)
        f.SetField('LCSC', lcsc) if hasattr(f, 'SetField') else None
        # drop the 0.2 mm thermal-via pads of the ESP32 footprint (JLC minimum drill 0.3 mm)
        for pad in list(f.Pads()):
            if pad.HasHole() and pcbnew.ToMM(pad.GetDrillSize().x) < 0.3:
                f.Remove(pad)
        for z in list(f.Zones()):
            f.Remove(z)      # the module's own (very wide) antenna keep-out is replaced below
        for pad in f.Pads():
            net = pins.get(pad.GetNumber())
            if net:
                pad.SetNet(B.net(net))
        f.Reference().SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(0.8), pcbnew.FromMM(0.8)))
        f.Reference().SetTextThickness(pcbnew.FromMM(0.12))
        fps[ref] = f
    ko = [local_to_board(p, origin, ang_deg) for p in C.ANTENNA_KEEPOUT]
    B.keepout(ko)
    power_zones(B, fps)
    return fps


def power_zones(B, fps):
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    from router import to_mm
    for net, items in C.POWER_ZONES.items():
        polys = []
        for it in items:
            ref, num = it.split(':')
            for pad in fps[ref].Pads():
                if pad.GetNumber() == num:
                    ol = pad.GetEffectivePolygon().Outline(0)
                    polys.append(Polygon([to_mm(ol.CPoint(k)) for k in range(ol.PointCount())]))
        hull = unary_union(polys).convex_hull.buffer(0.8, join_style=2)
        B.zone(list(hull.exterior.coords)[:-1], pcbnew.F_Cu, net, clearance=0.3, min_w=0.3,
               priority=5, solid=True)


def region_poly(origin, ang_deg, grow=0.0):
    x0, y0, x1, y1 = C.REGION
    pts = [(x0 - grow, y0 - grow), (x1 + grow, y0 - grow), (x1 + grow, y1 + grow), (x0 - grow, y1 + grow)]
    return [local_to_board(p, origin, ang_deg) for p in pts]


def route(B, origin, ang_deg, nets=None, extra_terminals=None):
    pts = region_poly(origin, ang_deg, grow=2.0)
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    fails = {}
    for net in (nets or C.ROUTE_ORDER):
        w, cl = C.NET_CLASS.get(net, C.DEFAULT_CLASS)
        R = Router(B, (min(xs), min(ys), max(xs), max(ys)), pitch=0.25, clearance=cl)
        lc = (1.0, 1.2) if net in ('GND',) else (1.0, 2.0)
        f = R.route_net(net, width=w, via_d=0.8 if w >= 0.5 else 0.6, via_drill=0.4 if w >= 0.5 else 0.3,
                        layer_cost=lc)
        fails[net] = f
    return fails
