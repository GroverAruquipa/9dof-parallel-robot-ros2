"""Generate every board of the PCB robot and its fabrication files.

    /usr/bin/python3 build_all.py            (KiCad 7 Python)

Output in ../fab/<board>/ : KiCad board, Gerber zip, DRC report and, for the
base, the JLCPCB BOM and CPL.
"""

import json
import math
import os
import subprocess
import sys

import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'design'))

import base
import cluster
import controller as C
import fab
import parts
import platforms
from evaluate import cage_polygon, platform_stud_axes
from kicadlib import export_fab
from rss_kinematics import RSSRobot

FAB = os.path.join(ROOT, 'fab')


def drc(path):
    rep = path.replace('.kicad_pcb', '_drc.txt')
    out = subprocess.run(['/usr/bin/python3', os.path.join(HERE, 'drc_check.py'), path, rep],
                         capture_output=True, text=True)
    return out.stdout.strip() or out.stderr.strip()[-400:]


def choose_cluster(rob, r_free_margin=3.0):
    """Angle and offset of the controller rectangle in the free centre."""
    cages = unary_union([cage_polygon(rob, i).convex_hull for i in range(rob.n)])
    best = None
    x0, y0, x1, y1 = C.REGION
    for ang in (0.0, 90.0, 180.0, 270.0):     # grid-aligned: fine-pitch USB-C pads stay on the routing grid
        for d in np.arange(0, 45, 1.0):
            th = math.radians(ang)
            origin = (d * math.cos(th), d * math.sin(th))
            rect = Polygon(cluster.region_poly(origin, ang - 90, grow=1.0))
            clearance = rect.distance(cages) if not rect.intersects(cages) else -rect.intersection(cages).area
            # the connectors (top edge, local y = 0) should face a free direction
            tip = cluster.local_to_board((0, 0), origin, ang - 90)
            score = clearance
            if best is None or score > best[0]:
                best = (score, ang, d)
    return best


def main():
    geo = json.load(open(os.path.join(ROOT, 'design', 'geometry_pcb.json')))
    rob = RSSRobot(geo)
    s_axes = platform_stud_axes(rob)
    report = {}

    # ------------------------------------------------------------- base
    score, ang, d = choose_cluster(rob)
    print(f'controller at angle {ang:.1f} deg, offset {d:.1f} mm, clearance to cages {score:.2f} mm')
    r_board = 166.0
    feet = [60.0, 150.0, 240.0, 330.0]
    out = os.path.join(FAB, 'base')
    os.makedirs(out, exist_ok=True)
    B, fails, path = base.build(geo, out, ang, r_board, None, feet, cluster_offset=d)
    report['base'] = dict(route_failures={k: v for k, v in fails.items() if v}, drc=drc(path),
                          controller_angle=ang, controller_offset=d)
    import pcbnew
    b2 = pcbnew.LoadBoard(path)
    fab.bom_cpl(b2, out, 'base')
    export_fab(path, out)

    # ------------------------------------------------------- mechanical
    jobs = {
        'servo_side_plate': lambda p: parts.side_plate(p),
        'crank': lambda p: parts.crank(p, geo['c']),
        'stud_tab': lambda p: parts.stud_tab(p, platforms.PLATE_Z + geo['tab_drop']),
        'joint_tab': lambda p: parts.stud_tab(p, platforms.PLATE_Z),
        'finger': lambda p: parts.finger(p, platforms.PLATE_Z + 60.0),
        'platform_1': lambda p: platforms.platform_board(p, geo, s_axes, 1),
        'platform_2': lambda p: platforms.platform_board(p, geo, s_axes, 2),
    }
    for name, fn in jobs.items():
        out = os.path.join(FAB, name)
        os.makedirs(out, exist_ok=True)
        path = os.path.join(out, name + '.kicad_pcb')
        fn(path)
        report[name] = dict(drc=drc(path))
        export_fab(path, out)
    json.dump(report, open(os.path.join(FAB, 'build_report.json'), 'w'), indent=1)
    for k, v in report.items():
        print(k, v)


if __name__ == '__main__':
    main()
