"""Evaluation of a 5RSS-S-4RSS geometry over the required workspace.

Checks, for every pose of the workspace set:
  - inverse kinematics exists and the crank angle stays inside its range,
  - ball-link misalignment at the crank and at the platform,
  - distances crank-crank, crank-rod and rod-rod between neighbouring legs,
  - local conditioning 1/cond(K^-1 J) (dimensionless with a length scale),
  - servo torque for gravity + payload + grasp moment.
Footprint overlap of the servo cages is checked in top view.
"""

import itertools
import json
import sys

import numpy as np
from shapely.geometry import Polygon
from shapely import affinity
from shapely.ops import unary_union

from rss_kinematics import RSSRobot, Unreachable, seg_dist

DEG = np.pi / 180

# STS3215 body (Feetech drawing ST-3215-C044): 45.23 (L) x 24.73 (W) x 35 (H),
# shaft on the L x W face, 10 mm from the end of L; spline 3.4 mm above the face.
SERVO_L, SERVO_W, SERVO_H, SHAFT_FROM_END, SPLINE = 45.23, 24.73, 35.0, 10.0, 3.4
PLATE = 1.6           # FR4 thickness of the cage
HORN = 4.0            # horn thickness (to be measured on the received servo)
STUD_OFFSET = 5.5     # crank PCB mid-plane to ball centre (M3 ball stud, 4.8 mm ball)
FACE_TO_BALL = SPLINE + HORN + PLATE + STUD_OFFSET - PLATE / 2


def workspace(home_z):
    """Required poses: translations, common rotations and gripper opening."""
    poses = []
    for dx, dy, dz in itertools.product((-20, 0, 20), (-20, 0, 20), (-15, 0, 15)):
        poses.append([dx, dy, home_z + dz, 0, 0, 0, 0, 0, 0])
    for axis in range(3):
        for ang in (-15, -8, 8, 15):
            x = [0, 0, home_z, 0, 0, 0, 0, 0, 0]
            x[3 + axis] = x[6 + axis] = ang * DEG
            poses.append(x)
    # gripper: relative rotation about y, g = b2 - a2; g < 0 opens the fingers
    # (10 mm apart at g = 0, about 33 mm at g = -25 deg)
    for g in (10, 0, -10, -20, -30):
        for dz in (-10, 0, 10):
            poses.append([0, 0, home_z + dz, 0, -g / 2 * DEG, 0, 0, g / 2 * DEG, 0])
    # grasp combined with a common tilt
    for ang in (-10, 10):
        for axis in (0, 2):
            x = [0, 0, home_z, 0, 10 * DEG, 0, 0, -10 * DEG, 0]
            x[3 + axis] += ang * DEG
            x[6 + axis] += ang * DEG
            poses.append(x)
    return np.array(poses, dtype=float)


def platform_stud_axes(rob):
    """Platform tab normals chosen so that every rod lies in its tab plane at home."""
    th = rob.inverse(rob.home)
    u = rob.A(rob.home) - rob.B(th)
    s = np.cross(EZ_, u)
    return s / np.linalg.norm(s, axis=1)[:, None]


EZ_ = np.array([0.0, 0.0, 1.0])


def cage_polygon(rob, i):
    """Top-view footprint of servo i: cage side plates, crank sweep, connector."""
    leg = rob.geo['legs'][i]
    side = leg['side']
    h = rob.h[i][:2]
    u = side * rob.nrm[i][:2]                 # from the shaft face into the body
    F = rob.S[i][:2] + side * FACE_TO_BALL * rob.nrm[i][:2]
    half = SERVO_W / 2 + 0.135 + PLATE + 0.6   # plate outer face + solder fillet
    pts = [F + u * a + h * b for a in (-6.5, SERVO_H + 7.3) for b in (-half, half)]
    cage = Polygon(pts).convex_hull
    reach = rob.c + 7.0                        # crank tip + ball link
    cr = [F - u * a + h * b for a in (0.0, FACE_TO_BALL + 4.0) for b in (-reach, reach)]
    crank = Polygon(cr).convex_hull
    conn = [F + u * a + h * b for a in (SERVO_H + 7.3, SERVO_H + 16.0) for b in (-6.0, 6.0)]
    return unary_union([cage, crank, Polygon(conn).convex_hull])


def evaluate(geo, verbose=False):
    rob = RSSRobot(geo)
    th_home = rob.inverse(rob.home)
    s_plat = platform_stud_axes(rob)
    lim = geo['crank_range_deg'] * DEG
    W = workspace(geo['home_z'])
    res = dict(reach=True, n_unreach=0, crank_margin=np.inf, mis_crank=0.0, mis_plat=0.0,
               d_crank=np.inf, d_rod=np.inf, inv_cond=np.inf, tau=0.0)
    order = np.argsort([leg['psi_deg'] % 360 for leg in geo['legs']])
    pairs = [(order[k], order[(k + 1) % rob.n]) for k in range(rob.n)]
    L = geo['r_p']
    for x in W:
        try:
            th = rob.inverse(x)
        except Unreachable:
            res['reach'] = False
            res['n_unreach'] += 1
            if verbose:
                print('unreachable', np.round(x, 3))
            continue
        dth = np.arctan2(np.sin(th - th_home), np.cos(th - th_home))
        res['crank_margin'] = min(res['crank_margin'], np.min(lim - np.abs(dth)) / DEG)
        mc, mp = rob.ball_misalignment(x, th, s_plat)
        res['mis_crank'] = max(res['mis_crank'], mc.max() / DEG)
        res['mis_plat'] = max(res['mis_plat'], mp.max() / DEG)
        A, B = rob.A(x), rob.B(th)
        for i, j in pairs:
            res['d_crank'] = min(res['d_crank'], seg_dist(rob.S[i], B[i], rob.S[j], B[j]),
                                 seg_dist(rob.S[i], B[i], B[j], A[j]),
                                 seg_dist(rob.S[j], B[j], B[i], A[i]))
            res['d_rod'] = min(res['d_rod'], seg_dist(B[i] + 0.1 * (A[i] - B[i]), A[i] - 0.1 * (A[i] - B[i]),
                                                      B[j] + 0.1 * (A[j] - B[j]), A[j] - 0.1 * (A[j] - B[j])))
        J, K = rob.jacobians(x, th)
        Jn = J.copy()
        Jn[:, 3:] /= L
        M = np.linalg.solve(K, Jn)
        sv = np.linalg.svd(M, compute_uv=False)
        res['inv_cond'] = min(res['inv_cond'], sv[-1] / sv[0])
        # gravity on both platforms (m_plat kg, centre at p) + payload + grasp moment
        g = 9.81
        f = np.array([0, 0, -(geo['m_platforms'] + geo['payload']) * g])
        grasp = geo['grasp_moment_Nmm']
        w = np.concatenate([f, [0, -grasp, 0], [0, grasp, 0]])
        for fx in (np.zeros(3), np.array([geo['side_force'], 0, 0]), np.array([0, geo['side_force'], 0])):
            w2 = w.copy()
            w2[:3] += fx
            tau = rob.torques(x, w2)
            res['tau'] = max(res['tau'], np.max(np.abs(tau)))
    polys = [cage_polygon(rob, i) for i in range(rob.n)]
    overlap = 0.0
    for i, j in itertools.combinations(range(rob.n), 2):
        overlap += polys[i].intersection(polys[j]).area
    res['overlap_mm2'] = overlap
    res['footprint_radius'] = max(np.max(np.hypot(*np.array(p.convex_hull.exterior.coords).T)) for p in polys)
    return res, rob


if __name__ == '__main__':
    path = sys.argv[1] if len(sys.argv) > 1 else 'geometry_pcb.json'
    geo = json.load(open(path))
    res, rob = evaluate(geo, verbose=True)
    for k, v in res.items():
        print(f'{k:>18s}: {v}')
    th = rob.inverse(rob.home)
    print('home crank angles (deg):', np.round(th / DEG, 1))
