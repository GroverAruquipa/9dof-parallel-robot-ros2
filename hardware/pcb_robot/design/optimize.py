"""Search of the servo yaws, platform attachment angles and link lengths.

Minimises the worst servo torque over the required workspace and load cases
under the constraints: 1/cond(K^-1 J) above a floor, reachable, crank margin, ball-link misalignment, distances
between neighbouring legs, servo torque and no overlap of the servo cages.
"""

import json
import sys

import numpy as np
from scipy.optimize import differential_evolution

from evaluate import evaluate
from make_geo import build, psi

NAMES = list(psi)
LIM = dict(mis=24.0, d_crank=14.0, d_rod=8.0, margin=8.0, inv_cond=0.01)


def geo_from(v):
    c, l, r_p, home_z, R_s = v[:5]
    yaw = v[5:14]
    dphi = v[14:23]
    side = v[23:32]
    g = build(R_s=R_s, c=c, l=l, r_p=r_p, home_z=home_z, branch=-1)
    for k, leg in enumerate(g['legs']):
        leg['yaw_deg'] = float(yaw[k])
        leg['phi_deg'] = float(leg['psi_deg'] + dphi[k])
        leg['side'] = 1 if side[k] >= 0 else -1
    return g


def cost(v):
    g = geo_from(v)
    try:
        r, _ = evaluate(g)
    except Exception:
        return 100.0
    pen = 0.0
    pen += 0.5 * r['n_unreach']
    pen += max(0, LIM['margin'] - r['crank_margin']) / 10
    pen += max(0, r['mis_crank'] - LIM['mis']) / 10 + max(0, r['mis_plat'] - LIM['mis']) / 10
    pen += max(0, LIM['d_crank'] - r['d_crank']) / 10 + max(0, LIM['d_rod'] - r['d_rod']) / 10
    pen += r['overlap_mm2'] / 200
    pen += max(0, r['footprint_radius'] - 158) / 20
    pen += max(0, LIM['inv_cond'] - r['inv_cond']) * 100
    # attachment tabs need room: 16 mm between the ball centres of a platform
    pts = [(leg['platform'], g['r_p'] * np.array([np.cos(np.radians(leg['phi_deg'])), np.sin(np.radians(leg['phi_deg']))]))
           for leg in g['legs']]
    for a in range(len(pts)):
        for b in range(a + 1, len(pts)):
            if pts[a][0] == pts[b][0]:
                pen += max(0, 16.0 - np.linalg.norm(pts[a][1] - pts[b][1])) / 4
    # each platform stays on its own side of the gripper hinge (x = 0)
    for leg in g['legs']:
        x = g['r_p'] * np.cos(np.radians(leg['phi_deg']))
        pen += max(0, 14.0 - (-x if leg['platform'] == 1 else x)) / 5
    # objective: worst servo torque (N m) over workspace and load cases
    return min(r['tau'], 5.0) + pen


if __name__ == '__main__':
    bounds = ([(20, 34), (100, 160), (45, 80), (100, 200), (95, 130)]
              + [(-90, 90)] * 9 + [(-45, 45)] * 9 + [(-1, 1)] * 9)
    if len(sys.argv) > 2:
        # local refinement around a previous solution
        g0 = json.load(open(sys.argv[2]))
        v0 = np.concatenate([[g0['c'], g0['l'], g0['r_p'], g0['home_z'], g0['R_s']],
                             [leg['yaw_deg'] for leg in g0['legs']],
                             [(leg['phi_deg'] - leg['psi_deg'] + 180) % 360 - 180 for leg in g0['legs']],
                             [0.5 * leg['side'] for leg in g0['legs']]])
        # push the attachment points to their own side of the hinge before searching
        for k, leg in enumerate(g0['legs']):
            for _ in range(200):
                x = g0['r_p'] * np.cos(np.radians(leg['psi_deg'] + v0[14 + k]))
                if (-x if leg['platform'] == 1 else x) >= 15.0:
                    break
                step = 1.0 if (leg['platform'] == 1) == (np.sin(np.radians(leg['psi_deg'] + v0[14 + k])) > 0) else -1.0
                v0[14 + k] += step
        rng = np.random.default_rng(1)
        lo, hi = np.array([b[0] for b in bounds]), np.array([b[1] for b in bounds])
        span = np.concatenate([[1.5, 4, 3, 4, 3], [10] * 9, [8] * 9, [0] * 9])
        init = np.clip(v0 + rng.normal(0, 1, (120, len(v0))) * span, lo, hi)
        init[0] = v0
        res = differential_evolution(cost, bounds, init=init, maxiter=int(sys.argv[1]), seed=4,
                                     polish=False, workers=-1, updating='deferred', tol=1e-7)
        g = geo_from(res.x)
        json.dump(g, open('geometry_pcb.json', 'w'), indent=1)
        r, _ = evaluate(g)
        print('cost', res.fun)
        for k, v in r.items():
            print(f'{k:>18s}: {v}')
        sys.exit()
    # seed: hexapod-like legs, crank planes nearly tangential, alternating
    rng = np.random.default_rng(0)
    seeds = []
    for k in range(40):
        sgn = np.array([1, -1, 1, -1, 1, 1, -1, 1, -1]) * (1 if k % 2 == 0 else -1)
        v = np.concatenate([[26, 125, 60, 150, 112], sgn * rng.uniform(55, 75, 9),
                            sgn * rng.uniform(10, 30, 9), sgn * 0.5])
        seeds.append(np.clip(v, [b[0] for b in bounds], [b[1] for b in bounds]))
    init = np.vstack([seeds, rng.uniform([b[0] for b in bounds], [b[1] for b in bounds], (len(bounds) * 12 - 40, len(bounds)))])
    res = differential_evolution(cost, bounds, init=init, maxiter=int(sys.argv[1]) if len(sys.argv) > 1 else 60,
                                 popsize=12, seed=3, polish=False, workers=-1,
                                 updating='deferred', tol=1e-6)
    g = geo_from(res.x)
    json.dump(g, open('geometry_pcb.json', 'w'), indent=1)
    r, _ = evaluate(g)
    print('cost', res.fun)
    for k, v in r.items():
        print(f'{k:>18s}: {v}')
