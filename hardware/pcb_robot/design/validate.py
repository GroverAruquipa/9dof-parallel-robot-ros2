"""Checks of the RSS model and figures of the final geometry.

  - forward(inverse(x)) recovers x over the workspace set,
  - J and K against finite differences of the closure equations,
  - plan view and 3D view at home and with the gripper open.
"""

import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from evaluate import cage_polygon, evaluate, workspace
from rss_kinematics import RSSRobot

geo = json.load(open('geometry_pcb.json'))
rob = RSSRobot(geo)

# ------------------------------------------------------------ IK / FK
err = 0.0
for x in workspace(geo['home_z']):
    th = rob.inverse(x)
    xf = rob.forward(th, x0=rob.home)
    err = max(err, np.max(np.abs(xf - x)))
print('max |FK(IK(x)) - x| over the workspace set:', err)

# ------------------------------------------------- J, K vs finite diff.
x = np.array(rob.home)
x[3:6] = np.radians([5, -3, 4])
x[6:9] = np.radians([-2, 6, 1])
th = rob.inverse(x)
J, K = rob.jacobians(x, th)
h = 1e-6
# velocity form: d/dt |A - B|^2 / 2 = m.(Adot - Bdot); twist columns
def closure(xx, tt):
    m = rob.A(xx) - rob.B(tt)
    return 0.5 * np.einsum('ij,ij->i', m, m)
Jn = np.zeros_like(J)
for k in range(3):
    dx = np.zeros(9); dx[k] = h
    Jn[:, k] = (closure(x + dx, th) - closure(x - dx, th)) / (2 * h)
from rss_kinematics import rot_xyz
for blk, sl in ((3, slice(3, 6)), (6, slice(6, 9))):
    for k in range(3):
        w = np.zeros(3); w[k] = h
        def rotated(sign):
            xx = x.copy()
            Q = rot_xyz(x[sl])
            dQ = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]]) * sign
            from scipy.linalg import expm
            Qn = expm(dQ) @ Q
            a2 = np.arcsin(np.clip(Qn[0, 2], -1, 1))
            xx[sl] = [np.arctan2(-Qn[1, 2], Qn[2, 2]), a2, np.arctan2(-Qn[0, 1], Qn[0, 0])]
            return xx
        Jn[:, blk + k] = (closure(rotated(1), th) - closure(rotated(-1), th)) / (2 * h)
Kn = np.zeros_like(K)
for i in range(rob.n):
    dt = np.zeros(rob.n); dt[i] = h
    Kn[:, i] = -(closure(x, th + dt) - closure(x, th - dt)) / (2 * h)
print('max |J - J_fd| / max|J|:', np.max(np.abs(J - Jn)) / np.max(np.abs(J)))
print('max |K - K_fd| / max|K|:', np.max(np.abs(K - Kn)) / np.max(np.abs(K)))

res, _ = evaluate(geo)
print({k: round(float(v), 3) for k, v in res.items()})

# --------------------------------------------------------------- figures
def draw(ax, x, title):
    th = rob.inverse(x)
    A, B = rob.A(x), rob.B(th)
    S = rob.S
    t = np.linspace(0, 2 * np.pi, 120)
    ax.plot(166 * np.cos(t), 166 * np.sin(t), 0 * t, color='0.6', lw=0.8)
    for i in range(rob.n):
        col = 'tab:red' if rob.platform[i] == 1 else 'tab:blue'
        ax.plot(*np.c_[S[i], B[i]], color='k', lw=2.5)
        ax.plot(*np.c_[B[i], A[i]], color=col, lw=1.4)
        P = cage_polygon(rob, i).convex_hull
        px, py = P.exterior.xy
        ax.plot(px, py, 0 * np.array(px), color='0.4', lw=0.6)
    p = x[:3]
    for plat, col in ((1, 'tab:red'), (2, 'tab:blue')):
        idx = np.flatnonzero(rob.platform == plat)
        pts = np.vstack([A[idx], p])
        ax.plot_trisurf(pts[:, 0], pts[:, 1], pts[:, 2], color=col, alpha=0.25)
        Q = rot_xyz(x[3:6] if plat == 1 else x[6:9])
        sgn = -1 if plat == 1 else 1
        for fy in (20, -20):
            f0 = p + Q @ np.array([sgn * 5.0, fy, 6.0])
            f1 = p + Q @ np.array([sgn * 5.0, fy, -60.0])
            ax.plot(*np.c_[f0, f1], color=col, lw=3)
    ax.scatter(*p, color='k', s=15)
    ax.set_title(title, fontsize=9)
    ax.set_box_aspect((1, 1, 0.75))
    ax.set_xlim(-170, 170); ax.set_ylim(-170, 170); ax.set_zlim(0, 260)
    ax.view_init(22, -60)
    ax.set_xlabel('x (mm)'); ax.set_ylabel('y (mm)')

fig = plt.figure(figsize=(12, 5.4))
g = np.radians(25)
poses = [(rob.home, 'home, gripper closed'),
         (rob.home + np.r_[0, 0, 0, 0, -g / 2, 0, 0, g / 2, 0], 'gripper open 25 deg'),
         (rob.home + np.r_[15, -10, -10, np.radians(12), 0, np.radians(-10), np.radians(12), 0, np.radians(-10)],
          'translation + common rotation')]
for k, (xx, tt) in enumerate(poses):
    ax = fig.add_subplot(1, 3, k + 1, projection='3d')
    draw(ax, np.asarray(xx, dtype=float), tt)
plt.tight_layout()
plt.savefig('../docs/robot_poses.png', dpi=110)
print('figure written')
