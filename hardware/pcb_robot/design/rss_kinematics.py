"""Kinematics of the PCB version of the 9-DoF robot: 5RSS-S-4RSS.

The linear actuators of the 5PSS-S-4PSS prototype are replaced by Feetech
STS3215 serial-bus servos driving cranks.  Units: millimetres and radians.

Leg i (servo i):
    S_i = R_s r_i + e_i n_i + h_s z                 crank pivot
    B_i = S_i + c (cos(th_i) h_i + sin(th_i) z)     crank tip (ball stud)
    A_i = p + Q a_i                                 platform ball stud
    |A_i - B_i| = l

r_i = (cos psi_i, sin psi_i, 0), t_i = z x r_i, h_i = cos(g_i) r_i + sin(g_i) t_i
and n_i = z x h_i, g_i being the yaw of servo i.  The servo shaft is along
n_i, so the crank turns in the vertical plane spanned by h_i and z.
Q = Q1 for legs on platform 1, Q2 otherwise; both platforms share the centre
of the central spherical joint, p.  The pose is
x = [px, py, pz, a1, a2, a3, b1, b2, b3] with Q1 = Qx(a1)Qy(a2)Qz(a3) and
Q2 = Qx(b1)Qy(b2)Qz(b3), as in ninedof_kinematics.
"""

import json
import numpy as np

EZ = np.array([0.0, 0.0, 1.0])


def rot_x(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rot_xyz(a):
    return rot_x(a[0]) @ rot_y(a[1]) @ rot_z(a[2])


class Unreachable(ValueError):
    pass


class RSSRobot:
    def __init__(self, geo):
        self.geo = geo
        legs = geo['legs']
        self.n = len(legs)
        psi = np.radians([leg['psi_deg'] for leg in legs])
        self.r = np.stack([np.cos(psi), np.sin(psi), 0 * psi], axis=1)
        self.t = np.cross(EZ, self.r)
        # crank plane: horizontal in-plane direction h_i (yaw gamma_i from r_i)
        # and normal n_i = z x h_i (servo shaft and crank stud axis)
        gam = np.radians([leg.get('yaw_deg', 0.0) for leg in legs])
        self.h = np.cos(gam)[:, None] * self.r + np.sin(gam)[:, None] * self.t
        self.nrm = np.cross(EZ, self.h)
        self.platform = np.array([leg['platform'] for leg in legs])
        e = np.array([leg['e'] for leg in legs], dtype=float)
        self.S = geo['R_s'] * self.r + e[:, None] * self.nrm + geo['h_s'] * EZ
        phi = np.radians([leg['phi_deg'] for leg in legs])
        self.a = np.stack([geo['r_p'] * np.cos(phi), geo['r_p'] * np.sin(phi),
                           np.full(self.n, -geo['tab_drop'])], axis=1)
        self.c = float(geo['c'])
        self.l = float(geo['l'])
        self.branch = np.array([leg['branch'] for leg in legs], dtype=float)
        self.home = np.array([0, 0, geo['home_z'], 0, 0, 0, 0, 0, 0], dtype=float)
        self.names = [leg['name'] for leg in legs]

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls(json.load(f))

    def split(self, x):
        x = np.asarray(x, dtype=float)
        return x[:3], rot_xyz(x[3:6]), rot_xyz(x[6:9])

    def A(self, x):
        p, Q1, Q2 = self.split(x)
        return np.array([p + (Q1 if self.platform[i] == 1 else Q2) @ self.a[i]
                         for i in range(self.n)])

    def B(self, th):
        th = np.asarray(th)
        return self.S + self.c * (np.cos(th)[:, None] * self.h + np.sin(th)[:, None] * EZ)

    def inverse(self, x):
        d = self.A(x) - self.S
        E = 2 * self.c * np.einsum('ij,ij->i', d, self.h)
        F = 2 * self.c * d[:, 2]
        G = np.einsum('ij,ij->i', d, d) + self.c ** 2 - self.l ** 2
        H = np.hypot(E, F)
        ratio = G / H
        if np.any(np.abs(ratio) > 1):
            bad = [self.names[i] for i in np.flatnonzero(np.abs(ratio) > 1)]
            raise Unreachable('no IK solution for ' + ', '.join(bad))
        th = np.arctan2(F, E) + self.branch * np.arccos(ratio)
        return np.arctan2(np.sin(th), np.cos(th))

    def jacobians(self, x, th):
        """J cdot = K thdot, cdot = [pdot, w1, w2]."""
        p, Q1, Q2 = self.split(x)
        A, B = self.A(x), self.B(th)
        m = A - B
        dB = self.c * (-np.sin(th)[:, None] * self.h + np.cos(th)[:, None] * EZ)
        J = np.zeros((self.n, 9))
        K = np.zeros((self.n, self.n))
        for i in range(self.n):
            Q = Q1 if self.platform[i] == 1 else Q2
            col = 3 if self.platform[i] == 1 else 6
            J[i, :3] = m[i]
            J[i, col:col + 3] = np.cross(Q @ self.a[i], m[i])
            K[i, i] = m[i] @ dB[i]
        return J, K

    def torques(self, x, wrench):
        """Servo torques (N m) for an external wrench on the platforms.

        wrench = [f (N), moment on platform 1 (N mm), moment on platform 2 (N mm)]
        applied by the environment.  Static balance: J^T lam + wrench = 0,
        servo torque tau_i = K_ii lam_i (N mm).
        """
        th = self.inverse(x)
        J, K = self.jacobians(x, th)
        lam = np.linalg.solve(J.T, -np.asarray(wrench, dtype=float))
        return -(K @ lam) / 1000.0

    def ball_misalignment(self, x, th, stud_axes_platform):
        """Angle (rad) between each rod and the plane normal to its studs.

        The crank studs are along t_i (normal to the crank PCB).  The platform
        studs are along Q s_i, s_i normal to the platform tab.
        """
        p, Q1, Q2 = self.split(x)
        u = self.A(x) - self.B(th)
        u /= np.linalg.norm(u, axis=1)[:, None]
        crank = np.arcsin(np.abs(np.einsum('ij,ij->i', u, self.nrm)))
        plat = np.empty(self.n)
        for i in range(self.n):
            Q = Q1 if self.platform[i] == 1 else Q2
            plat[i] = np.arcsin(abs(u[i] @ (Q @ stud_axes_platform[i])))
        return crank, plat

    def forward(self, th, x0=None, tol=1e-10, iters=60):
        x = np.array(self.home if x0 is None else x0, dtype=float)
        B = self.B(th)
        for _ in range(iters):
            m = self.A(x) - B
            f = np.einsum('ij,ij->i', m, m) - self.l ** 2
            if np.max(np.abs(f)) < tol:
                return x
            D = np.empty((self.n, 9))
            for k in range(9):
                dx = np.zeros(9)
                dx[k] = 1e-7
                mk = self.A(x + dx) - B
                D[:, k] = (np.einsum('ij,ij->i', mk, mk) - self.l ** 2 - f) / 1e-7
            x -= np.linalg.lstsq(D, f, rcond=None)[0]
        raise RuntimeError('FK did not converge')


def seg_dist(p1, q1, p2, q2):
    """Minimum distance between segments p1q1 and p2q2."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    c, b = d1 @ r, d1 @ d2
    den = a * e - b * b
    s = np.clip((b * f - c * e) / den, 0, 1) if den > 1e-12 else 0.0
    t = (b * s + f) / e
    if t < 0:
        t, s = 0.0, np.clip(-c / a, 0, 1)
    elif t > 1:
        t, s = 1.0, np.clip((b - c) / a, 0, 1)
    return np.linalg.norm(p1 + d1 * s - (p2 + d2 * t))
