#!/usr/bin/python3
# -*- coding: utf-8 -*-
'''Offline test of the Task 4 EKF (src/amsagv/amsagv/localisation_gps.py), no robot or ROS needed.

  python3 tools/ekf_offline_test.py            (from the repository root)

1. Jacobians A, F, C of the EKF against numerical derivatives.
2. A simulated drive: true robot = odometry model with the real D; the odometry the EKF gets has a
   1 % distance error, a 2 deg cart-angle bias and noise; the GPS (marker, M in front of the rear
   axle) has 0.10 m noise at 2 Hz like the lab's virtual GPS, plus a few outliers.
   Prints the position/heading error of odometry alone, raw GPS and the EKF.
3. The start-pose fit (odometry path -> GPS points) used when the start heading is unknown.
'''
import os, sys
from math import *
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'amsagv'))

# Without ROS (e.g. a laptop with only Python + numpy): the EKF class itself needs no ROS, but its file
# imports the ROS libraries for the node. Replace them with empty stand-ins so the import works.
try:
    import rclpy  # noqa: F401
except ImportError:
    import importlib.abc, importlib.machinery
    from unittest.mock import MagicMock

    class _RosStub(importlib.abc.MetaPathFinder, importlib.abc.Loader):
        PREFIXES = ('rclpy', 'tf2_ros', 'geometry_msgs', 'nav_msgs', 'sensor_msgs', 'std_msgs',
                    'amsagv_msgs', 'builtin_interfaces', 'rcl_interfaces')

        def find_spec(self, name, path, target=None):
            if name.split('.')[0] in self.PREFIXES:
                return importlib.machinery.ModuleSpec(name, self, is_package=True)
            return None

        def create_module(self, spec):
            module = MagicMock()
            module.__path__ = []
            return module

        def exec_module(self, module):
            pass

    sys.meta_path.insert(0, _RosStub())
    print('(ROS not installed: ROS libraries replaced by stand-ins, the EKF maths runs unchanged)\n')

from amsagv.localisation_gps import Ekf, fit_start_pose
from amsagv.ams import wrap_to_pi

D, M = 0.1207, 0.030
rng = np.random.default_rng(1)


def f(x, dd, gamma, D=D):
    return np.array([x[0] + dd*cos(gamma)*cos(x[2]), x[1] + dd*cos(gamma)*sin(x[2]), x[2] + dd*sin(gamma)/D])


# 1. Jacobians ------------------------------------------------------------------------------------
def numeric_jacobian(fun, v, eps=1e-6):
    J = []
    for i in range(len(v)):
        dv = np.zeros(len(v)); dv[i] = eps
        J.append((fun(v + dv) - fun(v - dv))/(2*eps))
    return np.array(J).T

x0, dd, g = np.array([0.3, -0.2, 0.7]), 0.004, 0.4
A_num = numeric_jacobian(lambda x: f(x, dd, g), x0)
F_num = numeric_jacobian(lambda w: f(x0, dd + w[0], g + w[1]), np.zeros(2))
C_num = numeric_jacobian(lambda x: np.array([x[0] + M*cos(x[2]), x[1] + M*sin(x[2])]), x0)
ekf = Ekf(D, M, 0.02, radians(2.0), 0.1)
ekf.x, ekf.P = x0.copy(), np.zeros((3, 3))
# Read A and F back from P = A P A^T + F Q F^T with P = 0 and unit Q is not possible directly,
# so rebuild them exactly as in Ekf.predict:
cg, sg, cp, sp = cos(g), sin(g), cos(x0[2]), sin(x0[2])
A = np.array([[1, 0, -dd*cg*sp], [0, 1, dd*cg*cp], [0, 0, 1]])
F = np.array([[cg*cp, -dd*sg*cp], [cg*sp, -dd*sg*sp], [sg/D, dd*cg/D]])
C = np.array([[1, 0, -M*sin(x0[2])], [0, 1, M*cos(x0[2])]])
print('1. Jacobians (max |analytic - numeric|):  A %.1e  F %.1e  C %.1e' %
      (abs(A - A_num).max(), abs(F - F_num).max(), abs(C - C_num).max()))
# and check that Ekf.predict uses the same A/F: compare its covariance with A P A^T + F Q F^T
P0 = np.diag([0.01, 0.02, 0.03]); ekf.x, ekf.P = x0.copy(), P0.copy(); ekf.predict(dd, g)
Q = np.diag([(0.02*dd)**2, radians(2.0)**2])
print('   Ekf.predict covariance vs A P A^T + F Q F^T: %.1e' % abs(ekf.P - (A@P0@A.T + F@Q@F.T)).max())


# 2. Simulated drive --------------------------------------------------------------------------------
dt, v, T = 0.02, 0.10, 120.0                    # 50 Hz odometry, 0.1 m/s, 2 min (12 m)
truth = np.array([0.5, 0.5, 0.0])
odo = truth.copy()                               # odometry alone (dead reckoning), started correctly
ekf = Ekf(D, M, 0.02, radians(15.0), 0.10)          # same defaults as the node
ekf.x, ekf.P = truth.copy(), np.diag([0.01, 0.01, radians(5)**2])
err_odo, err_ekf, err_gps, err_phi_odo, err_phi_ekf, rejected = [], [], [], [], [], 0
for k in range(int(T/dt)):
    t = k*dt
    gamma_true = 0.5*sin(2*pi*t/20.0) + 0.3*sin(2*pi*t/7.0)        # curvy line, |gamma| < 0.8 rad
    dd_true = v*dt
    truth = f(truth, dd_true, gamma_true)
    # What agv.py would report: 1 % scale error, 2 deg cart-angle bias, small noise
    dd_meas = dd_true*1.01 + rng.normal(0, 0.002*dd_true)
    gamma_meas = gamma_true + radians(2.0) + rng.normal(0, radians(0.5))
    odo = f(odo, dd_meas, gamma_meas)
    ekf.predict(dd_meas, gamma_meas)
    if k % 25 == 0:                                                 # GPS at 2 Hz
        z = truth[:2] + M*np.array([cos(truth[2]), sin(truth[2])]) + rng.normal(0, 0.10, 2)
        if rng.random() < 0.02:
            z += rng.normal(0, 1.0, 2)                              # rare large outlier
        if not ekf.correct(z[0], z[1], gate=13.8):
            rejected += 1
        err_gps.append(np.hypot(*(z - truth[:2] - M*np.array([cos(truth[2]), sin(truth[2])]))))
    err_odo.append(np.hypot(*(odo[:2] - truth[:2])))
    err_ekf.append(np.hypot(*(ekf.x[:2] - truth[:2])))
    err_phi_odo.append(abs(wrap_to_pi(odo[2] - truth[2])))
    err_phi_ekf.append(abs(wrap_to_pi(ekf.x[2] - truth[2])))

half = len(err_ekf)//2
print('2. Simulated drive, %.0f m in %.0f s (errors over the second half, after start-up):' % (v*T, T))
print('   odometry alone : position RMS %.3f m, max %.3f m; heading RMS %.1f deg (grows without bound)' %
      (sqrt(np.mean(np.square(err_odo[half:]))), max(err_odo), degrees(sqrt(np.mean(np.square(err_phi_odo[half:]))))))
print('   raw GPS        : position RMS %.3f m' % sqrt(np.mean(np.square(err_gps))))
print('   EKF            : position RMS %.3f m, max %.3f m; heading RMS %.1f deg; %d GPS points rejected' %
      (sqrt(np.mean(np.square(err_ekf[half:]))), max(err_ekf[half:]), degrees(sqrt(np.mean(np.square(err_phi_ekf[half:])))), rejected))
print('   EKF 2-sigma position bound at the end: %.3f m' % (2*sqrt(max(np.linalg.eigvalsh(ekf.P[:2, :2])))))


# 3. Start-pose fit ---------------------------------------------------------------------------------
true_start = np.array([1.2, 0.4, radians(130.0)])
truth, odo = true_start.copy(), np.zeros(3)      # odometry starts at (0, 0, 0) in its own frame
odom_poses, gps = [], []
for k in range(int(6.0/dt)):                     # 6 s at 0.1 m/s = 0.6 m
    gamma = 0.2*sin(2*pi*k*dt/5.0)
    truth, odo = f(truth, v*dt, gamma), f(odo, v*dt, gamma)
    if k % 25 == 0:
        odom_poses.append(tuple(odo))
        gps.append(truth[:2] + M*np.array([cos(truth[2]), sin(truth[2])]) + rng.normal(0, 0.10, 2))
theta, tr = fit_start_pose(odom_poses, gps, M)
x, y = np.array([[cos(theta), -sin(theta)], [sin(theta), cos(theta)]]) @ odo[:2] + tr
print('3. Start-pose fit after 0.6 m (%d GPS points): position error %.3f m, heading error %.1f deg' %
      (len(gps), np.hypot(x - truth[0], y - truth[1]), degrees(abs(wrap_to_pi(odo[2] + theta - truth[2])))))
