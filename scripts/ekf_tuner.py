#!/usr/bin/env python3
"""
Offline Q/R tuner for kalman_pos_node, no ROS graph needed.

The script contains a Python port of the four EKFs kalman_pos_node switches between
(CombinedVehicleModel: dynamic/kinematic x with/without GNSS position). It replays
recorded MCAP bags through the port, cuts the GNSS for a few seconds at many points of
the drive (simulated outages) and measures how far the dead-reckoned position drifts from
the GNSS track. Then it searches the diagonal Q/R entries (log scale) that minimize that
drift, keeping an eye on the tracking error while GNSS is available.

  ros2 run kalman_pos ekf_tuner.py TRAIN1.mcap TRAIN2.mcap --test TEST.mcap \\
      --launch src/kalman_pos/launch/kalman_pos_nissan1.launch.py \\
      --params precheck.yaml -o tuned_qr.yaml --plot tuned_qr.png --verify

Node parameters (topics, loop rate, vehicle parameters, invert_yaw_rate, ...) are read from
a launch file (--launch) and/or a ROS 2 parameter YAML (--params, e.g. mcap_precheck.py
output), later sources override earlier ones; --set key=value overrides both.

Q/R baseline: the defaults of initEKFMatrices() in src/CombinedVehicleModel.cpp (read from
the source tree next to this script, or --matrices-from; else the copy embedded below),
overridden by the node's ekf_* parameters from --launch / --params / --set. The result is
printed as ekf_* parameters for the vehicle's launch file (--params-out writes them as a
ROS 2 parameter YAML). --cpp writes them as C++ lines, for reference only: the defaults in
initEKFMatrices() are meant to stay, per-vehicle values go to the launch file.

--verify replays one bag through the compiled filter (ekf_replay) and checks that the
Python port gives the same trajectory, with the baseline and the tuned matrices.
"""

import argparse
import ast
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mcap_precheck as pc  # noqa: E402  (bag reading and topic detection)

try:
    from numba import njit
    HAVE_NUMBA = True
except ImportError:  # pragma: no cover
    HAVE_NUMBA = False

    def njit(*args, **kwargs):
        if args and callable(args[0]):
            return args[0]
        return lambda f: f


# --------------------------------------------------------------------------- #
# Filter configuration (mirrors src/CombinedVehicleModel.cpp initEKFMatrices)
# --------------------------------------------------------------------------- #
# key -> (C++ member, diagonal, names of the diagonal entries). The diagonals are a copy of
# initEKFMatrices(), used only when that file cannot be read (load_cpp_matrices).
MATRICES = {
    "qdw": ("iQDyn_wEKFwExtPos1_m", [0.0145, 1.4821, 1.929482792522855e-04, 2.002, 1.9060],
            ["beta", "yaw_rate", "yaw", "x", "y"]),
    "rdw": ("iRDyn_wEKFwExtPos1_m", [3.729484658649690e-04, 1.750794749765446, 1.543640292721019,
                                     10.0, 10.0],
            ["yaw_rate", "yaw", "lat_acc", "x(gnss cov)", "y(gnss cov)"]),
    "qdo": ("iQDyn_wEKFwoExtPos_m", [0.0145, 1.4821, 1.929482792522855e-04, 2.002, 1.9060],
            ["beta", "yaw_rate", "yaw", "x", "y"]),
    "rdo": ("iRDyn_wEKFwoExtPos_m", [3.729484658649690e-04, 1.750794749765446, 1.543640292721019],
            ["yaw_rate", "yaw(model)", "lat_acc"]),
    "qkw": ("iQKin_wEKFwExtPos1_m", [1.7508, 1.7508, 2.0, 2.0, 0.02],
            ["v_long", "v_lat", "x", "y", "yaw"]),
    "rkw": ("iRKin_wEKFwExtPos1_m", [0.5, 0.5, 10.0, 10.0, 1.75],
            ["v_long", "v_lat", "x(gnss cov)", "y(gnss cov)", "yaw_rate"]),
    "qko": ("iQKin_wEKFwoExtPos_m", [1.7508, 1.7508, 2.0, 2.0, 0.02],
            ["v_long", "v_lat", "x", "y", "yaw"]),
    "rko": ("iRKin_wEKFwoExtPos_m", [0.5, 0.5, 1.75],
            ["v_long", "v_lat", "yaw_rate"]),
}
ORDER = ["qdw", "rdw", "qdo", "rdo", "qkw", "rkw", "qko", "rko"]
# key -> (node parameter, diagonal entries it holds); the R parameters leave out the GNSS
# position entries, which come from the GNSS covariance (cCombinedVehicleModel::ekfMatrixParams)
PARAM_OF = {
    "qdw": ("ekf_q_dyn_gnss", (0, 1, 2, 3, 4)),
    "rdw": ("ekf_r_dyn_gnss", (0, 1, 2)),
    "qdo": ("ekf_q_dyn_no_gnss", (0, 1, 2, 3, 4)),
    "rdo": ("ekf_r_dyn_no_gnss", (0, 1, 2)),
    "qkw": ("ekf_q_kin_gnss", (0, 1, 2, 3, 4)),
    "rkw": ("ekf_r_kin_gnss", (0, 1, 4)),
    "qko": ("ekf_q_kin_no_gnss", (0, 1, 2, 3, 4)),
    "rko": ("ekf_r_kin_no_gnss", (0, 1, 2)),
}
# Entries that are tuned by default: the dynamic model runs above kinematic_model_max_speed,
# i.e. whenever the car drives. The GNSS position entries of R come from the NavSatFix
# covariance (or gnss_default_covariance). Q of x/y in the filters without GNSS cannot change
# the estimate (positions are not measured there), so they are left out. x and y are tied:
# the map frame axes are interchangeable.
TUNE_DYN = [("qdw", (i,)) for i in range(3)] + [("qdw", (3, 4))] + \
           [("rdw", (i,)) for i in range(3)] + \
           [("qdo", (i,)) for i in range(3)] + [("rdo", (i,)) for i in range(3)]
TUNE_KIN = [("qkw", (i,)) for i in (0, 1, 4)] + [("qkw", (2, 3))] + \
           [("rkw", (i,)) for i in (0, 1, 4)] + \
           [("qko", (i,)) for i in (0, 1, 4)] + [("rko", (i,)) for i in range(3)]


def entry_name(k, idx):
    if k == "gnss_cov":
        return "gnss_default_covariance"
    names = "/".join(MATRICES[k][2][i] for i in idx)
    return f"{MATRICES[k][0]}({','.join(str(i) for i in idx)}) {names}"


CPP_SOURCE = os.path.join(os.path.dirname(os.path.realpath(__file__)), os.pardir, "src",
                          "CombinedVehicleModel.cpp")


def load_cpp_matrices(path):
    """Diagonals of the eight Q/R matrices as cCombinedVehicleModel::initEKFMatrices() sets them.

    Returns ({key: diagonal}, [warnings]). Raises ValueError if a diagonal entry is missing or
    is not a plain number.
    """
    with open(path, errors="replace") as fh:
        text = fh.read()
    m = re.search(r"void\s+cCombinedVehicleModel::initEKFMatrices\s*\(\s*(?:void)?\s*\)\s*\{", text)
    if not m:
        raise ValueError("cCombinedVehicleModel::initEKFMatrices() not found")
    body = text[m.end():]
    end = re.search(r"^\}", body, re.M)
    body = body[:end.start()] if end else body
    body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
    body = re.sub(r"//[^\n]*", "", body)
    out, warnings = {}, []
    for k in ORDER:
        member, default, _ = MATRICES[k]
        n = len(default)
        mat = np.zeros((n, n))
        seen = np.zeros((n, n), dtype=bool)
        for i, j, v in re.findall(rf"\b{member}\(\s*(\d+)\s*,\s*(\d+)\s*\)\s*=\s*([^;]*);", body):
            i, j = int(i), int(j)
            if i >= n or j >= n:
                raise ValueError(f"{member}({i}, {j}) is outside the {n}x{n} matrix")
            try:
                mat[i, j] = float(v)
            except ValueError:
                raise ValueError(f"{member}({i}, {j}) = {v.strip()}: not a plain number")
            seen[i, j] = True
        missing = [i for i in range(n) if not seen[i, i]]
        if missing:
            raise ValueError(f"{member}: diagonal entries {missing} not set")
        if np.any(mat - np.diag(np.diag(mat))):
            warnings.append(f"{member} has non-zero off-diagonal entries; the tuner uses only "
                            f"the diagonal")
        out[k] = [float(x) for x in np.diag(mat)]
    return out, warnings

NODE_DEFAULTS = {
    "gnss_pose_topic": "gps/duro/current_pose",
    "vehicle_status_topic": "vehicle_status",
    "vehicle_steering_tire_angle_topic": "vehicle_steering_tire_angle",
    "legacy_twist": True,
    "gnss_covariance_topic": "gps/duro/fix",
    "imu_topic": "imu/data",
    "loop_rate_hz": 60,
    "gnss_accuracy_limit": 10.0,
    "gnss_default_covariance": 15.0,
    "kinematic_model_max_speed": 0.3,
    "invert_yaw_rate": False,
    "vehicle_param_c1": 3000.0,
    "vehicle_param_c2": 3000.0,
    "vehicle_param_m": 180.0,
    "vehicle_param_jz": 270.0,
    "vehicle_param_l1": 0.624,
    "vehicle_param_l2": 0.676,
    "vehicle_param_swr": 1.0,
}

# Input columns (one row per timer tick) and model state columns.
ST, V, AX, AY, WZ, X1, Y1, YAW1 = range(8)
BETA, YR, YAW, LAY, PX, PY, VX, VY = range(8)
SNAP = 8 + 8 + 4 * 25  # model states, previous measurement, four P matrices


# --------------------------------------------------------------------------- #
# Python port of the filters (numba-compiled when available)
# --------------------------------------------------------------------------- #
@njit(cache=True, nogil=True)
def _kf(xpre, P, F, Q, H, R, y, h):
    Ppre = F @ P @ F.T + Q
    PHt = Ppre @ H.T
    S = H @ PHt + R
    K = PHt @ np.linalg.inv(S)
    x = xpre + K @ (y - h)
    Pn = (np.eye(5) - K @ H) @ Ppre
    return x, Pn


@njit(cache=True, nogil=True)
def _dyn(S, PM, M, P, Q, R, gnss, Ts, veh):
    """dyn_wEKFwExtPos1_Estimate / dyn_wEKFwoExtPos_Estimate(pUseYawAngle_b=false)."""
    c1, c2, m, jz, l1, l2 = veh[0], veh[1], veh[2], veh[3], veh[4], veh[5]
    beta0, yr0, yaw0, ay0, x0, y0 = S[BETA], S[YR], S[YAW], S[LAY], S[PX], S[PY]
    v = PM[V]
    vc = M[V]
    if v != 0.0:
        yr = (beta0 * Ts * (c2 * l2 - c1 * l1) / jz
              + yr0 * (1 - Ts * (c2 * (l2 * l2) + c1 * (l1 * l1)) / (v * jz))
              + PM[ST] * Ts * c1 * l1 / jz)
    else:
        yr = 0.0
    yaw = (yr0 * Ts) + yaw0
    if v != 0.0 and (m * (v * v)) - 1 != 0.0:
        beta = (PM[ST] * Ts * c1 / (m * v)
                + (1 - Ts * ((c1 + c2) / (m * v))) * beta0
                + (((c2 * l2 - c1 * l1) / (m * (v * v)) - 1) * Ts) * yr0)
    else:
        beta = 0.0
    if vc != 0.0:
        ay = ((-beta) * (c1 + c2) / m) + (yr * (c2 * l2 - c1 * l1)) / (vc * m) + M[ST] * (c1 / m)
    else:
        ay = 0.0
    px = x0 + (math.cos(yaw0) * v * Ts) - (math.sin(yaw0) * ay0 * (Ts * Ts / 2))
    py = y0 + (math.sin(yaw0) * v * Ts) + (math.cos(yaw0) * ay0 * (Ts * Ts / 2))
    vlat = vc * math.tan(M[ST]) * (l2 / (l2 + l1))

    F = np.zeros((5, 5))
    if v != 0.0:
        F[0, 0] = 1 - Ts * ((c1 + c2) / (m * v))
        F[0, 1] = ((c2 * l2 - c1 * l1) / (m * (v * v)) - 1) * Ts
        F[1, 0] = Ts * (-c1 * l1 + c2 * l2) / jz
        F[1, 1] = 1 - (Ts * (c2 * (l2 * l2) + c1 * (l1 * l1)) / (v * jz))
        F[2, 1] = Ts
        F[2, 2] = 1.0
        # The C++ code adds "cos(yaw) * a_lat * (-(1 / 2) * Ts^2)": 1 / 2 is integer division,
        # so that term is zero there too.
        F[3, 2] = math.sin(yaw0) * -Ts * v
        F[3, 3] = 1.0
        F[4, 2] = math.cos(yaw0) * Ts * v
        F[4, 4] = 1.0
    xpre = np.array([beta, yr, yaw, px, py])
    nm = 5 if gnss else 3
    H = np.zeros((nm, 5))
    if v != 0.0:
        H[0, 1] = 1.0
        H[1, 2] = 1.0
        H[2, 0] = -(c1 + c2) / m
        H[2, 1] = (c2 * l2 - c1 * l1) / (m * v)
        if gnss:
            H[3, 3] = 1.0
            H[4, 4] = 1.0
    if gnss:
        yv = np.array([PM[WZ], PM[YAW1], PM[AY], PM[X1], PM[Y1]])
        hv = np.array([yr, yaw, ay, px, py])
        if veh[6] != 0.0:
            # GNSS yaw is in (-pi, pi], the state is not: the measurement is wrapped around the
            # prediction, as in DynamicVehicleModel_wEKFwExtPos1.cpp. --legacy-yaw turns this
            # off (C++ code before the fix: innovation off by 2*pi*k once the car turned around).
            yv[1] = yaw + math.atan2(math.sin(PM[YAW1] - yaw), math.cos(PM[YAW1] - yaw))
    else:
        yaw_m = S[YAW] + Ts * (vc * math.sin(math.atan(math.tan(M[ST]) * (l2 / (l2 + l1)))) / l2)
        yv = np.array([PM[WZ], yaw_m, PM[AY]])
        hv = np.array([yr, yaw, ay])
    x, Pn = _kf(xpre, P, F, Q, H, R, yv, hv)
    S[BETA] = x[0]
    S[YR] = x[1]
    S[YAW] = x[2]
    S[PX] = x[3]
    S[PY] = x[4]
    S[LAY] = ay
    S[VY] = vlat
    S[VX] = vc
    return Pn


@njit(cache=True, nogil=True)
def _kin(S, PM, M, P, Q, R, gnss, Ts, veh):
    """kin_wEKFwExtPos1_Estimate / kin_wEKFwoExtPos_Estimate."""
    l1, l2 = veh[4], veh[5]
    yaw0, pvx, pvy = S[YAW], S[VX], S[VY]
    yaw = (S[YR] * Ts) + yaw0
    vx = PM[AX] * Ts + pvx
    vy = PM[AY] * Ts + pvy
    beta = math.atan(math.tan(PM[ST]) * (l2 / (l2 + l1)))
    yr = vx * math.tan(beta) / l2
    ay = M[AY]
    px = S[PX] + (math.cos(yaw0) * Ts * pvx) - (math.sin(yaw0) * Ts * pvy)
    py = S[PY] + (math.sin(yaw0) * Ts * pvx) + (math.cos(yaw0) * Ts * pvy)
    vy_m = M[V] * math.tan(M[ST]) * (l2 / (l2 + l1))
    vx_m = M[V]

    F = np.zeros((5, 5))
    F[0, 0] = 1.0
    F[1, 1] = 1.0
    F[2, 0] = Ts * math.cos(yaw0)
    F[2, 2] = 1.0
    F[2, 4] = Ts * (-pvx) * math.sin(yaw0)
    F[3, 1] = Ts * math.sin(yaw0)
    F[3, 3] = 1.0
    F[3, 4] = Ts * pvy * math.cos(yaw0)
    F[4, 4] = 1.0
    xpre = np.array([vx, vy, px, py, yaw])
    if gnss:
        H = np.zeros((5, 5))
        H[0, 0] = 1.0
        H[1, 1] = 1.0
        H[2, 2] = 1.0
        H[3, 3] = 1.0
        H[4, 0] = math.tan(beta) / l2
        yv = np.array([vx_m, vy_m, PM[X1], PM[Y1], PM[WZ]])
        hv = np.array([vx, vy, px, py, yr])
    else:
        H = np.zeros((3, 5))
        H[0, 0] = 1.0
        H[1, 1] = 1.0
        H[2, 0] = math.tan(beta) / l2
        yv = np.array([vx_m, vy_m, PM[WZ]])
        hv = np.array([vx, vy, yr])
    x, Pn = _kf(xpre, P, F, Q, H, R, yv, hv)
    S[BETA] = beta
    S[YR] = yr
    S[YAW] = x[4]
    S[PX] = x[2]
    S[PY] = x[3]
    S[LAY] = ay
    S[VX] = x[0]
    S[VY] = x[1]
    return Pn


@njit(cache=True, nogil=True)
def _step(S, PM, M, P, Q, Rdw, Rdo, Rkw, Rko, gnss, Ts, veh, kinlim):
    """cCombinedVehicleModel::iterateModel (use_raw_model false, no SLAM)."""
    if PM[V] < kinlim:
        if gnss:
            P[2] = _kin(S, PM, M, P[2], Q[2], Rkw, True, Ts, veh)
        else:
            P[3] = _kin(S, PM, M, P[3], Q[3], Rko, False, Ts, veh)
    else:
        if gnss:
            P[0] = _dyn(S, PM, M, P[0], Q[0], Rdw, True, Ts, veh)
        else:
            P[1] = _dyn(S, PM, M, P[1], Q[1], Rdo, False, Ts, veh)
    PM[:] = M


@njit(cache=True, nogil=True)
def _simulate(U, gnss, Ts, veh, kinlim, Q, Rdw, Rdo, Rkw, Rko, snap_idx, snaps, est):
    """Run from the first tick (cPositionEstimation first-iteration init), store the states
    in est and the full filter state before each tick listed in snap_idx."""
    S = np.zeros(8)
    PM = np.zeros(8)
    P = np.zeros((4, 5, 5))
    j = 0
    for k in range(U.shape[0]):
        while j < snap_idx.shape[0] and snap_idx[j] == k:
            snaps[j, 0:8] = S
            snaps[j, 8:16] = PM
            snaps[j, 16:SNAP] = P.ravel()
            j += 1
        M = U[k]
        if k == 0:
            PM[:] = M
            S[BETA] = 0.0
            S[YR] = M[WZ]
            S[YAW] = M[YAW1]
            S[LAY] = M[AY]
            S[PX] = M[X1] if gnss[0] else 0.0
            S[PY] = M[Y1] if gnss[0] else 0.0
            S[VX] = M[V]
            S[VY] = 0.0
            for i in range(4):
                P[i] = np.eye(5)
        _step(S, PM, M, P, Q, Rdw, Rdo, Rkw, Rko, gnss[k], Ts, veh, kinlim)
        est[k] = S


@njit(cache=True, nogil=True)
def _outages(U, ref, Ts, veh, kinlim, Q, Rdw, Rdo, Rkw, Rko, starts, snaps, n_out, err):
    """From each snapshot run n_out ticks without GNSS; err[w, k] = position error."""
    for w in range(starts.shape[0]):
        S = snaps[w, 0:8].copy()
        PM = snaps[w, 8:16].copy()
        P = snaps[w, 16:SNAP].copy().reshape((4, 5, 5))
        i0 = starts[w]
        for k in range(n_out):
            _step(S, PM, U[i0 + k], P, Q, Rdw, Rdo, Rkw, Rko, False, Ts, veh, kinlim)
            dx = S[PX] - ref[i0 + k, 0]
            dy = S[PY] - ref[i0 + k, 1]
            err[w, k] = math.sqrt(dx * dx + dy * dy)


# --------------------------------------------------------------------------- #
# Node parameters
# --------------------------------------------------------------------------- #
def load_launch_params(path):
    """{"key": value} dicts of a kalman_pos launch file (commented lines are skipped)."""
    out = {}
    for line in open(path):
        code = line.split("#", 1)[0]
        for k, v in re.findall(r'\{\s*"(\w+)"\s*:\s*([^{}]+?)\s*\}', code):
            try:
                out[k] = ast.literal_eval(v)
            except (ValueError, SyntaxError):
                pass
    return out


def load_yaml_params(path):
    import yaml
    data = yaml.safe_load(open(path)) or {}
    for node in data.values():
        if isinstance(node, dict) and "ros__parameters" in node:
            return dict(node["ros__parameters"])
    return {}


def node_config(args):
    cfg = dict(NODE_DEFAULTS)
    src = ["node defaults"]
    if args.launch:
        cfg.update(load_launch_params(args.launch))
        src.append(args.launch)
    for p in args.params or []:
        cfg.update(load_yaml_params(p))
        src.append(p)
    for kv in args.set or []:
        k, v = kv.split("=", 1)
        try:
            cfg[k] = ast.literal_eval(v)
        except (ValueError, SyntaxError):
            cfg[k] = v
        src.append(f"--set {k}")
    return cfg, src


# --------------------------------------------------------------------------- #
# Bags -> per-tick inputs
# --------------------------------------------------------------------------- #
def find_topic(types, name, wanted):
    if not name:
        return None
    n = "/" + str(name).lstrip("/")
    if n in types and types[n] in wanted:
        return n
    cands = [t for t in types if t.endswith(n) and types[t] in wanted]
    return cands[0] if len(cands) == 1 else None


def select_topics(types, cfg, args):
    auto = pc.detect_topics(types, argparse.Namespace(
        imu=None, gnss_pose=None, gnss_fix=None, twist=None, speed=None, steering=None,
        autonomous=None))
    sel = {
        "imu": args.imu or find_topic(types, cfg["imu_topic"], (pc.T_IMU,)) or auto["imu"],
        "gnss_pose": args.gnss_pose or find_topic(types, cfg["gnss_pose_topic"], (pc.T_POSE,))
        or auto["gnss_pose"],
        "gnss_fix": args.gnss_fix or find_topic(types, cfg["gnss_covariance_topic"], (pc.T_FIX,)),
        "twist": args.twist or find_topic(types, cfg["vehicle_status_topic"], (pc.T_TWIST,))
        or auto["twist"],
        "speed": None,
        "steering": None,
    }
    if sel["twist"] is None:
        sel["speed"] = args.speed or auto["speed"]
        sel["steering"] = args.steering or auto["steering"]
    elif not cfg["legacy_twist"]:
        sel["steering"] = args.steering or find_topic(
            types, cfg["vehicle_steering_tire_angle_topic"], pc.T_FLOATS)
    for role in ("imu", "gnss_pose"):
        if not sel[role]:
            sys.exit(f"no {role} topic found in the bag (give it with --{role.replace('_', '-')})")
    if not sel["twist"] and not (sel["speed"] and sel["steering"]):
        sys.exit("no vehicle status (TwistStamped) and no speed + steering topics found")
    return sel


def hold(t_msg, values, ticks):
    """Latest message at each tick (what the node's timer sees). -1 index = not yet arrived."""
    idx = np.searchsorted(t_msg, ticks, side="right") - 1
    return values[np.clip(idx, 0, None)], idx >= 0


def imu_axis(a, spec):
    """Column of linear_acceleration named like 'x', '-y'."""
    spec = spec.strip()
    sign = -1.0 if spec.startswith("-") else 1.0
    return sign * a[:, "xyz".index(spec.lstrip("+-"))]


def build_dataset(bag, cfg, args):
    types = pc.list_topics(bag)
    sel = select_topics(types, cfg, args)
    d, _ = pc.read_bag(bag, sel, types, args.max_duration)
    rate = float(cfg["loop_rate_hz"])
    swr = float(cfg["vehicle_param_swr"])

    imu, pose = d["imu"], d["gnss_pose"]
    if "twist" in d:
        veh_t = [d["twist"][:, 0]]
    else:
        veh_t = [d["speed"][:, 0], d["steering"][:, 0]]
    t0 = max([imu[0, 0], pose[0, 0]] + [t[0] for t in veh_t])
    t1 = min([imu[-1, 0], pose[-1, 0]] + [t[-1] for t in veh_t])
    ticks = np.arange(t0, t1, 1.0 / rate)
    n = len(ticks)

    U = np.zeros((n, 8))
    a, _ = hold(imu[:, 0], imu[:, 1:], ticks)  # ax ay az wx wy wz
    # The node passes linear_acceleration.y as longitudinal and .x as lateral acceleration;
    # --imu-axes picks other axes, as if the IMU were transformed to the node's frame.
    lon, lat = args.imu_axes.split(",")
    U[:, AX] = imu_axis(a, lon)
    U[:, AY] = imu_axis(a, lat)
    U[:, WZ] = -a[:, 5] if cfg["invert_yaw_rate"] else a[:, 5]
    if "twist" in d:
        tw, _ = hold(d["twist"][:, 0], d["twist"][:, 1:], ticks)
        U[:, V] = tw[:, 0]
        if cfg["legacy_twist"]:
            steer_raw = tw[:, 1]  # steering wheel angle
        else:
            if "steering" not in d:
                sys.exit("legacy_twist is false but there is no steered tire angle topic")
            tire, _ = hold(d["steering"][:, 0], d["steering"][:, 1], ticks)
            steer_raw = tire * swr  # the node converts the tire angle back to a wheel angle
    else:
        U[:, V], _ = hold(d["speed"][:, 0], d["speed"][:, 1], ticks)
        steer_raw, _ = hold(d["steering"][:, 0], d["steering"][:, 1], ticks)
    U[:, ST] = steer_raw / swr  # CombinedVehicleModel::setMeasuredValuesVehicleState

    p, _ = hold(pose[:, 0], pose[:, 1:8], ticks)  # x y z qx qy qz qw
    U[:, X1], U[:, Y1] = p[:, 0], p[:, 1]
    has_ori = np.any(np.abs(p[:, 3:7]).sum(axis=1) > 0)
    U[:, YAW1] = pc.yaw_from_quat(p[:, 3], p[:, 4], p[:, 5], p[:, 6])
    warnings = []
    if not has_ori:
        warnings.append("GNSS pose has no orientation: yaw measurement is 0 "
                        "(the node's orientation estimation is not ported)")

    # GNSS availability: rejected when the NavSatFix variance is above gnss_accuracy_limit.
    limit = float(cfg["gnss_accuracy_limit"])
    default_cov = float(cfg["gnss_default_covariance"])
    if "gnss_fix" in d and len(d["gnss_fix"]):
        cov, arrived = hold(d["gnss_fix"][:, 0], d["gnss_fix"][:, 1:3], ticks)
        cov[~arrived] = default_cov
        gnss_ok = (cov[:, 0] <= limit) & (cov[:, 1] <= limit)
        cov0 = (float(cov[0, 0]), float(cov[0, 1]))
        has_fix = True
    else:
        gnss_ok = np.full(n, default_cov <= limit)
        cov0 = (default_cov, default_cov)
        has_fix = False
    if not gnss_ok[0]:
        warnings.append("GNSS is rejected (covariance above gnss_accuracy_limit) at the start")

    # Reference track: GNSS positions interpolated at the tick times (duplicates removed).
    keep = np.r_[True, (np.diff(pose[:, 1]) != 0) | (np.diff(pose[:, 2]) != 0)]
    pt, px, py = pose[keep, 0], pose[keep, 1], pose[keep, 2]
    ref = np.column_stack([np.interp(ticks, pt, px), np.interp(ticks, pt, py)])
    step_len = np.r_[0.0, np.hypot(np.diff(ref[:, 0]), np.diff(ref[:, 1]))]
    jump = step_len * rate > 70.0  # > 70 m/s apparent speed

    return {
        "name": os.path.basename(bag), "path": bag, "topics": sel, "ticks": ticks - ticks[0],
        "U": U, "steer_raw": steer_raw, "gnss_ok": gnss_ok, "cov0": cov0, "has_fix": has_fix,
        "ref": ref, "step_len": step_len, "jump": jump, "rate": rate, "warnings": warnings,
    }


def select_windows(ds, args):
    rate = ds["rate"]
    n_out = int(round(args.outage * rate))
    step = max(1, int(round(args.outage_step * rate)))
    i_warm = int(round(args.warmup * rate))
    starts = []
    n = len(ds["U"])
    for i0 in range(max(i_warm, 1), n - n_out, step):
        sl = slice(i0, i0 + n_out)
        if not ds["gnss_ok"][sl].all() or ds["jump"][sl].any():
            continue
        if ds["step_len"][sl].sum() < args.min_distance:
            continue
        starts.append(i0)
    ds["starts"] = np.asarray(starts, dtype=np.int64)
    ds["n_out"] = n_out
    ds["i_warm"] = i_warm
    # Robustness check: the same run with 1e-12 relative noise on the inputs and a GNSS outage
    # in the middle third. A healthy filter stays within nanometers; settings that make the
    # filter chaotic (tiny Q next to huge R) diverge by meters. Those are penalized.
    rng = np.random.default_rng(12345)
    ds["U_pert"] = ds["U"] * (1.0 + 1e-12 * rng.standard_normal(ds["U"].shape))
    gr = ds["gnss_ok"].copy()
    gr[n // 3: 2 * n // 3] = False
    ds["gnss_robust"] = gr


# --------------------------------------------------------------------------- #
# Evaluation
# --------------------------------------------------------------------------- #
class Params:
    """Diagonals of the eight matrices, plus the GNSS covariance used when there is no fix."""

    def __init__(self, gnss_cov):
        self.diag = {k: np.array(MATRICES[k][1], dtype=float) for k in ORDER}
        self.gnss_cov = float(gnss_cov)

    def copy(self):
        p = Params(self.gnss_cov)
        p.diag = {k: v.copy() for k, v in self.diag.items()}
        return p

    def arrays(self, ds):
        cx, cy = ds["cov0"] if ds["has_fix"] else (self.gnss_cov, self.gnss_cov)
        d = {k: v.copy() for k, v in self.diag.items()}
        d["rdw"][3], d["rdw"][4] = cx, cy  # setPositionCovariance at the first iteration
        d["rkw"][2], d["rkw"][3] = cx, cy
        Q = np.stack([np.diag(d[k]) for k in ("qdw", "qdo", "qkw", "qko")])
        return (Q, np.diag(d["rdw"]), np.diag(d["rdo"]), np.diag(d["rkw"]), np.diag(d["rko"]))


def vehicle_array(cfg):
    """c1, c2, m, jz, l1, l2, and 1.0 if the GNSS yaw innovation is wrapped (not --legacy-yaw)."""
    return np.array([float(cfg[f"vehicle_param_{k}"]) for k in ("c1", "c2", "m", "jz", "l1", "l2")]
                    + [1.0 if cfg.get("_wrap_yaw") else 0.0])


def kin_limit(cfg):
    # initEstimation() takes kinematic_model_max_speed as float
    return float(np.float32(cfg["kinematic_model_max_speed"]))


def run_full(ds, cfg, params, gnss=None, U=None):
    U = ds["U"] if U is None else U
    Q, Rdw, Rdo, Rkw, Rko = params.arrays(ds)
    est = np.zeros((len(U), 8))
    snaps = np.zeros((len(ds.get("starts", [])), SNAP))
    _simulate(U, ds["gnss_ok"] if gnss is None else gnss, 1.0 / ds["rate"], vehicle_array(cfg),
              kin_limit(cfg), Q, Rdw, Rdo, Rkw, Rko, ds.get("starts", np.zeros(0, np.int64)),
              snaps, est)
    return est, snaps


def sensitivity(ds, cfg, params):
    a, _ = run_full(ds, cfg, params, ds["gnss_robust"])
    b, _ = run_full(ds, cfg, params, ds["gnss_robust"], ds["U_pert"])
    d = np.hypot(a[:, PX] - b[:, PX], a[:, PY] - b[:, PY])
    return float(np.max(d)) if np.all(np.isfinite(d)) else float("inf")


def evaluate(ds, cfg, params, robust=True):
    est, snaps = run_full(ds, cfg, params)
    e = np.hypot(est[:, PX] - ds["ref"][:, 0], est[:, PY] - ds["ref"][:, 1])
    m = np.zeros(len(e), bool)
    m[ds["i_warm"]:] = True
    m &= ds["gnss_ok"] & ~ds["jump"]
    track = float(np.sqrt(np.mean(e[m] ** 2))) if m.any() else float("nan")
    Q, Rdw, Rdo, Rkw, Rko = params.arrays(ds)
    err = np.zeros((len(ds["starts"]), ds["n_out"]))
    _outages(ds["U"], ds["ref"], 1.0 / ds["rate"], vehicle_array(cfg), kin_limit(cfg),
             Q, Rdw, Rdo, Rkw, Rko, ds["starts"], snaps, ds["n_out"], err)
    sens = sensitivity(ds, cfg, params) if robust else 0.0
    return {"track_rmse": track, "err": err, "est": est, "sens": sens}


def evaluate_all(datasets, cfg, params, pool, robust=True):
    if pool is None:
        return [evaluate(ds, cfg, params, robust) for ds in datasets]
    return list(pool.map(lambda ds: evaluate(ds, cfg, params, robust), datasets))


def objective_value(results, track_weight, robust_tol=0.01):
    errs = [r["err"] for r in results if len(r["err"])]
    if not errs:
        return float("inf")
    win_rms = np.concatenate([np.sqrt(np.mean(e ** 2, axis=1)) for e in errs])
    track = np.mean([r["track_rmse"] for r in results])
    sens = max(r["sens"] for r in results)
    val = float(np.mean(win_rms) + track_weight * track + 10.0 * max(0.0, sens - robust_tol))
    return val if np.isfinite(val) else 1e9


def summarize(results, rate):
    errs = [r["err"] for r in results if len(r["err"])]
    if not errs:
        return None
    err = np.vstack(errs)
    n_out = err.shape[1]
    out = {"windows": int(err.shape[0]),
           "rms_mean": float(np.mean(np.sqrt(np.mean(err ** 2, axis=1)))),
           "track_rmse": float(np.mean([r["track_rmse"] for r in results])),
           "sensitivity_m": float(max(r["sens"] for r in results))}
    for frac in (0.25, 0.5, 1.0):
        k = max(1, int(round(frac * n_out))) - 1
        out[f"end_{(k + 1) / rate:g}s_median"] = float(np.median(err[:, k]))
        out[f"end_{(k + 1) / rate:g}s_p90"] = float(np.percentile(err[:, k], 90))
    out["curve_mean"] = err.mean(axis=0)
    out["curve_p90"] = np.percentile(err, 90, axis=0)
    return out


# --------------------------------------------------------------------------- #
# Optimization
# --------------------------------------------------------------------------- #
def tunables(args, datasets):
    sel = list(TUNE_DYN)
    if args.tune_kin:
        sel += TUNE_KIN
    if args.only:
        keys = set(args.only.split(","))
        sel = [s for s in sel if s[0] in keys]
    if not all(ds["has_fix"] for ds in datasets) and not args.fixed_gnss_cov:
        sel.append(("gnss_cov", None))
    return sel


def get_theta(params, sel):
    return np.array([math.log10(params.gnss_cov if k == "gnss_cov" else params.diag[k][i[0]])
                     for k, i in sel])


def set_theta(params, sel, theta):
    p = params.copy()
    for (k, i), t in zip(sel, theta):
        if k == "gnss_cov":
            p.gnss_cov = float(10.0 ** t)
        else:
            for j in i:
                p.diag[k][j] = float(10.0 ** t)
    return p


def optimize(train, cfg, base, sel, args, pool):
    from scipy.optimize import minimize, differential_evolution
    x0 = get_theta(base, sel)
    bounds = [(x - args.decades, x + args.decades) for x in x0]
    # Above gnss_accuracy_limit the node would reject every fix.
    lim = math.log10(float(cfg["gnss_accuracy_limit"]))
    bounds = [(lo, min(hi, lim)) if k == "gnss_cov" else (lo, hi)
              for (lo, hi), (k, _) in zip(bounds, sel)]
    x0 = np.array([min(max(x, lo), hi) for x, (lo, hi) in zip(x0, bounds)])
    n_eval = [0]
    best = [float("inf"), x0]
    t_start = time.time()

    def f(theta):
        n_eval[0] += 1
        val = objective_value(evaluate_all(train, cfg, set_theta(base, sel, theta), pool,
                                           args.robust_tol > 0),
                              args.track_weight, args.robust_tol if args.robust_tol > 0 else 1e9)
        if val < best[0]:
            best[0], best[1] = val, np.array(theta)
        if n_eval[0] % 50 == 0:
            print(f"  eval {n_eval[0]:5d}  best {best[0]:.4f}  "
                  f"({time.time() - t_start:.0f} s)", flush=True)
        return val

    print(f"\nOptimizing {len(sel)} parameters (log10, +-{args.decades} decades), "
          f"method {args.method}, at most {args.max_evals} evaluations")
    if args.method == "de":
        popsize = max(5, args.max_evals // (len(sel) * 30))
        differential_evolution(f, bounds, maxiter=30, popsize=popsize, seed=args.seed,
                               polish=False, init="sobol", x0=x0, updating="immediate")
    else:
        # The objective is not smooth; restart the local search from the best point while it
        # still improves and evaluations remain.
        method = "Powell" if args.method == "powell" else "Nelder-Mead"
        while True:
            start = best[0]
            minimize(f, best[1], method=method, bounds=bounds,
                     options={"maxfev": args.max_evals - n_eval[0], "xtol": 1e-2, "ftol": 1e-4})
            if n_eval[0] >= args.max_evals or not best[0] < start * 0.995:
                break
            print(f"  restart from the best point ({best[0]:.4f})", flush=True)
    print(f"  {n_eval[0]} evaluations, {time.time() - t_start:.0f} s")
    for (k, i), t, (lo, hi) in zip(sel, best[1], bounds):
        if min(t - lo, hi - t) < 0.05:
            print(f"  !! {entry_name(k, i)} ended on the search bound (--decades)")
    return set_theta(base, sel, best[1])


# --------------------------------------------------------------------------- #
# Verification against the compiled filter
# --------------------------------------------------------------------------- #
def find_replay(path):
    if path:
        return path
    try:
        from ament_index_python.packages import get_package_prefix
        cand = os.path.join(get_package_prefix("kalman_pos"), "lib", "kalman_pos", "ekf_replay")
        if os.path.exists(cand):
            return cand
    except Exception:
        pass
    return shutil.which("ekf_replay")


def verify(ds, cfg, params, replay, label):
    """Same inputs through ekf_replay (C++) and the port; GNSS is cut in the middle third."""
    n = len(ds["U"])
    gnss = ds["gnss_ok"].copy()
    gnss[n // 3: 2 * n // 3] = False
    est, _ = run_full(ds, cfg, params, gnss)
    U = ds["U"]
    cx, cy = ds["cov0"] if ds["has_fix"] else (params.gnss_cov, params.gnss_cov)
    with tempfile.TemporaryDirectory() as tmp:
        fin, fout = os.path.join(tmp, "in.csv"), os.path.join(tmp, "out.csv")
        cols = np.column_stack([gnss.astype(float), ds["steer_raw"], U[:, V], U[:, AX], U[:, AY],
                                np.zeros(n), np.zeros(n), np.zeros(n), U[:, WZ], U[:, X1],
                                U[:, Y1], np.zeros(n), U[:, YAW1], np.full(n, cx),
                                np.full(n, cy)])
        np.savetxt(fin, cols, delimiter=",", fmt="%.17g",
                   header="gnss,steer_signal,v,a_long,a_lat,a_vert,w_roll,w_pitch,w_yaw,"
                          "x1,y1,z1,yaw1,cov_x,cov_y", comments="")
        veh = vehicle_array(cfg)
        kv = [f"ts={1.0 / ds['rate']!r}", f"kin_limit={cfg['kinematic_model_max_speed']!r}",
              f"swr={float(cfg['vehicle_param_swr'])!r}"]
        kv += [f"{k}={v!r}" for k, v in zip(("c1", "c2", "m", "jz", "l1", "l2"), veh[:6])]
        kv += [f"{name}=" + ",".join(repr(float(x)) for x in values)
               for name, values in ros_params(params).items()]
        subprocess.run([replay, fin, fout] + kv, check=True)
        cpp = np.loadtxt(fout, delimiter=",", skiprows=1, ndmin=2)
    d_pos = np.hypot(cpp[:, 4] - est[:, PX], cpp[:, 5] - est[:, PY])
    d_yaw = np.abs(cpp[:, 2] - est[:, YAW])
    # C++ and numpy round differently (LU inverse vs LAPACK); a filter that amplifies 1e-12
    # input noise to S meters may differ by about that much.
    sens = sensitivity(ds, cfg, params)
    if d_pos.max() < 1e-6:
        verdict = "OK"
    elif d_pos.max() <= 10 * sens:
        verdict = f"OK within the rounding sensitivity of these settings ({sens:.1e} m)"
    else:
        verdict = "MISMATCH"
    print(f"  {label:<9} {ds['name']}: {n} ticks, max |dpos| {d_pos.max():.2e} m, "
          f"max |dyaw| {d_yaw.max():.2e} rad  -> {verdict}")
    return verdict != "MISMATCH"


# --------------------------------------------------------------------------- #
# Output
# --------------------------------------------------------------------------- #
def fmt_summary(name, s):
    if s is None:
        return f"  {name:<16} no outage windows"
    keys = [k for k in s if k.startswith("end_") and k.endswith("_median")]
    ends = "  ".join(f"{k[4:-7]}: {s[k]:5.2f}/{s[k.replace('median', 'p90')]:5.2f}"
                     for k in keys)
    return (f"  {name:<16} n={s['windows']:<4} drift RMS {s['rms_mean']:6.2f} m   "
            f"end median/p90 [m] {ends}   tracking RMSE {s['track_rmse']:.3f} m   "
            f"sensitivity {s['sensitivity_m']:.1e} m")


def cpp_lines(base, tuned):
    lines = ["// Tuned by scripts/ekf_tuner.py; paste into cCombinedVehicleModel::initEKFMatrices()"]
    for k in ORDER:
        member, _, names = MATRICES[k]
        for i, (a, b) in enumerate(zip(base.diag[k], tuned.diag[k])):
            if not np.isclose(a, b, rtol=1e-9, atol=0):
                lines.append(f"    {member}({i}, {i}) = {b:.6g};  // {names[i]}, was {a:.6g}")
    return lines


def ros_params(params, keys=ORDER, digits=None):
    """ekf_* node parameters of these matrices ({name: [values]})."""
    out = {}
    for k in keys:
        name, idx = PARAM_OF[k]
        vals = [float(params.diag[k][i]) for i in idx]
        out[name] = [float(f"{v:.{digits}g}") for v in vals] if digits else vals
    return out


def changed_keys(base, tuned):
    return [k for k in ORDER
            if not np.allclose(base.diag[k], tuned.diag[k], rtol=1e-9, atol=0)]


def fmt_num(x):
    """6 significant digits, always readable as a float (YAML 1.1 needs the dot in 1.0e-05)."""
    s = f"{x:.6g}"
    mant, e, exp = s.partition("e")
    if "." not in mant and mant.lstrip("-").isdigit():
        mant += ".0"
    return mant + e + exp


def launch_lines(params, keys, gnss_cov=None):
    lines = ['# Tuned by scripts/ekf_tuner.py; add to the Node parameters=[...] of the launch file']
    for name, vals in ros_params(params, keys).items():
        lines.append(f'{{"{name}": [{", ".join(fmt_num(v) for v in vals)}]}},')
    if gnss_cov is not None:
        lines.append(f'{{"gnss_default_covariance": {fmt_num(gnss_cov)}}},')
    return lines


def write_params_yaml(path, params, keys, gnss_cov=None):
    import yaml
    p = ros_params(params, keys, digits=6)
    if gnss_cov is not None:
        p["gnss_default_covariance"] = float(f"{gnss_cov:.6g}")
    with open(path, "w") as fh:
        fh.write("# Tuned by scripts/ekf_tuner.py\n")
        yaml.safe_dump({"kalman_pos_node": {"ros__parameters": p}}, fh, sort_keys=False,
                       default_flow_style=None)


def write_yaml(path, args, cfg_src, base, tuned, sel, summaries, datasets_train, datasets_test):
    out = {
        "generated_by": "ekf_tuner.py",
        "config_sources": cfg_src,
        "train": [ds["name"] for ds in datasets_train],
        "test": [ds["name"] for ds in datasets_test],
        "outage_s": args.outage, "outage_step_s": args.outage_step,
        "tuned_entries": [entry_name(k, i) for k, i in sel],
        "matrices": {MATRICES[k][0]: {"diag": [float(x) for x in tuned.diag[k]],
                                      "baseline": [float(x) for x in base.diag[k]],
                                      "entries": MATRICES[k][2]} for k in ORDER},
        "gnss_default_covariance": float(tuned.gnss_cov),
        "ros_parameters": ros_params(tuned, digits=6),
        "metrics": {k: {m: (int(v) if m == "windows" else float(v)) for m, v in s.items()
                        if not m.startswith("curve")}
                    for k, s in summaries.items() if s is not None},
    }
    with open(path, "w") as fh:
        if path.endswith(".json"):
            json.dump(out, fh, indent=2)
        else:
            import yaml
            yaml.safe_dump(out, fh, sort_keys=False)


def plot(path, summaries, rate, example):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed: no plot", file=sys.stderr)
        return
    fig, ax = plt.subplots(1, 2, figsize=(14, 5.5))
    styles = {"baseline": "--", "tuned": "-"}
    colors = {"train": "C0", "test": "C1"}
    for key, s in summaries.items():
        if s is None:
            continue
        split, which = key.split("/")
        t = np.arange(1, len(s["curve_mean"]) + 1) / rate
        ax[0].plot(t, s["curve_mean"], styles[which], color=colors[split],
                   label=f"{split} {which} mean")
        ax[0].plot(t, s["curve_p90"], styles[which], color=colors[split], alpha=0.35,
                   label=f"{split} {which} p90")
    ax[0].set_xlabel("time since GNSS loss [s]")
    ax[0].set_ylabel("position error [m]")
    ax[0].set_title("Drift during simulated GNSS outages")
    ax[0].grid(alpha=0.3)
    ax[0].legend(fontsize=8)
    if example is not None:
        ds, i0, n_out, tracks = example
        sl = slice(max(0, i0 - n_out), min(len(ds["ref"]), i0 + 2 * n_out))
        ax[1].plot(ds["ref"][sl, 0], ds["ref"][sl, 1], color="0.6", lw=3, label="GNSS")
        for name, tr in tracks.items():
            ax[1].plot(tr[:, 0], tr[:, 1], styles[name], label=f"{name} (no GNSS)")
        ax[1].plot(*ds["ref"][i0], "ko", label="GNSS lost")
        ax[1].set_aspect("equal")
        ax[1].set_title(f"Worst baseline window: {ds['name']} @ {ds['ticks'][i0]:.0f} s")
        ax[1].legend(fontsize=8)
        ax[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    print(f"plot written to {path}")


def example_window(datasets, cfg, base, tuned, res_base):
    best = None
    for ds, r in zip(datasets, res_base):
        if len(r["err"]):
            w = int(np.argmax(r["err"][:, -1]))
            if best is None or r["err"][w, -1] > best[0]:
                best = (r["err"][w, -1], ds, w)
    if best is None:
        return None
    _, ds, w = best
    i0, n_out = int(ds["starts"][w]), ds["n_out"]
    tracks = {}
    for name, p in (("baseline", base), ("tuned", tuned)):
        gnss = ds["gnss_ok"].copy()
        gnss[i0:i0 + n_out] = False
        est, _ = run_full(ds, cfg, p, gnss)
        tracks[name] = est[i0:i0 + n_out, [PX, PY]]
    return ds, i0, n_out, tracks


# --------------------------------------------------------------------------- #
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__.split("\n\n", 1)[1])
    ap.add_argument("bags", nargs="+", help="training bags (MCAP)")
    ap.add_argument("--test", nargs="*", default=[], help="held-out bags, only evaluated")
    ap.add_argument("--launch", help="kalman_pos launch file to read the node parameters from")
    ap.add_argument("--params", action="append", help="ROS 2 parameter YAML (repeatable)")
    ap.add_argument("--set", action="append", metavar="KEY=VALUE", help="override a node parameter")
    ap.add_argument("-o", "--output", help="write the tuned matrices and metrics (YAML or .json)")
    ap.add_argument("--params-out", metavar="FILE",
                    help="write the tuned ekf_* (and gnss_default_covariance) as a ROS 2 "
                         "parameter YAML for kalman_pos_node")
    ap.add_argument("--cpp", help="also write the tuned values as C++ lines (reference only; "
                                  "per-vehicle values belong in the launch file)")
    ap.add_argument("--plot", help="PNG with drift curves and an example outage")
    ap.add_argument("--verify", action="store_true",
                    help="check the Python port against the compiled filter (ekf_replay)")
    ap.add_argument("--replay-bin", help="path of ekf_replay (default: from the kalman_pos install)")
    ap.add_argument("--eval-only", action="store_true", help="only evaluate the current matrices")
    ap.add_argument("--matrices-from", metavar="CombinedVehicleModel.cpp",
                    help="read the default Q/R from this file (default: the source tree next to "
                         "this script, else the copy embedded in the script); ekf_* node "
                         "parameters override it")
    ap.add_argument("--imu-axes", default="y,x", metavar="LON,LAT",
                    help="linear_acceleration axes used as longitudinal,lateral (left) "
                         "acceleration, e.g. x,y or -x,-y: simulates an IMU transformed to the "
                         "node's frame (mcap_precheck.py suggests it). Default y,x: what the "
                         "node reads")
    ap.add_argument("--legacy-yaw", action="store_true",
                    help="do not wrap the GNSS yaw innovation to +-pi, like the C++ filter "
                         "before that fix (--verify is skipped)")
    g = ap.add_argument_group("simulated outages")
    g.add_argument("--outage", type=float, default=10.0, help="outage length [s] (default 10)")
    g.add_argument("--outage-step", type=float, default=5.0,
                   help="a new outage starts every N seconds (default 5)")
    g.add_argument("--warmup", type=float, default=20.0,
                   help="no outage in the first N seconds of a bag (default 20)")
    g.add_argument("--min-distance", type=float, default=20.0,
                   help="skip windows where the car moves less than N m (default 20)")
    g = ap.add_argument_group("optimization")
    g.add_argument("--method", choices=("powell", "nelder-mead", "de"), default="powell")
    g.add_argument("--max-evals", type=int, default=1500)
    g.add_argument("--decades", type=float, default=3.0,
                   help="search range around the current value, in decades (default 3)")
    g.add_argument("--track-weight", type=float, default=1.0,
                   help="weight of the with-GNSS tracking RMSE in the objective (default 1)")
    g.add_argument("--robust-tol", type=float, default=0.1,
                   help="penalize settings where 1e-12 input noise moves the track by more "
                        "than this [m] (chaotic filter; default 0.1, 0 disables the check)")
    g.add_argument("--tune-kin", action="store_true",
                   help="also tune the kinematic filters (they run below "
                        "kinematic_model_max_speed only)")
    g.add_argument("--only", help="comma-separated matrix keys to tune, e.g. qdo,rdo")
    g.add_argument("--fixed-gnss-cov", action="store_true",
                   help="do not tune gnss_default_covariance for bags without NavSatFix")
    g.add_argument("--seed", type=int, default=1)
    g.add_argument("--threads", type=int, default=min(8, os.cpu_count() or 1))
    g = ap.add_argument_group("topics (default: from the node parameters, then auto-detect)")
    for name in ("imu", "gnss-pose", "gnss-fix", "twist", "speed", "steering"):
        g.add_argument(f"--{name}")
    ap.add_argument("--max-duration", type=float, help="read only the first N seconds of each bag")
    args = ap.parse_args()

    if not HAVE_NUMBA:
        print("numba not installed: running the pure Python filter, this is ~100x slower "
              "(pip install numba)", file=sys.stderr)

    cfg, cfg_src = node_config(args)
    cfg["_wrap_yaw"] = not args.legacy_yaw
    if not re.fullmatch(r"[+-]?[xyz],[+-]?[xyz]", args.imu_axes.replace(" ", "")):
        sys.exit(f"--imu-axes {args.imu_axes!r}: expected two axes like x,y or -x,-y")
    if args.imu_axes.replace(" ", "").replace("+", "") != "y,x":
        cfg_src.append(f"--imu-axes {args.imu_axes} (simulated IMU transform; the node reads y,x)")
    if args.legacy_yaw:
        cfg_src.append("--legacy-yaw (GNSS yaw innovation not wrapped: old C++ behaviour)")
        args.verify = False
    mat_src = args.matrices_from or os.path.normpath(CPP_SOURCE)
    if os.path.isfile(mat_src):
        try:
            diag, warnings = load_cpp_matrices(mat_src)
        except ValueError as e:
            if args.matrices_from:
                sys.exit(f"{mat_src}: {e}")
            print(f"!! {mat_src}: {e}; using the Q/R copy embedded in the script", file=sys.stderr)
            mat_src = None
        else:
            for k, d in diag.items():
                MATRICES[k] = (MATRICES[k][0], d, MATRICES[k][2])
            for w in warnings:
                print(f"!! {w}", file=sys.stderr)
    elif args.matrices_from:
        sys.exit(f"{mat_src} not found")
    else:
        mat_src = None
    cfg_src.append(f"Q/R baseline from {mat_src}" if mat_src
                   else "Q/R baseline embedded in ekf_tuner.py")
    for k in ORDER:
        name, idx = PARAM_OF[k]
        if name not in cfg:
            continue
        vals = cfg[name]
        if (not isinstance(vals, (list, tuple)) or len(vals) != len(idx)
                or not all(isinstance(v, (int, float)) for v in vals)):
            sys.exit(f"{name}: expected a list of {len(idx)} numbers, got {vals!r}")
        for i, v in zip(idx, vals):
            MATRICES[k][1][i] = float(v)
    from_params = [PARAM_OF[k][0] for k in ORDER if PARAM_OF[k][0] in cfg]
    if from_params:
        cfg_src.append("Q/R from node parameters: " + ", ".join(from_params))
    print("Node parameters from: " + ", ".join(cfg_src))
    print("  loop_rate_hz {loop_rate_hz}, kinematic_model_max_speed {kinematic_model_max_speed}, "
          "invert_yaw_rate {invert_yaw_rate}, legacy_twist {legacy_twist}, "
          "gnss_accuracy_limit {gnss_accuracy_limit}, gnss_default_covariance "
          "{gnss_default_covariance}".format(**cfg))
    print("  vehicle: " + ", ".join(f"{k}={cfg['vehicle_param_' + k]}"
                                    for k in ("c1", "c2", "m", "jz", "l1", "l2", "swr")))

    def load(paths, split):
        out = []
        for b in paths:
            t = time.time()
            ds = build_dataset(b, cfg, args)
            select_windows(ds, args)
            print(f"  [{split}] {ds['name']}: {len(ds['U'])} ticks, {len(ds['starts'])} outage "
                  f"windows, NavSatFix {'yes' if ds['has_fix'] else 'no'} "
                  f"({time.time() - t:.1f} s)")
            print("        " + ", ".join(f"{k}={v}" for k, v in ds["topics"].items() if v))
            for w in ds["warnings"]:
                print(f"        !! {w}")
            out.append(ds)
        return out

    print("\nReading bags")
    train = load(args.bags, "train")
    test = load(args.test, "test")
    if not sum(len(ds["starts"]) for ds in train):
        sys.exit("no outage windows in the training bags (shorter --outage / --warmup?)")

    base = Params(cfg["gnss_default_covariance"])
    pool = ThreadPoolExecutor(args.threads) if args.threads > 1 and HAVE_NUMBA else None
    t = time.time()
    res_base_train = evaluate_all(train, cfg, base, pool)  # also compiles the filter
    t_eval = time.time() - t
    t = time.time()
    evaluate_all(train, cfg, base, pool)
    print(f"\nOne evaluation of the training set: {time.time() - t:.3f} s "
          f"(first one with compilation: {t_eval:.1f} s)")

    replay = None
    if args.verify:
        replay = find_replay(args.replay_bin)
        print("\nVerification against the compiled filter")
        if not replay:
            print("  ekf_replay not found (build kalman_pos, or give --replay-bin)")
        else:
            verify(train[0], cfg, base, replay, "baseline")

    sel = tunables(args, train)
    tuned = base if args.eval_only else optimize(train, cfg, base, sel, args, pool)

    if replay and not args.eval_only:
        verify(train[0], cfg, tuned, replay, "tuned")

    rate = train[0]["rate"]
    summaries = {"train/baseline": summarize(res_base_train, rate),
                 "train/tuned": summarize(evaluate_all(train, cfg, tuned, pool), rate)}
    if test:
        summaries["test/baseline"] = summarize(evaluate_all(test, cfg, base, pool), rate)
        summaries["test/tuned"] = summarize(evaluate_all(test, cfg, tuned, pool), rate)

    print(f"\nSimulated GNSS outages of {args.outage:g} s (objective: mean drift RMS + "
          f"{args.track_weight:g} x tracking RMSE + robustness penalty)")
    for k, s in summaries.items():
        if args.eval_only and k.endswith("tuned"):
            continue
        print(fmt_summary(k, s))

    if not args.eval_only:
        print("\nTuned entries (baseline -> tuned)")
        for k, i in sel:
            if k == "gnss_cov":
                a, b, note = base.gnss_cov, tuned.gnss_cov, "   (ROS parameter)"
            else:
                a, b, note = base.diag[k][i[0]], tuned.diag[k][i[0]], ""
            print(f"  {entry_name(k, i):<44} {a:10.4g} -> {b:10.4g}{note}")
        keys = changed_keys(base, tuned)
        gnss_cov = tuned.gnss_cov if any(k == "gnss_cov" for k, _ in sel) else None
        print("\n" + "\n".join(launch_lines(tuned, keys, gnss_cov)))
        if args.params_out:
            write_params_yaml(args.params_out, tuned, keys, gnss_cov)
            print(f"ROS 2 parameters written to {args.params_out}")
        if args.cpp:
            lines = cpp_lines(base, tuned)
            with open(args.cpp, "w") as fh:
                fh.write("\n".join(lines) + "\n")
            print(f"C++ lines written to {args.cpp}")
    if args.output:
        write_yaml(args.output, args, cfg_src, base, tuned, sel, summaries, train, test)
        print(f"results written to {args.output}")
    if args.plot:
        plot(args.plot, summaries, rate, example_window(train + test, cfg, base, tuned,
                                                         res_base_train + evaluate_all(
                                                             test, cfg, base, pool)))
    if pool:
        pool.shutdown()


if __name__ == "__main__":
    main()
