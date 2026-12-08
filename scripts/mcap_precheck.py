#!/usr/bin/env python3
"""
Pre-check a recorded MCAP (rosbag2) before running kalman_pos_node on it.

What it does:
  1. finds the input topics (IMU, GNSS pose, GNSS fix, vehicle status / speed / steering),
  2. measures their rates and the biggest gaps -> loop_rate_hz, msg_timeout,
  3. checks sign and axis conventions against the GNSS trajectory
     -> invert_yaw_rate, IMU longitudinal axis, legacy_twist, speed unit, steering ratio,
  4. estimates IMU bias and noise on standstill segments,
  5. summarizes the GNSS covariance -> gnss_accuracy_limit, gnss_default_covariance,
  6. writes a ROS 2 parameter YAML (with the evidence as comments).

Usage (ROS 2 sourced):
  ros2 run kalman_pos mcap_precheck.py BAG.mcap -o params.yaml
  python3 scripts/mcap_precheck.py BAG.mcap --imu /nissan/gps/duro/imu --plot report.png

Every topic is auto-detected unless given explicitly. The suggested values are
starting points; read the report before using them.
"""

import argparse
import math
import sys
from collections import defaultdict

import numpy as np

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError:  # pragma: no cover
    sys.exit("rosbag2_py / rclpy not found: source your ROS 2 setup.bash first "
             "(e.g. source /opt/ros/humble/setup.bash)")

NODE_NAME = "kalman_pos_node"

T_IMU = "sensor_msgs/msg/Imu"
T_POSE = "geometry_msgs/msg/PoseStamped"
T_FIX = "sensor_msgs/msg/NavSatFix"
T_TWIST = "geometry_msgs/msg/TwistStamped"
T_FLOATS = ("std_msgs/msg/Float32", "std_msgs/msg/Float64")
# Raw PACMod 3 reports (e.g. Lexus bags recorded without the vehicle_status converter)
T_PACMOD_SPEED = "pacmod3_msgs/msg/VehicleSpeedRpt"  # .vehicle_speed [m/s]
T_PACMOD_FLOAT = "pacmod3_msgs/msg/SystemRptFloat"   # .output, steering_rpt: wheel angle [rad]
T_SPEEDS = T_FLOATS + (T_PACMOD_SPEED,)
T_STEERS = T_FLOATS + (T_PACMOD_FLOAT,)
T_BOOL = "std_msgs/msg/Bool"

# The node's own outputs must never be picked as inputs.
OUTPUT_HINTS = ("estimated", "estimation", "kalman")

NICE_RATES = (10, 20, 25, 30, 40, 50, 60, 100)


# --------------------------------------------------------------------------- #
# Bag reading
# --------------------------------------------------------------------------- #
def open_reader(path):
    reader = rosbag2_py.SequentialReader()
    storage = rosbag2_py.StorageOptions(uri=path, storage_id="")
    conv = rosbag2_py.ConverterOptions(input_serialization_format="cdr",
                                       output_serialization_format="cdr")
    reader.open(storage, conv)
    return reader


def list_topics(path):
    reader = open_reader(path)
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    del reader
    return types


def score_name(name, good, bad=()):
    n = name.lower()
    if any(h in n for h in OUTPUT_HINTS):
        return -100
    return sum(3 for g in good if g in n) - sum(3 for b in bad if b in n)


def pick(types, wanted_types, good=(), bad=()):
    cands = [n for n, t in types.items() if t in wanted_types]
    cands = [n for n in cands if score_name(n, good, bad) > -100]
    if not cands:
        return None
    return max(cands, key=lambda n: score_name(n, good, bad))


def detect_topics(types, args):
    sel = {
        "imu": args.imu or pick(types, (T_IMU,), good=("imu/data", "cog", "imu")),
        "gnss_pose": args.gnss_pose or pick(types, (T_POSE,), good=("gps", "gnss", "current_pose"),
                                            bad=("debug", "biased", "fusion", "slam", "ndt")),
        "gnss_fix": args.gnss_fix or pick(types, (T_FIX,), good=("fix", "gps", "gnss")),
        "twist": args.twist or pick(types, (T_TWIST,), good=("vehicle_status", "vehicle")),
        "speed": args.speed or pick(types, T_SPEEDS, good=("speed", "velocity")),
        # SystemRptFloat is also used for accel / brake: only its steering report counts
        "steering": args.steering or pick({n: t for n, t in types.items()
                                           if t in T_FLOATS or "steer" in n.lower()},
                                          T_STEERS, good=("steer",)),
        "autonomous": args.autonomous or pick(types, (T_BOOL,), good=("myrio", "autonomous", "mode")),
    }
    # Prefer the fix that belongs to the same receiver as the pose (gps/nova/... vs gps/duro/...).
    if not args.gnss_fix and sel["gnss_pose"]:
        prefix = sel["gnss_pose"].rsplit("/", 1)[0]
        same = [n for n, t in types.items() if t == T_FIX and n.startswith(prefix)]
        if same:
            sel["gnss_fix"] = same[0]
    for k, v in list(sel.items()):
        if v is not None and v not in types:
            sys.exit(f"Topic {v!r} ({k}) is not in the bag")
    return sel


def scalar_value(m):
    """(value, valid) of a speed / steering message: std_msgs .data, PACMod 3 reports."""
    if hasattr(m, "data"):
        return m.data, True
    if hasattr(m, "vehicle_speed"):
        return m.vehicle_speed, bool(m.vehicle_speed_valid)
    return m.output, True


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def read_bag(path, sel, types, max_duration=None):
    """Return a dict of numpy arrays per role. Times are bag receive times [s]."""
    topic_to_role = {v: k for k, v in sel.items() if v}
    reader = open_reader(path)
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topic_to_role)))
    msg_cls = {t: get_message(types[t]) for t in topic_to_role}

    rows = defaultdict(list)
    t0 = None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns * 1e-9
        if t0 is None:
            t0 = t
        if max_duration is not None and t - t0 > max_duration:
            break
        role = topic_to_role[topic]
        m = deserialize_message(data, msg_cls[topic])
        if role == "imu":
            a, w = m.linear_acceleration, m.angular_velocity
            rows[role].append((t, a.x, a.y, a.z, w.x, w.y, w.z))
        elif role == "gnss_pose":
            p, q = m.pose.position, m.pose.orientation
            rows[role].append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w, stamp_s(m)))
        elif role == "gnss_fix":
            c = m.position_covariance
            rows[role].append((t, c[0], c[4], c[8], m.status.status))
        elif role == "twist":
            rows[role].append((t, m.twist.linear.x, m.twist.angular.z))
        elif role in ("speed", "steering"):
            value, valid = scalar_value(m)
            if valid:
                rows[role].append((t, value))
        elif role == "autonomous":
            rows[role].append((t, float(m.data)))
    del reader
    return {k: np.asarray(v, dtype=float) for k, v in rows.items()}, (t0 or 0.0)


# --------------------------------------------------------------------------- #
# Helpers
# --------------------------------------------------------------------------- #
def rate_stats(t):
    if len(t) < 3:
        return None
    dt = np.diff(t)
    dt = dt[dt > 0]
    return {
        "count": len(t),
        "rate_hz": 1.0 / np.median(dt),
        "dt_p99_ms": np.percentile(dt, 99) * 1e3,
        "max_gap_ms": dt.max() * 1e3,
        "max_gap_at_s": t[1:][np.argmax(np.diff(t))] - t[0],
    }


def moving_average(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    return np.convolve(x, k, mode="same")


def resample(t_src, x_src, t_dst):
    return np.interp(t_dst, t_src, x_src, left=np.nan, right=np.nan)


def yaw_from_quat(qx, qy, qz, qw):
    return np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def corr(a, b):
    m = np.isfinite(a) & np.isfinite(b)
    if m.sum() < 20 or np.std(a[m]) < 1e-9 or np.std(b[m]) < 1e-9:
        return float("nan"), int(m.sum())
    return float(np.corrcoef(a[m], b[m])[0, 1]), int(m.sum())


def ls_slope(x, y):
    """Least-squares slope through the origin, y = k x."""
    m = np.isfinite(x) & np.isfinite(y)
    if m.sum() < 20:
        return float("nan")
    return float(np.dot(x[m], y[m]) / max(np.dot(x[m], x[m]), 1e-12))


def segments(mask, t, min_len_s):
    """Contiguous True runs of mask that last at least min_len_s, as (i0, i1) index pairs."""
    out, i0 = [], None
    for i, m in enumerate(mask):
        if m and i0 is None:
            i0 = i
        if (not m or i == len(mask) - 1) and i0 is not None:
            i1 = i if m else i - 1
            if t[i1] - t[i0] >= min_len_s:
                out.append((i0, i1))
            i0 = None
    return out


def round_up(x, step):
    return step * math.ceil(x / step)


# --------------------------------------------------------------------------- #
# Analysis
# --------------------------------------------------------------------------- #
class Report:
    def __init__(self):
        self.lines = []
        self.params = {}       # name -> value
        self.why = {}          # name -> short reason (YAML comment)
        self.warnings = []

    def h(self, title):
        self.lines.append("")
        self.lines.append(f"== {title} " + "=" * max(0, 70 - len(title)))

    def p(self, text=""):
        self.lines.append(text)

    def warn(self, text):
        self.warnings.append(text)
        self.lines.append(f"  !! {text}")

    def set(self, name, value, why):
        self.params[name] = value
        self.why[name] = why


def gnss_kinematics(d, min_speed, grid_hz=10.0):
    """Speed, course and course rate from the GNSS position track.

    Derivatives use the header stamps (bag receive times jitter), on a uniform grid;
    the returned times are mapped back to bag time so they line up with the other topics.
    """
    g = d["gnss_pose"]
    tb, x, y, ts = g[:, 0], g[:, 1], g[:, 2], g[:, 8]
    if not (np.all(ts > 0) and np.all(np.diff(ts) >= 0)):
        ts = tb
    # Positions often repeat (pose republished faster than the receiver updates): drop them.
    keep = np.r_[True, ((np.diff(x) != 0) | (np.diff(y) != 0)) & (np.diff(ts) > 0)]
    tb, ts, x, y = tb[keep], ts[keep], x[keep], y[keep]
    if len(ts) < 20 or ts[-1] - ts[0] < 5:
        return None
    tg = np.arange(ts[0], ts[-1], 1.0 / grid_hz)
    xg, yg = np.interp(tg, ts, x), np.interp(tg, ts, y)
    dt = 1.0 / grid_hz
    vx, vy = np.gradient(xg, dt), np.gradient(yg, dt)
    spd = np.hypot(vx, vy)
    course = np.unwrap(np.arctan2(vy, vx))
    n = max(1, int(round(0.5 * grid_hz)))  # 0.5 s smoothing
    rate = np.gradient(moving_average(course, n), dt)
    acc = np.gradient(moving_average(spd, n), dt)
    slow = spd < min_speed
    # Smoothing near the ends and position jumps give nonsense rates: drop them.
    bad = slow | (np.abs(rate) > 1.5)
    bad[:n] = bad[-n:] = True
    rate[bad] = np.nan
    acc[slow] = np.nan
    return {"t": np.interp(tg, ts, tb), "speed": spd, "course": course, "course_rate": rate,
            "acc": acc, "update_hz": 1.0 / np.median(np.diff(ts))}


def vehicle_speed(d, speed_scale):
    if "twist" in d and len(d["twist"]):
        return d["twist"][:, 0], d["twist"][:, 1] * speed_scale, "twist.linear.x"
    if "speed" in d and len(d["speed"]):
        return d["speed"][:, 0], d["speed"][:, 1] * speed_scale, "speed topic"
    return None, None, None


def analyze(d, sel, types, args):
    r = Report()
    t_start = min(v[0, 0] for v in d.values() if len(v))

    # ---------------------------------------------------------------- topics
    r.h("Topics")
    for role, topic in sel.items():
        r.p(f"  {role:<11} {topic or '-':<45} {types.get(topic, '') if topic else ''}")
    if sel["imu"]:
        r.set("imu_topic", sel["imu"].lstrip("/"), "detected")
    else:
        r.warn("No sensor_msgs/Imu topic: the node cannot run on this bag.")
    if sel["gnss_pose"]:
        r.set("gnss_pose_topic", sel["gnss_pose"].lstrip("/"), "detected")
    if sel["gnss_fix"]:
        r.set("gnss_covariance_topic", sel["gnss_fix"].lstrip("/"), "detected")
    if sel["twist"]:
        r.set("vehicle_status_topic", sel["twist"].lstrip("/"), "detected")
    else:
        r.warn("No geometry_msgs/TwistStamped vehicle status. kalman_pos_node needs one "
               "(speed in linear.x); convert the speed/steering topics first.")
    if sel["autonomous"]:
        r.set("autonomous_mode_topic", sel["autonomous"].lstrip("/"), "detected")

    # ----------------------------------------------------------------- rates
    r.h("Rates and gaps (bag receive time)")
    stats = {}
    for role in sel:
        if role in d and len(d[role]):
            s = rate_stats(d[role][:, 0])
            if s:
                stats[role] = s
                r.p(f"  {role:<11} {s['rate_hz']:7.1f} Hz  n={s['count']:<6} "
                    f"p99 dt={s['dt_p99_ms']:7.1f} ms  max gap={s['max_gap_ms']:7.1f} ms "
                    f"@ {s['max_gap_at_s']:.1f} s")
    vehicle_role = "twist" if "twist" in stats else ("speed" if "speed" in stats else None)
    driving_inputs = [x for x in ("imu", vehicle_role) if x in stats]
    if driving_inputs:
        slowest = min(stats[x]["rate_hz"] for x in driving_inputs)
        loop = max([n for n in NICE_RATES if n <= slowest * 1.05] or [NICE_RATES[0]])
        r.set("loop_rate_hz", int(loop),
              f"slowest of IMU/vehicle inputs is {slowest:.1f} Hz")
        gap = max(stats[x]["max_gap_ms"] for x in driving_inputs)
        timeout = max(200.0, round_up(3.0 * gap, 100.0))
        r.set("msg_timeout", float(timeout), f"3x the largest IMU/vehicle gap ({gap:.0f} ms)")
        if gap > 1000:
            r.warn(f"An IMU/vehicle gap of {gap:.0f} ms: the estimation would stop there.")

    # ------------------------------------------------------- GNSS reference
    gk = None
    if "gnss_pose" in d and len(d["gnss_pose"]) > 20:
        gk = gnss_kinematics(d, args.min_speed)
    r.h("GNSS track")
    if gk is None:
        r.p("  no usable GNSS pose: sign and axis checks are skipped")
    else:
        moving = gk["speed"] > args.min_speed
        r.p(f"  position update rate {gk['update_hz']:.1f} Hz, "
            f"moving (> {args.min_speed} m/s) {100 * moving.mean():.0f}% of the time, "
            f"p99 speed {np.nanpercentile(gk['speed'], 99):.1f} m/s")
        jumps = int((gk["speed"] > 70).sum())
        if jumps:
            r.warn(f"{jumps} GNSS position jump(s) (> 70 m/s apparent speed).")
        q = d["gnss_pose"][:, 4:8]
        has_ori = np.any(np.abs(q).sum(axis=1) > 0)
        r.p(f"  pose orientation present: {'yes' if has_ori else 'no (all-zero quaternion)'}")
        if has_ori:
            # Compare the reported heading with the course over ground.
            yaw = yaw_from_quat(q[:, 0], q[:, 1], q[:, 2], q[:, 3])
            yaw_i = np.interp(gk["t"], d["gnss_pose"][:, 0], np.unwrap(yaw))
            diff = np.angle(np.exp(1j * (yaw_i - gk["course"])))[moving]
            if len(diff) > 20:
                off = math.degrees(np.angle(np.mean(np.exp(1j * diff))))
                r.p(f"  pose heading - course over ground: mean {off:+.1f} deg, "
                    f"spread {math.degrees(np.std(np.angle(np.exp(1j*(diff - math.radians(off)))))):.1f} deg")
                if abs(off) > 15:
                    r.warn(f"GNSS heading differs from the driving direction by {off:+.0f} deg "
                           "(frame convention? NED vs ENU, or antenna yaw offset).")

    # -------------------------------------------------- vehicle speed unit
    vt, vv, vsrc = vehicle_speed(d, 1.0)
    speed_scale = 1.0
    if gk is not None and vt is not None:
        r.h("Vehicle speed vs GNSS speed")
        v_i = resample(vt, vv, gk["t"])
        m = (gk["speed"] > max(args.min_speed, 2.0)) & np.isfinite(v_i)
        if m.sum() > 20:
            k = float(np.median(v_i[m] / gk["speed"][m]))
            r.p(f"  {vsrc} / GNSS speed: median ratio {k:.3f} (n={m.sum()})")
            if abs(k - 3.6) < 0.25:
                r.warn("Vehicle speed looks like km/h; the node expects m/s (divide by 3.6).")
                speed_scale = 1 / 3.6
            elif k < 0:
                r.warn("Vehicle speed is negative while driving forward.")
                speed_scale = -1.0
            elif abs(k - 1) > 0.1:
                r.warn(f"Vehicle speed is off by {100 * (k - 1):+.0f}% versus GNSS "
                       "(wheel radius / scale?).")
            else:
                r.p("  OK: m/s, scale within 10%")
        vt, vv, vsrc = vehicle_speed(d, speed_scale)

    # -------------------------------------------------------- IMU yaw rate
    if gk is not None and "imu" in d:
        imu = d["imu"]
        r.h("IMU yaw rate sign (vs GNSS course rate)")
        wz = resample(imu[:, 0], moving_average(imu[:, 6], 5), gk["t"])
        c, n = corr(wz, gk["course_rate"])
        r.p(f"  corr(imu angular_velocity.z, d(course)/dt) = {c:+.3f} (n={n})")
        # The other two axes, to detect a rotated IMU.
        for ax, col in (("x", 4), ("y", 5)):
            cc, _ = corr(resample(imu[:, 0], moving_average(imu[:, col], 5), gk["t"]),
                         gk["course_rate"])
            r.p(f"  corr(imu angular_velocity.{ax}, d(course)/dt) = {cc:+.3f}")
            if np.isfinite(cc) and abs(cc) > max(0.5, abs(c) if np.isfinite(c) else 0):
                r.warn(f"Yaw rate shows up on angular_velocity.{ax}, not z: IMU frame is rotated.")
        if np.isfinite(c) and abs(c) > 0.3:
            inv = bool(c < 0)
            r.set("invert_yaw_rate", inv, f"corr {c:+.2f} with the GNSS course rate")
            k = ls_slope(gk["course_rate"], wz)
            r.p(f"  slope imu/gnss = {k:+.3f} "
                f"{'(OK)' if abs(abs(k) - 1) < 0.15 else '(unit or frame problem?)'}")
        else:
            r.warn("Not enough turning to decide the yaw-rate sign.")

        # ------------------------------------------- longitudinal axis
        r.h("IMU longitudinal axis (vs d(speed)/dt)")
        if vt is not None:
            n = max(1, int(round(0.5 / np.median(np.diff(vt)))))
            vacc = np.gradient(moving_average(vv, n)) / np.gradient(vt)
            ref_t, ref_a, ref_name = vt, vacc, f"d({vsrc})/dt"
        else:
            ref_t, ref_a, ref_name = gk["t"], gk["acc"], "d(GNSS speed)/dt"
        res = {}
        for ax, col in (("x", 1), ("y", 2), ("z", 3)):
            a = resample(imu[:, 0], moving_average(imu[:, col], 25), ref_t)
            res[ax], _ = corr(a, ref_a)
            r.p(f"  corr(imu linear_acceleration.{ax}, {ref_name}) = {res[ax]:+.3f}")
        best = max(res, key=lambda k: abs(res[k]) if np.isfinite(res[k]) else -1)
        if np.isfinite(res[best]) and abs(res[best]) > 0.3:
            sign = "+" if res[best] > 0 else "-"
            r.p(f"  forward axis: {sign}{best}")
            if (best, sign) != ("y", "+"):
                r.warn(f"kalman_pos_node uses linear_acceleration.y as longitudinal (and .x as "
                       f"lateral), but forward is {sign}{best} in this bag: transform the IMU "
                       "(imu_transformer) or swap the axes in the node.")
            else:
                r.p("  OK: matches the node (longitudinal = linear_acceleration.y)")
        else:
            r.warn("Not enough acceleration/braking to find the longitudinal axis.")
            best = None

        # ------------------------------------------- lateral axis
        r.h("IMU lateral axis (vs v * d(course)/dt, left positive)")
        lat_ref = gk["speed"] * gk["course_rate"]
        lres = {}
        for ax, col in (("x", 1), ("y", 2)):
            if ax == best:
                continue
            a = resample(imu[:, 0], moving_average(imu[:, col], 25), gk["t"])
            lres[ax], _ = corr(a, lat_ref)
            r.p(f"  corr(imu linear_acceleration.{ax}, v * d(course)/dt) = {lres[ax]:+.3f}")
        lat = max(lres, key=lambda k: abs(lres[k]) if np.isfinite(lres[k]) else -1) if lres else None
        if lat and np.isfinite(lres[lat]) and abs(lres[lat]) > 0.3:
            lsign = "+" if lres[lat] > 0 else "-"
            r.p(f"  left axis: {lsign}{lat}")
            if best is not None and np.isfinite(res[best]) and abs(res[best]) > 0.3:
                axes = f"{sign}{best},{lsign}{lat}".replace("+", "")
                if axes == "y,x":
                    r.p("  OK: matches the node (lateral = linear_acceleration.x)")
                else:
                    r.p(f"  ekf_tuner.py --imu-axes {axes} simulates an IMU transformed to the "
                        f"node's axes (longitudinal = .y, lateral = .x)")
        else:
            r.warn("Not enough cornering to find the lateral axis.")

    # ------------------------------------------------- legacy_twist / steering
    if gk is not None and "imu" in d:
        r.h("Steering signal")
        imu = d["imu"]
        steer_t = steer = None
        steer_name = None
        if "twist" in d:
            tw = d["twist"]
            wz_tw = resample(imu[:, 0], moving_average(imu[:, 6], 5), tw[:, 0])
            c, _ = corr(tw[:, 2], wz_tw)
            k = ls_slope(wz_tw, tw[:, 2])
            r.p(f"  twist.angular.z vs IMU yaw rate: corr {c:+.3f}, slope {k:+.2f}, "
                f"range {np.nanmin(tw[:, 2]):+.2f}..{np.nanmax(tw[:, 2]):+.2f}")
            looks_like_yaw_rate = np.isfinite(c) and abs(c) > 0.9 and 0.7 < abs(k) < 1.4
            r.set("legacy_twist", not looks_like_yaw_rate,
                  "twist.angular.z " + ("is the yaw rate" if looks_like_yaw_rate
                                        else "is not the yaw rate -> steering wheel angle"))
            if not looks_like_yaw_rate:
                steer_t, steer, steer_name = tw[:, 0], tw[:, 2], "twist.angular.z"
        if steer is None and "steering" in d:
            steer_t, steer, steer_name = d["steering"][:, 0], d["steering"][:, 1], sel["steering"]

        if steer is not None and vt is not None:
            # Kinematic single track: yaw_rate = v * tan(delta_tire) / L
            L = args.wheelbase
            v_i = resample(vt, vv, steer_t)
            wz_i = resample(imu[:, 0], moving_average(imu[:, 6], 5), steer_t)
            if r.params.get("invert_yaw_rate"):
                wz_i = -wz_i
            m = (v_i > max(args.min_speed, 2.0)) & (v_i < 12.0) & np.isfinite(wz_i)
            delta = np.full_like(v_i, np.nan)
            delta[m] = np.arctan(wz_i[m] * L / v_i[m])
            big = m & (np.abs(delta) > math.radians(1.0))
            c, n = corr(steer[big], delta[big]) if big.sum() else (float("nan"), 0)
            r.p(f"  {steer_name}: range {np.nanmin(steer):+.3f}..{np.nanmax(steer):+.3f}")
            r.p(f"  vs tire angle from v*tan(d)/L (L={L} m): corr {c:+.3f} (n={n})")
            if np.isfinite(c) and abs(c) > 0.7:
                ratio = ls_slope(delta[big], steer[big])
                r.p(f"  signal / tire angle [rad] = {ratio:+.2f}")
                # The node computes tire angle = signal / vehicle_param_swr, so swr = ratio
                # whatever the unit is. Still name the most likely unit for the user.
                kinds = {"tire angle [rad]": 1.0, "tire angle [deg]": math.degrees(1.0),
                         "steering wheel angle [rad] (ratio ~16)": 16.0,
                         "steering wheel angle [deg] (ratio ~16)": 16.0 * math.degrees(1.0)}
                kind = min(kinds, key=lambda k: abs(math.log(abs(ratio) / kinds[k])))
                off = abs(ratio) / kinds[kind]
                r.p(f"  most likely: {kind}, {off:.2f}x the nominal ratio")
                if abs(math.log(off)) > math.log(1.5):
                    r.warn(f"Steering scale is {off:.2f}x the nominal {kind}: check the unit, "
                           "the --wheelbase, or the signal.")
                r.set("vehicle_param_swr", round(abs(ratio), 3),
                      f"signal / tire angle (node: tire = signal / swr), L={L} m, {kind}")
                if ratio < 0:
                    r.warn("Steering sign is opposite to the yaw rate (left should be positive).")
            else:
                r.warn("Steering does not explain the yaw rate well (wrong topic, unit, or "
                       "too little cornering); swr not estimated.")

    # --------------------------------------------------------- standstill
    r.h("Standstill: IMU bias and noise")
    if "imu" in d and vt is not None:
        imu = d["imu"]
        v_i = resample(vt, np.abs(vv), imu[:, 0])
        still = np.nan_to_num(v_i, nan=1.0) < args.still_speed
        if gk is not None:
            g_i = np.interp(imu[:, 0], gk["t"], gk["speed"])
            still &= g_i < max(args.still_speed * 4, 0.3)
        segs = segments(still, imu[:, 0], args.min_still)
        # Trim 0.5 s at both ends: the car is still settling.
        idx = []
        for i0, i1 in segs:
            ts = imu[i0:i1 + 1, 0]
            sub = np.arange(i0, i1 + 1)[(ts > ts[0] + 0.5) & (ts < ts[-1] - 0.5)]
            idx.extend(sub.tolist())
        tot = sum(imu[i1, 0] - imu[i0, 0] for i0, i1 in segs)
        r.p(f"  {len(segs)} standstill segment(s) >= {args.min_still} s, {tot:.1f} s total")
        if len(idx) > 50:
            s = imu[idx]
            names = ["acc.x", "acc.y", "acc.z", "gyro.x", "gyro.y", "gyro.z"]
            mean, std = s[:, 1:].mean(axis=0), s[:, 1:].std(axis=0)
            for nme, mu, sd in zip(names, mean, std):
                unit = "m/s^2" if nme.startswith("acc") else "rad/s"
                r.p(f"  {nme:<7} mean {mu:+.5f}  std {sd:.5f} {unit}  (var {sd**2:.3e})")
            gnorm = float(np.linalg.norm(mean[:3]))
            r.p(f"  |g| = {gnorm:.3f} m/s^2")
            if abs(gnorm - 9.81) > 0.3 and abs(gnorm) > 0.5:
                r.warn(f"|g| = {gnorm:.2f}: accelerometer scale or unit problem.")
            elif gnorm < 0.5:
                r.p("  (gravity already removed from linear_acceleration)")
            else:
                up = int(np.argmax(np.abs(mean[:3])))
                axis = "xyz"[up]
                sign = "+" if mean[up] > 0 else "-"
                r.p(f"  gravity reads on {sign}{axis}: that axis points "
                    f"{'up (ENU-like)' if sign == '+' else 'down (NED-like)'}")
                if axis != "z":
                    r.warn(f"Gravity is on the {axis} axis: the IMU is not mounted z-vertical.")
                others = [i for i in range(3) if i != up]
                tilts = [math.degrees(math.atan2(mean[i], abs(mean[up]))) for i in others]
                r.p("  tilt: " + ", ".join(f"{t:+.2f} deg towards {'xyz'[i]}"
                                           for i, t in zip(others, tilts))
                    + " (mounting tilt, or a slope where the car stood)")
            if abs(mean[5]) > 0.005:
                r.warn(f"Gyro z bias {math.degrees(mean[5]):+.3f} deg/s: "
                       f"{math.degrees(mean[5]) * 60:.0f} deg of yaw drift per minute without GNSS. "
                       "The node has no bias compensation.")
            r.p("  (bias and variance are reported only; the node has no parameter for them, "
                "the EKF Q/R are hard-coded in CombinedVehicleModel.cpp)")
        else:
            r.p("  not enough standstill data: no bias/noise estimate")
    else:
        r.p("  needs IMU and vehicle speed")

    # --------------------------------------------------------------- GNSS cov
    r.h("GNSS covariance (NavSatFix.position_covariance, m^2)")
    if "gnss_fix" in d and len(d["gnss_fix"]):
        f = d["gnss_fix"]
        horiz = np.maximum(f[:, 1], f[:, 2])
        valid = horiz > 0
        if valid.any():
            h = horiz[valid]
            p50, p95, p99 = np.percentile(h, [50, 95, 99])
            r.p(f"  max(var_x, var_y): median {p50:.4f}, p95 {p95:.4f}, p99 {p99:.4f}, "
                f"max {h.max():.4f}  (sigma median {math.sqrt(p50):.3f} m)")
            st = f[:, 4].astype(int)
            uniq, cnt = np.unique(st, return_counts=True)
            r.p("  NavSatFix.status: " + ", ".join(f"{u}: {c}" for u, c in zip(uniq, cnt)))
            limit = float(f"{max(p95 * 3, 0.05):.3g}")
            r.set("gnss_accuracy_limit", limit,
                  f"3x p95 of the variance ({p95:.3g}); the node compares the variance, not sigma")
            r.set("gnss_default_covariance", float(f"{max(p95, 1e-3):.3g}"),
                  "p95 of the variance, used only when the fix topic is missing")
            rej = float((h > limit).mean() * 100)
            r.p(f"  with that limit {rej:.1f}% of fixes would be rejected")
        else:
            r.warn("position_covariance is all zero: the node would accept every fix.")
    else:
        r.p("  no NavSatFix topic")

    r.t_start = t_start
    return r


# --------------------------------------------------------------------------- #
# Output
# --------------------------------------------------------------------------- #
def yaml_value(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, str):
        return f'"{v}"'
    return repr(v)


def write_yaml(r, path, bag):
    lines = [f"# Generated by mcap_precheck.py from {bag}",
             "# Starting values only: read the precheck report before using them.",
             f"{NODE_NAME}:",
             "  ros__parameters:"]
    for k, v in r.params.items():
        lines.append(f"    {k}: {yaml_value(v)}  # {r.why[k]}")
    with open(path, "w") as fh:
        fh.write("\n".join(lines) + "\n")


def plot(d, gk, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed: no plot", file=sys.stderr)
        return
    t0 = min(v[0, 0] for v in d.values() if len(v))
    fig, ax = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    if "imu" in d:
        ax[0].plot(d["imu"][:, 0] - t0, d["imu"][:, 6], lw=0.6, label="imu angular_velocity.z")
    if gk is not None:
        ax[0].plot(gk["t"] - t0, gk["course_rate"], lw=0.8, label="GNSS d(course)/dt")
        ax[1].plot(gk["t"] - t0, gk["speed"], lw=0.8, label="GNSS speed")
    if "twist" in d:
        ax[1].plot(d["twist"][:, 0] - t0, d["twist"][:, 1], lw=0.8, label="twist.linear.x")
        ax[2].plot(d["twist"][:, 0] - t0, d["twist"][:, 2], lw=0.8, label="twist.angular.z")
    if "speed" in d:
        ax[1].plot(d["speed"][:, 0] - t0, d["speed"][:, 1], lw=0.8, label="speed topic")
    if "steering" in d:
        ax[2].plot(d["steering"][:, 0] - t0, d["steering"][:, 1], lw=0.8, label="steering topic")
    ax[0].set_ylabel("rad/s")
    ax[1].set_ylabel("speed")
    ax[2].set_ylabel("steering")
    ax[2].set_xlabel("t [s]")
    for a in ax:
        a.legend(loc="upper right", fontsize=8)
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    print(f"plot written to {path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", help="MCAP file or rosbag2 directory")
    ap.add_argument("-o", "--output", help="write suggested parameters to this YAML file")
    ap.add_argument("--plot", help="write a PNG with yaw rate / speed / steering")
    ap.add_argument("--imu")
    ap.add_argument("--gnss-pose")
    ap.add_argument("--gnss-fix")
    ap.add_argument("--twist", help="geometry_msgs/TwistStamped vehicle status")
    ap.add_argument("--speed", help="std_msgs/Float32|64 or pacmod3 VehicleSpeedRpt speed (if there is no TwistStamped)")
    ap.add_argument("--steering", help="std_msgs/Float32|64 or pacmod3 SystemRptFloat steering")
    ap.add_argument("--autonomous", help="std_msgs/Bool autonomous mode")
    ap.add_argument("--wheelbase", type=float, default=2.7,
                    help="l1 + l2 [m] for the steering ratio check (default 2.7)")
    ap.add_argument("--min-speed", type=float, default=1.0,
                    help="GNSS course is used above this speed [m/s] (default 1.0)")
    ap.add_argument("--still-speed", type=float, default=0.05,
                    help="standstill if |v| below this [m/s] (default 0.05)")
    ap.add_argument("--min-still", type=float, default=2.0,
                    help="shortest standstill segment used [s] (default 2.0)")
    ap.add_argument("--max-duration", type=float, help="read only the first N seconds")
    args = ap.parse_args()

    types = list_topics(args.bag)
    sel = detect_topics(types, args)
    d, _ = read_bag(args.bag, sel, types, args.max_duration)
    if not d:
        sys.exit("None of the input topics have messages.")

    r = analyze(d, sel, types, args)
    print(f"kalman_pos MCAP precheck: {args.bag}")
    print("\n".join(r.lines))

    print("\n== Suggested parameters " + "=" * 48)
    for k, v in r.params.items():
        print(f"  {k}: {yaml_value(v):<28} # {r.why[k]}")
    if r.warnings:
        print(f"\n== {len(r.warnings)} warning(s) " + "=" * 52)
        for w in r.warnings:
            print(f"  - {w}")

    if args.output:
        write_yaml(r, args.output, args.bag)
        print(f"\nparameters written to {args.output}")
    if args.plot:
        gk = gnss_kinematics(d, args.min_speed) if "gnss_pose" in d else None
        plot(d, gk, args.plot)


if __name__ == "__main__":
    main()
