#!/usr/bin/env python3
"""Run a predefined movement set and record it as a numbered dataset folder.

Started by:  roslaunch cavex cavex.launch experiment:=true [exp_set:=default]
             [config_file:=...] [exp_label:=...] [exp_notes:="..."]

Operator procedure:
  1. Bring the system up (Back) and leave the robot on the ground (PACKED or READY).
     If the movement set has standup_s: 0, stand it up yourself first (Start).
  2. Press Triangle (cruise control). The runner takes over, stands the robot up
     (segment "standup", if standup_s > 0), records a standing baseline, then
     drives every move in the movement set.
  Press Triangle again at any time to abort: the joystick gets control back and
  everything recorded so far is still saved (status: aborted).

Each run writes <exp_dir>/<NNNN>_<label>/ containing:
  summary.csv     one row per segment, whole-robot metrics
  joints.csv      one row per segment x joint
  timeseries.csv  every /joint_states sample, wide format, for re-analysis
  imu.csv         every /imu/data sample (attitude, rates, acceleration)
  loadcell.csv    every /loadcell/raw sample (NAU7802 ADC counts)
  meta.yaml       config, git commit, movement set, status, servo covariates
  config.yaml     copy of the robot config file that was loaded
  params.yaml     /syropod parameters as the controller actually had them
and appends one line to <exp_dir>/index.csv.

Live topics (for Lichtblick / rostopic echo):
  /experiment/status          cavex/ExperimentStatus, 20 Hz: current segment and its
                              running metrics (same definitions as summary.csv)
  /experiment/segment_result  cavex/ExperimentStatus, once per finished segment
  /experiment/joints          sensor_msgs/JointState, 20 Hz: position = tracking error
                              (rad), effort = |load|, per joint

A segment is one phase of the run: "standup" (ground to walking stance, ends when the
controller reports RUNNING on /shc/robot_state), "stand" (baseline), "move" (velocity
commanded) or "pause" (zero velocity after a move, includes the wind-down).
Every CSV row carries exp_id and label, so files from several runs can be
concatenated directly.

Units
  effort        servo load as a fraction of rated max torque (1.0 = 100 %),
                as published on /joint_states by dynamixel_interface and mujoco_sim
  effort_int    integral of |effort| over the segment (fraction*s)
  track_err     actual - desired joint position (rad), desired from
                /desired_joint_states (zero-order hold)
  IMU (BNO055 /imu/data, blank if no IMU data). Axes are the IMU's own, so
  compare configs on the same mounting rather than reading signs literally.
    roll/pitch_mean  body attitude (deg): how the robot sits
    roll/pitch_std   attitude spread within the segment (deg): body sway
    yaw_rate_mean    measured turn rate (rad/s), compare with cmd_wz
    rock_rms         roll+pitch angular rate RMS (rad/s): rocking
    vib_rms          linear acceleration RMS, gravity removed (m/s^2): jerkiness
  Load cell (NAU7802 /loadcell/raw, blank if no data). Raw signed 24-bit ADC counts,
  not tared or scaled: subtract the "stand" segment (or a no-load run) and apply
  the calibration factor in analysis.
    loadcell_mean/std/min/max   over the segment (counts)
"""

import csv
import math
import os
import re
import shutil
import subprocess
import threading
from datetime import datetime

import rospkg
import rospy
import yaml
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Int8, Int32

try:
    from cavex.msg import ExperimentStatus
except ImportError:  # package not rebuilt yet: run without live topics
    ExperimentStatus = None
HAS_LOADCELL_FIELDS = ExperimentStatus is not None and "loadcell_mean" in ExperimentStatus.__slots__

try:
    from dynamixel_interface.msg import ServoDiags
except ImportError:  # sim-only machines may not have the driver built
    ServoDiags = None

CRUISE_EXTERNAL = -1
ROBOT_RUNNING = 2
ROBOT_STATES = {-2: "OFF", -1: "UNKNOWN", 0: "PACKED", 1: "READY", 2: "RUNNING"}
PUBLISH_HZ = 20
OVERLOAD = 0.8   # |load| at or above this counts as near-stall time
MAX_DT = 0.2     # sample gaps longer than this are not integrated (dropped data)


def _fmt(x, digits=6):
    """CSV-friendly number: blank for missing values."""
    if x is None or (isinstance(x, float) and math.isnan(x)):
        return ""
    return round(x, digits) if isinstance(x, float) else x


# ---------------------------------------------------------------------------
# Accumulation (no ROS dependencies: driven by the callbacks below)
# ---------------------------------------------------------------------------

class JointStats:
    def __init__(self):
        self.effort_int = 0.0
        self.effort_peak = 0.0
        self.overload_s = 0.0
        self.err_sq = 0.0
        self.err_max = 0.0
        self.err_n = 0

    def add(self, effort, err, dt):
        load = abs(effort)
        self.effort_int += load * dt
        self.effort_peak = max(self.effort_peak, load)
        if load >= OVERLOAD:
            self.overload_s += dt
        if err is not None:
            self.err_sq += err * err
            self.err_max = max(self.err_max, abs(err))
            self.err_n += 1

    @property
    def err_rms(self):
        return math.sqrt(self.err_sq / self.err_n) if self.err_n else None


class Segment:
    def __init__(self, index, phase, motion, rep, cmd, start):
        self.index = index
        self.phase = phase
        self.motion = motion
        self.rep = rep
        self.cmd = cmd            # (vx, vy, wz)
        self.start = start
        self.end = None
        self.joints = {}          # joint name -> JointStats, in /joint_states order
        self.imu_n = 0
        self.roll_sum = self.roll_sq = 0.0
        self.pitch_sum = self.pitch_sq = 0.0
        self.yaw_rate_sum = 0.0
        self.rock_sq = 0.0
        self.vib_sq = 0.0
        self.lc_n = 0
        self.lc_ref = None        # first sample: sums are taken about it so the variance keeps
        self.lc_sum = self.lc_sq = 0.0   # its precision when the offset is large and the noise small
        self.lc_min = self.lc_max = None
        self.voltage_sum = 0.0
        self.voltage_n = 0
        self.temp_max = None

    def imu_stats(self):
        """(roll_mean, roll_std, pitch_mean, pitch_std, yaw_rate_mean, rock_rms, vib_rms), or Nones."""
        n = self.imu_n
        if n == 0:
            return (None,) * 7

        def mean_std(total, sq):
            m = total / n
            return math.degrees(m), math.degrees(math.sqrt(max(sq / n - m * m, 0.0)))
        return mean_std(self.roll_sum, self.roll_sq) + mean_std(self.pitch_sum, self.pitch_sq) + (
            self.yaw_rate_sum / n, math.sqrt(self.rock_sq / n), math.sqrt(self.vib_sq / n))

    def loadcell_stats(self):
        """(mean, std, min, max) in raw counts, or Nones."""
        n = self.lc_n
        if n == 0:
            return (None,) * 4
        m = self.lc_sum / n
        return self.lc_ref + m, math.sqrt(max(self.lc_sq / n - m * m, 0.0)), self.lc_min, self.lc_max

    @property
    def duration(self):
        return (self.end - self.start) if self.end is not None else 0.0


class Recorder:
    """Thread-safe store of segments, fed by ROS callbacks."""

    def __init__(self):
        self.lock = threading.Lock()
        self.segments = []
        self.current = None
        self.desired = {}
        self.last_sample_t = None
        self.t0 = None
        self.ts_writer = None
        self.ts_joints = None
        self.imu_writer = None
        self.imu_total = 0
        self.lc_writer = None
        self.lc_total = 0
        self.latest = {}          # joint -> (tracking error or None, |load|), newest sample
        self.voltage_first = self.voltage_last = None
        self.temp_first = self.temp_last = None

    def open_timeseries(self, path):
        self.ts_file = open(path, "w", newline="")
        self.ts_writer = csv.writer(self.ts_file)

    def open_imu(self, path):
        self.imu_file = open(path, "w", newline="")
        self.imu_writer = csv.writer(self.imu_file)
        self.imu_writer.writerow(["t", "segment", "phase", "motion", "rep", "roll_deg", "pitch_deg",
                                  "wx", "wy", "wz", "ax", "ay", "az"])

    def open_loadcell(self, path):
        self.lc_file = open(path, "w", newline="")
        self.lc_writer = csv.writer(self.lc_file)
        self.lc_writer.writerow(["t", "segment", "phase", "motion", "rep", "raw"])

    def close_timeseries(self):
        with self.lock:
            if self.ts_writer is not None:
                self.ts_file.close()
                self.ts_writer = None
            if self.imu_writer is not None:
                self.imu_file.close()
                self.imu_writer = None
            if self.lc_writer is not None:
                self.lc_file.close()
                self.lc_writer = None

    def begin(self, phase, motion, rep, cmd, t):
        with self.lock:
            if self.t0 is None:
                self.t0 = t
            previous = self.current
            if previous is not None:
                previous.end = t
            self.current = Segment(len(self.segments) + 1, phase, motion, rep, cmd, t)
            self.segments.append(self.current)
            return previous

    def finish(self, t):
        """End the current segment; returns it (or None)."""
        with self.lock:
            last = self.current
            if last is not None:
                last.end = t
                self.current = None
            return last

    def snapshot(self, now):
        """(current segment, its running metrics, latest per-joint values), consistent under the lock."""
        with self.lock:
            seg = self.current
            return seg, (segment_metrics(seg, now) if seg else None), dict(self.latest)

    def on_desired(self, names, positions):
        with self.lock:
            self.desired.update(zip(names, positions))

    def on_joint_state(self, t, names, positions, efforts):
        with self.lock:
            dt = 0.0 if self.last_sample_t is None else t - self.last_sample_t
            self.last_sample_t = t
            seg = self.current
            if seg is None:
                return
            if dt <= 0.0 or dt > MAX_DT:
                dt = 0.0
            row_des = []
            for i, name in enumerate(names):
                pos = positions[i] if i < len(positions) else float("nan")
                eff = efforts[i] if i < len(efforts) else 0.0
                des = self.desired.get(name)
                err = (pos - des) if des is not None else None
                seg.joints.setdefault(name, JointStats()).add(eff, err, dt)
                self.latest[name] = (err, abs(eff))
                row_des.append((pos, des, eff))
            if self.ts_writer is not None:
                if self.ts_joints is None:
                    self.ts_joints = list(names)
                    header = ["t", "segment", "phase", "motion", "rep"]
                    for n in self.ts_joints:
                        header += [n + "_pos", n + "_des", n + "_effort"]
                    self.ts_writer.writerow(header)
                if list(names) == self.ts_joints:
                    row = [_fmt(t - self.t0), seg.index, seg.phase, seg.motion, seg.rep]
                    for pos, des, eff in row_des:
                        row += [_fmt(pos), _fmt(des), _fmt(eff)]
                    self.ts_writer.writerow(row)

    def on_imu(self, t, roll, pitch, w, a):
        """roll/pitch in rad, w = angular velocity (x, y, z) rad/s, a = linear accel m/s^2."""
        with self.lock:
            seg = self.current
            if seg is None:
                return
            seg.imu_n += 1
            self.imu_total += 1
            seg.roll_sum += roll
            seg.roll_sq += roll * roll
            seg.pitch_sum += pitch
            seg.pitch_sq += pitch * pitch
            seg.yaw_rate_sum += w[2]
            seg.rock_sq += w[0] * w[0] + w[1] * w[1]
            seg.vib_sq += a[0] * a[0] + a[1] * a[1] + a[2] * a[2]
            if self.imu_writer is not None:
                self.imu_writer.writerow(
                    [_fmt(t - self.t0), seg.index, seg.phase, seg.motion, seg.rep,
                     _fmt(math.degrees(roll), 4), _fmt(math.degrees(pitch), 4)]
                    + [_fmt(v) for v in w] + [_fmt(v) for v in a])

    def on_loadcell(self, t, raw):
        """raw = signed ADC counts from the NAU7802."""
        with self.lock:
            seg = self.current
            if seg is None:
                return
            if seg.lc_ref is None:
                seg.lc_ref = raw
                seg.lc_min = seg.lc_max = raw
            d = raw - seg.lc_ref
            seg.lc_n += 1
            seg.lc_sum += d
            seg.lc_sq += d * d
            seg.lc_min = min(seg.lc_min, raw)
            seg.lc_max = max(seg.lc_max, raw)
            self.lc_total += 1
            if self.lc_writer is not None:
                self.lc_writer.writerow([_fmt(t - self.t0), seg.index, seg.phase, seg.motion, seg.rep, raw])

    def on_diagnostics(self, voltages, temps):
        if not voltages:
            return
        v = sum(voltages) / len(voltages)
        tmax = max(temps) if temps else None
        with self.lock:
            if self.voltage_first is None:
                self.voltage_first, self.temp_first = v, tmax
            self.voltage_last, self.temp_last = v, tmax
            seg = self.current
            if seg is not None:
                seg.voltage_sum += v
                seg.voltage_n += 1
                if tmax is not None:
                    seg.temp_max = tmax if seg.temp_max is None else max(seg.temp_max, tmax)


# ---------------------------------------------------------------------------
# Output
# ---------------------------------------------------------------------------

SUMMARY_COLS = [
    "exp_id", "label", "segment", "phase", "motion", "rep", "cmd_vx", "cmd_vy", "cmd_wz",
    "start_s", "duration_s", "effort_int", "effort_mean", "effort_peak", "effort_peak_joint",
    "overload_s", "track_rms", "track_max", "track_max_joint",
    "roll_mean_deg", "roll_std_deg", "pitch_mean_deg", "pitch_std_deg",
    "yaw_rate_mean", "rock_rms", "vib_rms", "voltage_mean", "temp_max",
    "loadcell_mean", "loadcell_std", "loadcell_min", "loadcell_max",
]

JOINT_COLS = [
    "exp_id", "label", "segment", "phase", "motion", "rep", "joint", "leg", "link",
    "duration_s", "effort_int", "effort_mean", "effort_peak", "overload_s", "track_rms", "track_max",
]


IMU_KEYS = ["roll_mean_deg", "roll_std_deg", "pitch_mean_deg", "pitch_std_deg",
            "yaw_rate_mean", "rock_rms", "vib_rms"]
LOADCELL_KEYS = ["loadcell_mean", "loadcell_std", "loadcell_min", "loadcell_max"]


def segment_metrics(s, now=None):
    """Whole-robot metrics for one segment. Used for summary.csv and the live topics,
    so both always agree. For a segment still running, pass `now`."""
    joints = s.joints
    d = s.duration if s.end is not None else max((now if now is not None else s.start) - s.start, 0.0)
    effort_int = sum(j.effort_int for j in joints.values())
    peak_joint = max(joints, key=lambda n: joints[n].effort_peak, default=None)
    err_sq = sum(j.err_sq for j in joints.values())
    err_n = sum(j.err_n for j in joints.values())
    err_joint = max(joints, key=lambda n: joints[n].err_max, default=None) if err_n else None
    m = {
        "duration_s": d,
        "effort_int": effort_int,
        "effort_mean": effort_int / d if d > 0 else None,
        "effort_peak": joints[peak_joint].effort_peak if peak_joint else None,
        "effort_peak_joint": peak_joint or "",
        "overload_s": sum(j.overload_s for j in joints.values()),
        "track_rms": math.sqrt(err_sq / err_n) if err_n else None,
        "track_max": joints[err_joint].err_max if err_joint else None,
        "track_max_joint": err_joint or "",
        "voltage_mean": s.voltage_sum / s.voltage_n if s.voltage_n else None,
        "temp_max": s.temp_max,
    }
    m.update(zip(IMU_KEYS, s.imu_stats()))
    m.update(zip(LOADCELL_KEYS, s.loadcell_stats()))
    return m


def write_summary(path, exp_id, label, segments, t0):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(SUMMARY_COLS)
        for s in segments:
            m = segment_metrics(s)
            w.writerow([
                exp_id, label, s.index, s.phase, s.motion, s.rep,
                _fmt(s.cmd[0]), _fmt(s.cmd[1]), _fmt(s.cmd[2]),
                _fmt(s.start - t0, 3), _fmt(m["duration_s"], 3),
                _fmt(m["effort_int"]), _fmt(m["effort_mean"]),
                _fmt(m["effort_peak"]), m["effort_peak_joint"],
                _fmt(m["overload_s"], 3), _fmt(m["track_rms"]), _fmt(m["track_max"]), m["track_max_joint"],
            ] + [_fmt(m[k], 4) for k in IMU_KEYS] + [
                _fmt(m["voltage_mean"], 3), _fmt(m["temp_max"]),
            ] + [_fmt(m[k], 1) for k in LOADCELL_KEYS])


def write_joints(path, exp_id, label, segments):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(JOINT_COLS)
        for s in segments:
            d = s.duration
            for name, j in s.joints.items():
                parts = name.split("_")
                w.writerow([
                    exp_id, label, s.index, s.phase, s.motion, s.rep, name,
                    parts[0] if len(parts) > 1 else "", parts[1] if len(parts) > 2 else "",
                    _fmt(d, 3), _fmt(j.effort_int), _fmt(j.effort_int / d if d > 0 else None),
                    _fmt(j.effort_peak), _fmt(j.overload_s, 3), _fmt(j.err_rms), _fmt(j.err_max if j.err_n else None),
                ])


def next_run_dir(base, label):
    os.makedirs(base, exist_ok=True)
    taken = [int(m.group(1)) for m in (re.match(r"(\d{4})_", d) for d in os.listdir(base)) if m]
    exp_id = max(taken, default=0) + 1
    safe = re.sub(r"[^A-Za-z0-9_.-]+", "-", label).strip("-") or "run"
    path = os.path.join(base, "%04d_%s" % (exp_id, safe))
    os.makedirs(path)
    return exp_id, path


def git_info(path):
    def git(*args):
        return subprocess.check_output(["git", "-c", "safe.directory=*", "-C", path] + list(args),
                                       stderr=subprocess.DEVNULL, universal_newlines=True).strip()
    try:
        return {"commit": git("rev-parse", "--short", "HEAD"), "dirty": bool(git("status", "--porcelain"))}
    except (OSError, subprocess.CalledProcessError):
        return {"commit": "unknown", "dirty": None}


def append_index(base, row):
    path = os.path.join(base, "index.csv")
    cols = ["exp_id", "folder", "label", "started", "status", "config", "movement_set",
            "segments", "git_commit", "git_dirty", "notes"]
    new = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(cols)
        w.writerow([row.get(c, "") for c in cols])


# ---------------------------------------------------------------------------
# ROS node
# ---------------------------------------------------------------------------

class ExperimentRunner:
    def __init__(self):
        self.config_file = rospy.get_param("~config_file", "")
        default_label = os.path.splitext(os.path.basename(self.config_file))[0] or "run"
        self.label = rospy.get_param("~label", "") or default_label
        self.exp_dir = os.path.expanduser(rospy.get_param("~exp_dir", "~/cavex_experiments"))
        self.notes = rospy.get_param("~notes", "")
        self.set_name = rospy.get_param("~set_name", "default")
        self.set = rospy.get_param("~movement_set")
        self.save_timeseries = rospy.get_param("~save_timeseries", True)

        self.reps = int(self.set.get("reps", 1))
        self.standup_s = float(self.set.get("standup_s", 0.0))  # time limit for standing up; 0 = skip
        self.stand_s = float(self.set.get("stand_s", 10.0))
        self.pause_s = float(self.set.get("pause_s", 4.0))
        self.moves = self.set.get("moves", []) or []

        self.rec = Recorder()
        self.cruise_mode = None
        self.robot_state = None   # requested by the remote
        self.shc_state = None     # actual, from the controller (None: SHC too old to publish it)
        self.finalised = False
        self.final_lock = threading.Lock()
        self.run_dir = None
        self.exp_id = None
        self.started = None
        self.status = "not_started"

        self.pub = rospy.Publisher("/syropod_remote/external_body_velocity", Twist, queue_size=1)
        self.state_pub = rospy.Publisher("/syropod_remote/external_robot_state", Int8, queue_size=1)
        self.joints_pub = rospy.Publisher("/experiment/joints", JointState, queue_size=1)
        if ExperimentStatus is not None:
            self.status_pub = rospy.Publisher("/experiment/status", ExperimentStatus, queue_size=1)
            self.result_pub = rospy.Publisher("/experiment/segment_result", ExperimentStatus,
                                              queue_size=50, latch=True)
        else:
            self.status_pub = self.result_pub = None
            rospy.logwarn("cavex/ExperimentStatus not built (run catkin_make): "
                          "/experiment/status and /experiment/segment_result are disabled")
        self.segment_count = (2 if self.standup_s > 0 else 1) + self.reps * len(self.moves) * (2 if self.pause_s > 0 else 1)
        self.planned_s = 0.0
        rospy.Subscriber("/syropod_remote/cruise_control_mode", Int8, self._cruise_cb)
        rospy.Subscriber("/syropod_remote/robot_state", Int8, self._state_cb)
        rospy.Subscriber("/shc/robot_state", Int8, self._shc_state_cb)
        rospy.Subscriber("/joint_states", JointState, self._joint_cb, queue_size=200)
        rospy.Subscriber("/desired_joint_states", JointState, self._desired_cb, queue_size=200)
        self.imu_topic = rospy.get_param("~imu_topic", "/imu/data")
        rospy.Subscriber(self.imu_topic, Imu, self._imu_cb, queue_size=200)
        self.loadcell_topic = rospy.get_param("~loadcell_topic", "/loadcell/raw")
        rospy.Subscriber(self.loadcell_topic, Int32, self._loadcell_cb, queue_size=200)
        if ServoDiags is not None:
            rospy.Subscriber("/servo_diagnostics", ServoDiags, self._diag_cb, queue_size=5)
        rospy.on_shutdown(self._on_shutdown)
        self.rate = rospy.Rate(PUBLISH_HZ)

        mode = rospy.get_param("/syropod/parameters/velocity_input_mode", "unknown")
        if mode != "real":
            rospy.logwarn("velocity_input_mode is '%s', not 'real': commands are throttle fractions, "
                          "so configs with different geometry will walk at different speeds", mode)

    # --- callbacks ---------------------------------------------------------

    def _cruise_cb(self, msg):
        self.cruise_mode = msg.data

    def _state_cb(self, msg):
        self.robot_state = msg.data

    def _shc_state_cb(self, msg):
        self.shc_state = msg.data

    def _joint_cb(self, msg):
        self.rec.on_joint_state(rospy.get_time(), msg.name, msg.position, msg.effort)

    def _desired_cb(self, msg):
        self.rec.on_desired(msg.name, msg.position)

    def _imu_cb(self, msg):
        q = msg.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        w, a = msg.angular_velocity, msg.linear_acceleration
        self.rec.on_imu(rospy.get_time(), roll, pitch, (w.x, w.y, w.z), (a.x, a.y, a.z))

    def _loadcell_cb(self, msg):
        self.rec.on_loadcell(rospy.get_time(), msg.data)

    def _diag_cb(self, msg):
        self.rec.on_diagnostics([d.voltage for d in msg.diagnostics],
                                [d.temperature for d in msg.diagnostics])

    # --- driving -----------------------------------------------------------

    def _external(self):
        return self.cruise_mode == CRUISE_EXTERNAL

    def _send(self, vx=0.0, vy=0.0, wz=0.0):
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, wz
        self.pub.publish(cmd)

    def _hold(self, cmd, seconds):
        """Publish cmd for `seconds`. False if the operator aborted."""
        end = rospy.get_time() + seconds
        while rospy.get_time() < end:
            if not self._external():
                self._send()
                return False
            self._send(*cmd)
            self._publish_live()
            self.rate.sleep()
        return True

    def _wait_for_external(self):
        if self.standup_s > 0:
            rospy.loginfo("Experiment '%s' (%s): leave the robot on the ground, press Triangle: "
                          "the runner stands it up", self.label, self.set_name)
        else:
            rospy.loginfo("Experiment '%s' (%s): stand the robot up (Start), then press Triangle",
                          self.label, self.set_name)
        warned = False
        while not self._external():
            self._send()  # zeros keep flowing so the remote switches to EXTERNAL without moving
            if (self.standup_s <= 0 and self.robot_state is not None
                    and self.robot_state != ROBOT_RUNNING and not warned):
                rospy.logwarn("Robot is not RUNNING yet (state %d)", self.robot_state)
                warned = True
            self._publish_live()
            self.rate.sleep()

    def _standup(self):
        """Request RUNNING and record the transition as segment "standup".
        False if the operator aborted or the controller did not get there within standup_s."""
        state = self.shc_state if self.shc_state is not None else self.robot_state
        if state == ROBOT_RUNNING:
            rospy.logwarn("Robot is already RUNNING: skipping the standup segment")
            self.segment_count -= 1
            return True
        rospy.loginfo("Standing up from %s", ROBOT_STATES.get(state, "unknown state"))
        self._publish_result(self.rec.begin("standup", "standup", 0, (0.0, 0.0, 0.0), rospy.get_time()))
        self.planned_s = self.standup_s
        start = rospy.get_time()
        while rospy.get_time() - start < self.standup_s:
            if not self._external():
                self._send()
                return False
            self.state_pub.publish(Int8(ROBOT_RUNNING))
            self._send()
            self._publish_live()
            if self.shc_state == ROBOT_RUNNING:
                rospy.loginfo("Stood up in %.1f s", rospy.get_time() - start)
                return True
            self.rate.sleep()
        if self.shc_state is None:
            # Controller predates /shc/robot_state: the segment is simply the full standup_s window
            rospy.logwarn("No /shc/robot_state (rebuild syropod_highlevel_controller): "
                          "assuming the robot is up after %.1f s", self.standup_s)
            return True
        rospy.logerr("Robot did not reach RUNNING within standup_s = %.1f s (state %s): aborting",
                     self.standup_s, ROBOT_STATES.get(self.shc_state, self.shc_state))
        return False

    def _segment(self, phase, motion, rep, cmd, seconds):
        self._publish_result(self.rec.begin(phase, motion, rep, cmd, rospy.get_time()))
        self.planned_s = seconds
        rospy.loginfo("Segment %d: %s %s rep %d (%.1f s)", len(self.rec.segments), phase, motion, rep, seconds)
        return self._hold(cmd, seconds)

    def run(self):
        try:
            self._wait_for_external()
            self._open_dataset()
            self.status = "running"
            ok = self._standup() if self.standup_s > 0 else True
            if ok:
                ok = self._segment("stand", "stand", 0, (0.0, 0.0, 0.0), self.stand_s)
            if self.rec.imu_total == 0:
                rospy.logwarn("No IMU data on %s: IMU columns will be blank (is the IMU node running?)",
                              self.imu_topic)
            if self.rec.lc_total == 0:
                rospy.logwarn("No load cell data on %s: load cell columns will be blank "
                              "(roslaunch loadcell_nau7802 loadcell.launch, or loadcell:=true)",
                              self.loadcell_topic)
            for rep in range(1, self.reps + 1):
                for move in self.moves:
                    if not ok:
                        break
                    cmd = (float(move.get("vx", 0.0)), float(move.get("vy", 0.0)), float(move.get("wz", 0.0)))
                    ok = self._segment("move", move["name"], rep, cmd, float(move["s"]))
                    if ok and self.pause_s > 0:
                        ok = self._segment("pause", move["name"], rep, (0.0, 0.0, 0.0), self.pause_s)
            self.status = "complete" if ok else "aborted"
        except rospy.ROSInterruptException:
            self.status = "interrupted"
        finally:
            self._finalise()
        if self.status == "complete":
            rospy.loginfo("Done. Press Triangle to return control to the joystick.")
            while not rospy.is_shutdown() and self._external():
                self._send()
                self.rate.sleep()

    # --- live topics ---------------------------------------------------------

    def _status_msg(self, seg, m, planned):
        msg = ExperimentStatus()
        msg.header.stamp = rospy.Time.now()
        msg.exp_id = self.exp_id or 0
        msg.label = self.label
        msg.state = self.status if self.status != "not_started" else "waiting"
        msg.segment_count = self.segment_count
        nan = float("nan")
        if seg is not None:
            msg.segment, msg.phase, msg.motion, msg.rep = seg.index, seg.phase, seg.motion, seg.rep
            msg.duration_s = planned
            msg.cmd_vx, msg.cmd_vy, msg.cmd_wz = seg.cmd
            msg.elapsed_s = m["duration_s"]
            for key in ("effort_mean", "effort_peak", "overload_s", "track_rms", "track_max",
                        "voltage_mean", "temp_max", *IMU_KEYS):
                setattr(msg, key, nan if m[key] is None else m[key])
            msg.effort_peak_joint = m["effort_peak_joint"]
            msg.track_max_joint = m["track_max_joint"]
            if HAS_LOADCELL_FIELDS:  # message rebuilt with the load cell fields
                for key in ("loadcell_mean", "loadcell_std"):
                    setattr(msg, key, nan if m[key] is None else m[key])
        return msg

    def _publish_live(self):
        seg, m, latest = self.rec.snapshot(rospy.get_time())
        if self.status_pub is not None:
            self.status_pub.publish(self._status_msg(seg, m, self.planned_s))
        if latest:
            js = JointState()
            js.header.stamp = rospy.Time.now()
            js.name = list(latest)
            js.position = [float("nan") if e is None else e for e, _ in latest.values()]
            js.effort = [load for _, load in latest.values()]
            self.joints_pub.publish(js)

    def _publish_result(self, seg):
        if seg is None or self.result_pub is None:
            return
        self.result_pub.publish(self._status_msg(seg, segment_metrics(seg), seg.duration))

    # --- dataset -----------------------------------------------------------

    def _open_dataset(self):
        self.exp_id, self.run_dir = next_run_dir(self.exp_dir, self.label)
        self.started = datetime.now().isoformat(timespec="seconds")
        if self.save_timeseries:
            self.rec.open_timeseries(os.path.join(self.run_dir, "timeseries.csv"))
            self.rec.open_imu(os.path.join(self.run_dir, "imu.csv"))
            self.rec.open_loadcell(os.path.join(self.run_dir, "loadcell.csv"))
        if self.config_file and os.path.isfile(self.config_file):
            shutil.copy(self.config_file, os.path.join(self.run_dir, "config.yaml"))
        # Read now, not at shutdown: after Ctrl-C the master may already be gone
        self.params = rospy.get_param("/syropod/parameters", {})
        self.git = git_info(rospkg.RosPack().get_path("cavex"))
        with open(os.path.join(self.run_dir, "params.yaml"), "w") as f:
            yaml.safe_dump({"syropod": rospy.get_param("/syropod", {})}, f, default_flow_style=False)
        rospy.loginfo("Recording to %s", self.run_dir)

    def _on_shutdown(self):
        try:
            self._send()
        except rospy.ROSException:
            pass
        if self.status == "running":
            self.status = "interrupted"
        self._finalise()

    def _finalise(self):
        with self.final_lock:
            if self.finalised or self.run_dir is None:
                return
            self.finalised = True
        last = self.rec.finish(rospy.get_time())
        self.rec.close_timeseries()
        try:
            self._publish_result(last)
            if self.status_pub is not None:
                self.status_pub.publish(self._status_msg(None, None, 0.0))
        except rospy.ROSException:
            pass  # shutting down
        segs = self.rec.segments
        t0 = segs[0].start if segs else 0.0
        write_summary(os.path.join(self.run_dir, "summary.csv"), self.exp_id, self.label, segs, t0)
        write_joints(os.path.join(self.run_dir, "joints.csv"), self.exp_id, self.label, segs)

        git, params = self.git, self.params
        meta = {
            "exp_id": self.exp_id,
            "label": self.label,
            "status": self.status,
            "started": self.started,
            "duration_s": round(sum(s.duration for s in segs), 2),
            "segments": len(segs),
            "config_file": self.config_file,
            "git": git,
            "notes": self.notes,
            "controller": {
                "velocity_input_mode": params.get("velocity_input_mode"),
                "force_cruise_velocity": params.get("force_cruise_velocity"),
                "admittance_control": params.get("admittance_control"),
                "imu_posing": params.get("imu_posing"),
                "body_clearance": params.get("body_clearance"),
            },
            "imu": {"topic": self.imu_topic, "samples": self.rec.imu_total},
            "loadcell": {"topic": self.loadcell_topic, "samples": self.rec.lc_total},
            "movement_set": dict(self.set, name=self.set_name),
            "servo": {k: (round(v, 3) if v is not None else None) for k, v in {
                "voltage_start": self.rec.voltage_first, "voltage_end": self.rec.voltage_last,
                "temp_max_start": self.rec.temp_first, "temp_max_end": self.rec.temp_last,
            }.items()},
            "units": {
                "effort": "servo load, fraction of rated max torque (1.0 = 100%)",
                "effort_int": "integral of |effort| over the segment (fraction*s)",
                "track_err": "actual - desired joint position (rad)",
                "overload_s": "time with |effort| >= %.2f (s)" % OVERLOAD,
                "roll_pitch": "deg (mean = posture, std = sway)",
                "yaw_rate_mean": "rad/s, measured, compare with cmd_wz",
                "rock_rms": "rad/s, roll+pitch angular rate RMS",
                "vib_rms": "m/s^2, linear acceleration RMS with gravity removed",
                "loadcell": "NAU7802 raw signed 24-bit ADC counts (gain 128), not tared or scaled",
            },
        }
        with open(os.path.join(self.run_dir, "meta.yaml"), "w") as f:
            yaml.safe_dump(meta, f, default_flow_style=False, sort_keys=False)

        append_index(self.exp_dir, {
            "exp_id": self.exp_id, "folder": os.path.basename(self.run_dir), "label": self.label,
            "started": self.started, "status": self.status, "config": self.config_file,
            "movement_set": self.set_name, "segments": len(segs),
            "git_commit": git["commit"], "git_dirty": git["dirty"], "notes": self.notes,
        })
        os.sync()  # the Jetson loses power without warning: get the dataset onto disk now
        rospy.loginfo("Experiment %d %s: %s", self.exp_id, self.status, self.run_dir)


if __name__ == "__main__":
    rospy.init_node("experiment_runner")
    ExperimentRunner().run()
