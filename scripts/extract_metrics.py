#!/usr/bin/env python3
"""Offline metrics extraction for the semantic-amr-ros2-humble FYP experiments.

Standard-library only (plain Python 3.8+, no ROS 2 needed). Reads ROS 2 Humble
rosbag2 SQLite3 bags (a bag directory containing ``*.db3`` or a single ``.db3``)
with a hand-written CDR1 decoder (little and big endian), plus CSV logs for the
embedded profiling experiment.

Experiments (``--experiment``):
  sim_to_real       (A) success rate, path length, goal latency, final map pose,
                    SLAM map correction, odometry drift vs ``/ground_truth/odom``.
  fault_ablation    (B) fault window from manifest or from
                    ``/bot_1/fault_monitor/status`` JSON: recovery time, stopped
                    during fault, fault events, bag triggers.
  embedded_profile  (C) latency/RTT, ESP32 CPU, free heap, RSSI, laptop CPU,
                    laptop RSS from CSV logs -> count/mean/median/p95/p99/max.

Outputs in ``--out-dir`` (default ``metrics_output``): ``per_run.csv``,
``summary.csv``, ``summary.md`` (the Markdown summary is also printed).

Bag topics recognised (namespaced /bot_1 or relative names):
  /bot_1/odom                  nav_msgs/msg/Odometry
  /ground_truth/odom           nav_msgs/msg/Odometry (optional)
  /bot_1/tf                    tf2_msgs/msg/TFMessage (map -> odom transforms)
  /bot_1/plan                  nav_msgs/msg/Path (last pose = goal fallback)
  /bot_1/fault_monitor/status  std_msgs/msg/String (JSON from fault_monitor)

MCAP bags are not decoded: convert first with
  ros2 bag convert -i <bag.mcap> -o <converted>   (choose sqlite3 output)

Example:
  python3 scripts/extract_metrics.py --experiment sim_to_real \\
      --manifest runs.csv --out-dir metrics_output/sim_to_real

Manifest CSV columns (header required):
  run_id, config, path [, goal_x, goal_y, fault_start, fault_end]
Relative ``path`` values resolve against the manifest directory. Manifest values
win over CLI defaults (``--goal-x/--goal-y/--fault-start/--fault-end`` fill gaps).
For ``embedded_profile`` the manifest ``path`` points to a profiling CSV.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import re
import sqlite3
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

EXPERIMENTS = ('sim_to_real', 'fault_ablation', 'embedded_profile')

TOPIC_ODOM = ('/bot_1/odom', 'odom', '/odom')
TOPIC_GT = ('/ground_truth/odom', '/bot_1/ground_truth/odom', 'ground_truth/odom')
TOPIC_TF = ('/bot_1/tf', '/tf')
TOPIC_STATUS = ('/bot_1/fault_monitor/status', 'fault_monitor/status')
TOPIC_PLAN = ('/bot_1/plan', '/plan')

TYPE_ODOM = 'nav_msgs/msg/Odometry'
TYPE_TF = 'tf2_msgs/msg/TFMessage'
TYPE_STATUS = 'std_msgs/msg/String'
TYPE_PLAN = 'nav_msgs/msg/Path'

TF_MATCH_TOL_SEC = 2.0      # max |t_tf - t_odom| when composing map -> odom -> base
GT_MATCH_TOL_SEC = 0.25     # max |t_odom - t_gt| when computing odometry drift
STOP_LINEAR_EPS = 0.02      # m/s   below this the robot counts as stopped
STOP_ANGULAR_EPS = 0.05     # rad/s below this the robot counts as stopped
STOP_FRACTION_THRESHOLD = 0.8


# =====================================================================================
# 1. Errors and small data holders
# =====================================================================================

class BagError(Exception):
    """Bag cannot be opened or is malformed."""


class McapError(BagError):
    """Bag is in MCAP format (unsupported by this stdlib reader)."""


class CdrError(Exception):
    """CDR payload cannot be decoded."""


@dataclass
class RunSpec:
    run_id: str
    config: str
    path: str
    goal_x: Optional[float] = None
    goal_y: Optional[float] = None
    goal_source: str = 'none'      # 'manifest' | 'cli' | 'plan' | 'none'
    fault_start: Optional[float] = None
    fault_end: Optional[float] = None
    fault_source: str = 'auto'     # 'manifest' | 'cli' | 'auto'


# =====================================================================================
# 2. Minimal CDR1 decoder (ROS 2 Humble rmw_fastrtps / rmw_cyclonedds wire format)
# =====================================================================================

class CdrReader:
    """Sequential CDR1 reader.

    The 4-byte encapsulation header (representation identifier + options) is
    skipped and all alignment is computed relative to the first payload byte
    (offset 4), as required by the CDR specification.
    """

    def __init__(self, data: bytes) -> None:
        if len(data) < 4:
            raise CdrError('message shorter than the 4-byte CDR encapsulation header')
        rep_id = (data[0] << 8) | data[1]
        if data[0] != 0x00:
            raise CdrError('unsupported CDR representation identifier 0x%04x' % rep_id)
        self.endian = '<' if (data[1] & 0x01) else '>'
        self.data = data
        self.pos = 4
        self.origin = 4

    def _align(self, size: int) -> None:
        pad = (-(self.pos - self.origin)) % size
        self.pos += pad

    def _unpack(self, fmt: str, size: int) -> Any:
        self._align(size)
        end = self.pos + size
        if end > len(self.data):
            raise CdrError('truncated CDR payload at byte %d (need %d)' % (self.pos, size))
        value = struct.unpack_from(self.endian + fmt, self.data, self.pos)[0]
        self.pos = end
        return value

    def int32(self) -> int:
        return int(self._unpack('i', 4))

    def uint32(self) -> int:
        return int(self._unpack('I', 4))

    def float64(self) -> float:
        return float(self._unpack('d', 8))

    def string(self) -> str:
        length = self.uint32()
        if length == 0:
            return ''
        if length > len(self.data) - self.pos:
            raise CdrError('truncated CDR string (length %d)' % length)
        raw = self.data[self.pos:self.pos + length]
        self.pos += length
        if raw.endswith(b'\x00'):
            raw = raw[:-1]
        return raw.decode('utf-8', errors='replace')

    def header(self) -> Tuple[str, float]:
        sec = self.int32()
        nanosec = self.uint32()
        frame_id = self.string()
        return frame_id, sec + nanosec * 1e-9


def decode_string(data: bytes) -> str:
    return CdrReader(data).string()


def decode_odometry(data: bytes) -> Dict[str, Any]:
    r = CdrReader(data)
    _frame, _stamp = r.header()
    child_frame = r.string()
    x, y, z = r.float64(), r.float64(), r.float64()
    qx, qy, qz, qw = r.float64(), r.float64(), r.float64(), r.float64()
    for _ in range(36):                      # pose covariance
        r.float64()
    vx, vy, vz = r.float64(), r.float64(), r.float64()
    wx, wy, wz = r.float64(), r.float64(), r.float64()
    return {
        'child_frame_id': child_frame,
        'x': x, 'y': y, 'z': z,
        'qx': qx, 'qy': qy, 'qz': qz, 'qw': qw,
        'yaw': quat_to_yaw(qx, qy, qz, qw),
        'vx': vx, 'vy': vy, 'vz': vz,
        'wz': wz,
    }


def decode_tf_message(data: bytes) -> List[Dict[str, Any]]:
    r = CdrReader(data)
    count = r.uint32()
    if count > 10000:
        raise CdrError('implausible TFMessage transform count %d' % count)
    transforms: List[Dict[str, Any]] = []
    for _ in range(count):
        frame_id, stamp = r.header()
        child_frame_id = r.string()
        tx, ty, tz = r.float64(), r.float64(), r.float64()
        qx, qy, qz, qw = r.float64(), r.float64(), r.float64(), r.float64()
        transforms.append({
            'frame_id': frame_id.strip('/'),
            'child_frame_id': child_frame_id.strip('/'),
            'stamp': stamp,
            'tx': tx, 'ty': ty, 'tz': tz,
            'yaw': quat_to_yaw(qx, qy, qz, qw),
        })
    return transforms


def decode_path(data: bytes) -> Dict[str, Any]:
    r = CdrReader(data)
    frame_id, _stamp = r.header()
    count = r.uint32()
    if count > 100000:
        raise CdrError('implausible Path pose count %d' % count)
    poses: List[Tuple[float, float]] = []
    for _ in range(count):
        _pframe, _pstamp = r.header()
        px, py, _pz = r.float64(), r.float64(), r.float64()
        r.float64(), r.float64(), r.float64(), r.float64()  # orientation (ignored)
        poses.append((px, py))
    return {'frame_id': frame_id.strip('/'), 'poses': poses}


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


# =====================================================================================
# 3. rosbag2 SQLite3 reader
# =====================================================================================

def _sqlite_files(path: Path) -> List[Path]:
    if path.is_file():
        suffix = path.suffix.lower()
        if suffix == '.db3':
            return [path]
        if suffix == '.mcap':
            raise McapError(
                "MCAP bag '%s' is not supported by this stdlib reader; convert it first: "
                'ros2 bag convert -i <bag.mcap> -o <converted_bag> (sqlite3 output)' % path)
        raise BagError("not a .db3 file or bag directory: '%s'" % path)
    if path.is_dir():
        db_files = sorted(path.glob('*.db3'))
        if db_files:
            return db_files
        if any(path.glob('*.mcap')):
            raise McapError(
                "bag '%s' uses MCAP storage, which is not supported by this stdlib reader; "
                'convert it first: ros2 bag convert -i <bag> -o <converted_bag> '
                '(sqlite3 output)' % path)
        raise BagError("no .db3 or .mcap files found in '%s'" % path)
    raise BagError("bag path does not exist: '%s'" % path)


def _read_sqlite_file(db_path: Path) -> Tuple[Dict[int, Tuple[str, str]],
                                              List[Tuple[int, int, bytes]]]:
    uri = db_path.resolve().as_uri() + '?mode=ro'
    try:
        conn = sqlite3.connect(uri, uri=True)
    except sqlite3.Error as exc:
        raise BagError("cannot open '%s': %s" % (db_path, exc))
    try:
        tables = {row[0] for row in conn.execute(
            "SELECT name FROM sqlite_master WHERE type='table'")}
        if 'topics' not in tables or 'messages' not in tables:
            raise BagError("'%s' is not a rosbag2 SQLite3 database "
                           "(missing topics/messages tables)" % db_path)
        topic_cols = {row[1] for row in conn.execute('PRAGMA table_info(topics)')}
        msg_cols = {row[1] for row in conn.execute('PRAGMA table_info(messages)')}
        if not {'id', 'name', 'type'}.issubset(topic_cols):
            raise BagError("'%s': unexpected topics table columns %s" % (db_path, sorted(topic_cols)))
        if not {'topic_id', 'timestamp', 'data'}.issubset(msg_cols):
            raise BagError("'%s': unexpected messages table columns %s" % (db_path, sorted(msg_cols)))
        topics = {int(i): (str(n), str(t)) for i, n, t in
                  conn.execute('SELECT id, name, type FROM topics')}
        order = ' ORDER BY timestamp ASC, id ASC' if 'id' in msg_cols else ' ORDER BY timestamp ASC'
        rows = conn.execute('SELECT topic_id, timestamp, data FROM messages' + order).fetchall()
        return topics, [(int(tid), int(ts), bytes(blob) if blob is not None else b'')
                        for tid, ts, blob in rows if tid is not None and ts is not None]
    except sqlite3.Error as exc:
        raise BagError("cannot read '%s': %s" % (db_path, exc))
    finally:
        conn.close()


def load_bag_messages(path: Path) -> Tuple[List[Tuple[int, str, str, bytes]], Dict[str, str]]:
    """Return (messages, topic_types).

    messages : list of (timestamp_ns, topic_name, topic_type, raw_blob), sorted by time.
    topic_types : {topic_name: type} for every topic found in the bag(s).
    """
    all_messages: List[Tuple[int, str, str, bytes]] = []
    topic_types: Dict[str, str] = {}
    for db_file in _sqlite_files(path):
        topics, rows = _read_sqlite_file(db_file)
        for name, typ in topics.values():
            topic_types[name] = typ
        for tid, ts, blob in rows:
            info = topics.get(tid)
            if info is None:
                continue
            all_messages.append((ts, info[0], info[1], blob))
    all_messages.sort(key=lambda item: item[0])
    return all_messages, topic_types


def pick_topic(topic_types: Dict[str, str], candidates: Sequence[str],
               expected_type: str) -> Optional[str]:
    normalized = {name.lstrip('/'): (name, typ) for name, typ in topic_types.items()}
    for candidate in candidates:
        entry = normalized.get(candidate.lstrip('/'))
        if entry is not None and entry[1] == expected_type:
            return entry[0]
    return None


# =====================================================================================
# 4. Geometry / statistics helpers
# =====================================================================================

def add_note(notes: List[str], message: str) -> None:
    if message not in notes:
        notes.append(message)


def polyline_length(points: Sequence[Tuple[float, float]]) -> float:
    total = 0.0
    for i in range(1, len(points)):
        total += math.hypot(points[i][0] - points[i - 1][0],
                            points[i][1] - points[i - 1][1])
    return total


def _nearest_index(times: Sequence[float], t: float) -> Optional[int]:
    if not times:
        return None
    idx = bisect.bisect_left(times, t)
    best = None
    for cand in (idx - 1, idx):
        if 0 <= cand < len(times):
            if best is None or abs(times[cand] - t) < abs(times[best] - t):
                best = cand
    return best


def lookup_tf(tf: Sequence[Dict[str, Any]], times: Sequence[float], t: float,
              tolerance: float) -> Optional[Dict[str, Any]]:
    idx = _nearest_index(times, t)
    if idx is None or abs(times[idx] - t) > tolerance:
        return None
    return tf[idx]


def map_frame_trajectory(odom: Sequence[Dict[str, Any]],
                         tf_map_odom: Sequence[Dict[str, Any]],
                         tolerance: float = TF_MATCH_TOL_SEC
                         ) -> Tuple[List[Dict[str, Any]], bool]:
    """Compose each odom pose with the nearest map->odom TF.

    Returns (samples, tf_used). Samples are dicts {t, x, y, yaw} in the map
    frame. If no map->odom transform exists at all, the raw odom poses are
    returned with tf_used=False (map is then approximated by odom).
    """
    if not tf_map_odom:
        return [{'t': o['t'], 'x': o['x'], 'y': o['y'], 'yaw': o['yaw']} for o in odom], False
    times = [s['t'] for s in tf_map_odom]
    samples: List[Dict[str, Any]] = []
    for o in odom:
        tf = lookup_tf(tf_map_odom, times, o['t'], tolerance)
        if tf is None:
            continue
        c = math.cos(tf['yaw'])
        s = math.sin(tf['yaw'])
        samples.append({
            't': o['t'],
            'x': tf['tx'] + c * o['x'] - s * o['y'],
            'y': tf['ty'] + s * o['x'] + c * o['y'],
            'yaw': wrap_angle(o['yaw'] + tf['yaw']),
        })
    return samples, True


def compute_gt_drift(odom: Sequence[Dict[str, Any]],
                     gt_odom: Sequence[Dict[str, Any]],
                     tolerance: float = GT_MATCH_TOL_SEC
                     ) -> Tuple[Optional[float], Optional[float], int]:
    """Compare /bot_1/odom against /ground_truth/odom (both world-aligned)."""
    if not odom or not gt_odom:
        return None, None, 0
    times = [g['t'] for g in gt_odom]
    errors: List[float] = []
    for o in odom:
        idx = _nearest_index(times, o['t'])
        if idx is None or abs(times[idx] - o['t']) > tolerance:
            continue
        g = gt_odom[idx]
        errors.append(math.hypot(o['x'] - g['x'], o['y'] - g['y']))
    if not errors:
        return None, None, 0
    rms = math.sqrt(sum(e * e for e in errors) / len(errors))
    return rms, errors[-1], len(errors)


def percentile(sorted_values: Sequence[float], p: float) -> Optional[float]:
    n = len(sorted_values)
    if n == 0:
        return None
    if n == 1:
        return float(sorted_values[0])
    rank = (n - 1) * p
    lo = int(math.floor(rank))
    hi = int(math.ceil(rank))
    if lo == hi:
        return float(sorted_values[lo])
    frac = rank - lo
    return float(sorted_values[lo] + (sorted_values[hi] - sorted_values[lo]) * frac)


def describe(values: Sequence[float]) -> Dict[str, Any]:
    vals = sorted(float(v) for v in values if v is not None and math.isfinite(float(v)))
    n = len(vals)
    if n == 0:
        return {'count': 0, 'mean': None, 'median': None, 'p95': None,
                'p99': None, 'max': None, 'min': None}
    return {
        'count': n,
        'mean': sum(vals) / n,
        'median': percentile(vals, 0.50),
        'p95': percentile(vals, 0.95),
        'p99': percentile(vals, 0.99),
        'max': vals[-1],
        'min': vals[0],
    }


def mean_or_none(values: Sequence[float]) -> Optional[float]:
    vals = [float(v) for v in values if v is not None]
    return sum(vals) / len(vals) if vals else None


def median_or_none(values: Sequence[float]) -> Optional[float]:
    vals = sorted(float(v) for v in values if v is not None)
    return percentile(vals, 0.50) if vals else None


def loads_json_status(text: str) -> Optional[Dict[str, Any]]:
    try:
        obj = json.loads(text)
    except (ValueError, TypeError):
        return None
    return obj if isinstance(obj, dict) else None


# =====================================================================================
# 5. Bag content extraction
# =====================================================================================

def analyze_bag(spec: RunSpec) -> Dict[str, Any]:
    """Read one bag and decode the topics needed by experiments A and B."""
    out: Dict[str, Any] = {
        'notes': [], 'odom': [], 'gt_odom': [], 'tf_map_odom': [],
        'status': [], 'last_plan': None,
        't_odom': None, 't_gt': None, 't_tf': None, 't_status': None, 't_plan': None,
        't0': None, 't1': None, 'span': 0.0,
    }
    notes: List[str] = out['notes']

    try:
        messages, topic_types = load_bag_messages(Path(spec.path))
    except BagError as exc:
        out['error'] = str(exc)
        return out
    if not messages:
        out['error'] = "bag contains no messages: '%s'" % spec.path
        return out

    t_odom = pick_topic(topic_types, TOPIC_ODOM, TYPE_ODOM)
    t_gt = pick_topic(topic_types, TOPIC_GT, TYPE_ODOM)
    t_tf = pick_topic(topic_types, TOPIC_TF, TYPE_TF)
    t_status = pick_topic(topic_types, TOPIC_STATUS, TYPE_STATUS)
    t_plan = pick_topic(topic_types, TOPIC_PLAN, TYPE_PLAN)
    out.update(t_odom=t_odom, t_gt=t_gt, t_tf=t_tf, t_status=t_status, t_plan=t_plan)

    if t_odom is None:
        add_note(notes, 'missing topic /bot_1/odom (nav_msgs/msg/Odometry)')

    relevant = {t for t in (t_odom, t_gt, t_tf, t_status, t_plan) if t is not None}
    if not relevant:
        out['error'] = ("none of the expected topics were found in '%s'; looked for %s"
                        % (spec.path, ' '.join(TOPIC_ODOM[:1] + TOPIC_GT[:1] + TOPIC_TF[:1]
                                               + TOPIC_STATUS[:1] + TOPIC_PLAN[:1])))
        return out

    selected = [m for m in messages if m[1] in relevant]
    t0 = selected[0][0]
    t1 = selected[-1][0]
    out['t0'] = t0
    out['t1'] = t1
    out['span'] = max(0.0, (t1 - t0) * 1e-9)

    decode_errors: Dict[str, int] = {}
    bad_status = 0
    last_plan_blob: Optional[bytes] = None

    for ts, name, _typ, blob in selected:
        rel = (ts - t0) * 1e-9
        try:
            if name == t_odom:
                sample = decode_odometry(blob)
                sample['t'] = rel
                out['odom'].append(sample)
            elif name == t_gt:
                sample = decode_odometry(blob)
                out['gt_odom'].append({'t': rel, 'x': sample['x'], 'y': sample['y'],
                                       'yaw': sample['yaw']})
            elif name == t_tf:
                for tr in decode_tf_message(blob):
                    if tr['frame_id'] == 'map' and tr['child_frame_id'] == 'odom':
                        out['tf_map_odom'].append({
                            't': rel, 'tx': tr['tx'], 'ty': tr['ty'], 'yaw': tr['yaw']})
            elif name == t_status:
                text = decode_string(blob)
                obj = loads_json_status(text)
                if obj is None:
                    bad_status += 1
                    continue
                state = str(obj.get('state', '')).lower()
                faults = obj.get('faults', [])
                if not isinstance(faults, list):
                    faults = []
                out['status'].append((rel, state, tuple(str(f) for f in faults),
                                      bool(obj.get('bag_triggered', False))))
            elif name == t_plan:
                last_plan_blob = blob
        except CdrError:
            decode_errors[name] = decode_errors.get(name, 0) + 1

    if t_plan is not None and last_plan_blob is not None:
        try:
            out['last_plan'] = decode_path(last_plan_blob)
        except CdrError:
            decode_errors[t_plan] = decode_errors.get(t_plan, 0) + 1

    for name, count in sorted(decode_errors.items()):
        add_note(notes, 'CDR decode failures on %s: %d message(s) skipped' % (name, count))
    if bad_status:
        add_note(notes, 'fault_monitor/status messages without valid JSON: %d' % bad_status)
    if t_odom is not None and not out['odom']:
        add_note(notes, 'no decodable /bot_1/odom messages')
    return out


# =====================================================================================
# 6. Formatting helpers shared by all experiments
# =====================================================================================

def fmt_num(value: Any, digits: int = 3) -> str:
    if value is None or isinstance(value, bool):
        return 'n/a'
    if isinstance(value, (int, float)):
        if not math.isfinite(float(value)):
            return 'n/a'
        return ('%.' + str(digits) + 'f') % float(value)
    return str(value)


def fmt_pct(value: Optional[float]) -> str:
    if value is None:
        return 'n/a'
    return '%.1f%%' % (100.0 * value)


def numeric_values(rows: Sequence[Dict[str, Any]], key: str) -> List[float]:
    out: List[float] = []
    for row in rows:
        v = row.get(key)
        if isinstance(v, bool) or v is None:
            continue
        if isinstance(v, (int, float)) and math.isfinite(float(v)):
            out.append(float(v))
    return out


def population_std(values: Sequence[float]) -> Optional[float]:
    if not values:
        return None
    m = sum(values) / len(values)
    return math.sqrt(sum((v - m) ** 2 for v in values) / len(values))


# =====================================================================================
# 7. Experiment A: Sim-to-Real parity benchmark
# =====================================================================================

COLUMNS_A = [
    'run_id', 'config', 'bag_path', 'status', 'duration_sec', 'path_length_m',
    'success', 'goal_latency_sec', 'goal_x', 'goal_y', 'goal_source',
    'final_map_x', 'final_map_y', 'final_map_yaw_deg', 'final_odom_x', 'final_odom_y',
    'final_distance_to_goal_m', 'odom_drift_map_correction_m', 'odom_drift_rms_m',
    'odom_drift_final_m', 'gt_available', 'map_tf_available', 'n_odom_msgs',
    'n_gt_msgs', 'n_tf_msgs', 'n_status_msgs', 'notes',
]

SUMMARY_A_COLUMNS = [
    'config', 'runs', 'valid_runs', 'success_rate', 'path_length_mean_m',
    'path_length_median_m', 'path_length_std_m', 'goal_latency_mean_sec',
    'goal_latency_median_sec', 'odom_drift_rms_mean_m', 'odom_drift_final_mean_m',
    'map_correction_mean_m',
]


def analyze_sim_to_real(spec: RunSpec, args: argparse.Namespace) -> Dict[str, Any]:
    row: Dict[str, Any] = {col: None for col in COLUMNS_A}
    row.update(run_id=spec.run_id, config=spec.config, bag_path=spec.path,
               status='ok', notes='', gt_available=False, map_tf_available=False)

    data = analyze_bag(spec)
    if 'error' in data:
        row['status'] = 'error'
        row['notes'] = 'ERROR: ' + data['error']
        return row

    notes: List[str] = list(data['notes'])
    odom: List[Dict[str, Any]] = data['odom']
    row['duration_sec'] = data['span']
    row['n_odom_msgs'] = len(odom)
    row['n_gt_msgs'] = len(data['gt_odom'])
    row['n_tf_msgs'] = len(data['tf_map_odom'])
    row['n_status_msgs'] = len(data['status'])

    if not odom:
        add_note(notes, 'no odometry samples; metrics cannot be computed')
        row['status'] = 'error'
        row['notes'] = '; '.join(notes)
        return row

    # ---- path length (odometry frame) ------------------------------------------------
    row['path_length_m'] = polyline_length([(o['x'], o['y']) for o in odom])

    # ---- map-frame trajectory and final pose ----------------------------------------
    map_samples, tf_used = map_frame_trajectory(odom, data['tf_map_odom'])
    if data['t_tf'] is None:
        add_note(notes, 'no /bot_1/tf topic: map-frame poses fall back to odom')
    elif not data['tf_map_odom']:
        add_note(notes, 'no map->odom transform on /bot_1/tf: using odom as map frame')
    elif not map_samples:
        add_note(notes, 'map->odom TF messages do not overlap odom timestamps: using odom')
    if not map_samples:
        map_samples = [{'t': o['t'], 'x': o['x'], 'y': o['y'], 'yaw': o['yaw']} for o in odom]
        tf_used = False
    row['map_tf_available'] = bool(tf_used and map_samples)

    final_odom = odom[-1]
    final_map = map_samples[-1]
    row['final_odom_x'] = final_odom['x']
    row['final_odom_y'] = final_odom['y']
    row['final_map_x'] = final_map['x']
    row['final_map_y'] = final_map['y']
    row['final_map_yaw_deg'] = math.degrees(final_map['yaw'])
    if row['map_tf_available']:
        row['odom_drift_map_correction_m'] = math.hypot(
            final_map['x'] - final_odom['x'], final_map['y'] - final_odom['y'])

    # ---- odometry drift against ground truth (optional topic) -----------------------
    if data['t_gt'] is None:
        add_note(notes, 'no /ground_truth/odom topic: odometry drift metrics unavailable')
    elif not data['gt_odom']:
        add_note(notes, 'no decodable ground-truth odometry messages')
    else:
        rms, final_err, matched = compute_gt_drift(odom, data['gt_odom'])
        if matched == 0:
            add_note(notes, 'ground-truth odometry does not overlap /bot_1/odom timestamps')
        else:
            row['gt_available'] = True
            row['odom_drift_rms_m'] = rms
            row['odom_drift_final_m'] = final_err
            if matched < len(odom) // 2:
                add_note(notes, 'ground-truth matched only %d of %d odom samples'
                         % (matched, len(odom)))

    # ---- goal and success -----------------------------------------------------------
    goal: Optional[Tuple[float, float]] = None
    goal_source = 'none'
    if spec.goal_x is not None and spec.goal_y is not None:
        goal = (spec.goal_x, spec.goal_y)
        goal_source = spec.goal_source if spec.goal_source in ('manifest', 'cli') else 'manifest'
    elif data['last_plan'] is not None and data['last_plan']['poses']:
        goal = data['last_plan']['poses'][-1]
        goal_source = 'last_plan'
    row['goal_source'] = goal_source

    if goal is None:
        add_note(notes, 'goal unknown (no manifest goal_x/goal_y and no /bot_1/plan): '
                        'success not evaluated')
    else:
        gx, gy = goal
        row['goal_x'] = gx
        row['goal_y'] = gy
        tol = float(args.goal_tolerance)
        hit_t: Optional[float] = None
        for sample in map_samples:
            if math.hypot(sample['x'] - gx, sample['y'] - gy) <= tol:
                hit_t = sample['t']
                break
        row['success'] = hit_t is not None
        row['goal_latency_sec'] = hit_t
        row['final_distance_to_goal_m'] = math.hypot(final_map['x'] - gx, final_map['y'] - gy)

    if notes:
        row['status'] = 'warning'
    row['notes'] = '; '.join(notes)
    return row


def summarize_a(rows: Sequence[Dict[str, Any]]) -> Tuple[List[Dict[str, Any]],
                                                         List[List[str]]]:
    summary_rows: List[Dict[str, Any]] = []
    md_rows: List[List[str]] = []
    configs: List[str] = []
    for r in rows:
        if r['config'] not in configs:
            configs.append(r['config'])
    for cfg in configs:
        sub = [r for r in rows if r['config'] == cfg]
        ok = [r for r in sub if r['status'] != 'error']
        evaluated = [r for r in ok if isinstance(r.get('success'), bool)]
        success_rate = (sum(1 for r in evaluated if r['success']) / len(evaluated)
                        if evaluated else None)
        path_vals = numeric_values(ok, 'path_length_m')
        latency_vals = numeric_values(ok, 'goal_latency_sec')
        row = {
            'config': cfg,
            'runs': len(sub),
            'valid_runs': len(ok),
            'success_rate': success_rate,
            'path_length_mean_m': mean_or_none(path_vals),
            'path_length_median_m': median_or_none(path_vals),
            'path_length_std_m': population_std(path_vals),
            'goal_latency_mean_sec': mean_or_none(latency_vals),
            'goal_latency_median_sec': median_or_none(latency_vals),
            'odom_drift_rms_mean_m': mean_or_none(numeric_values(ok, 'odom_drift_rms_m')),
            'odom_drift_final_mean_m': mean_or_none(numeric_values(ok, 'odom_drift_final_m')),
            'map_correction_mean_m': mean_or_none(
                numeric_values(ok, 'odom_drift_map_correction_m')),
        }
        summary_rows.append(row)

        path_pm = 'n/a'
        if row['path_length_mean_m'] is not None:
            path_pm = '%.2f +/- %.2f' % (row['path_length_mean_m'],
                                          row['path_length_std_m'] or 0.0)
        md_rows.append([
            cfg,
            '%d/%d' % (len(ok), len(sub)),
            fmt_pct(success_rate),
            path_pm,
            fmt_num(row['goal_latency_mean_sec'], 2),
            fmt_num(row['odom_drift_rms_mean_m'], 3),
            fmt_num(row['map_correction_mean_m'], 3),
        ])
    return summary_rows, md_rows


# =====================================================================================
# 8. Experiment B: fault-recovery ablation
# =====================================================================================

COLUMNS_B = [
    'run_id', 'config', 'bag_path', 'status', 'duration_sec', 'fault_source',
    'fault_start_sec', 'fault_end_sec', 'recovered', 'recovery_time_sec', 'fault_events',
    'bag_triggers', 'faults_observed', 'mean_speed_during_fault_mps', 'stopped_fraction',
    'stopped_during_fault', 'distance_before_fault_m', 'distance_after_fault_m',
    'n_odom_msgs', 'n_status_msgs', 'notes',
]

SUMMARY_B_COLUMNS = [
    'config', 'runs', 'valid_runs', 'recovered_rate', 'recovery_time_mean_sec',
    'recovery_time_median_sec', 'stopped_during_fault_rate', 'total_fault_events',
    'total_bag_triggers', 'mean_stopped_fraction',
]


def analyze_fault_ablation(spec: RunSpec, args: argparse.Namespace) -> Dict[str, Any]:
    row: Dict[str, Any] = {col: None for col in COLUMNS_B}
    row.update(run_id=spec.run_id, config=spec.config, bag_path=spec.path,
               status='ok', notes='')

    data = analyze_bag(spec)
    if 'error' in data:
        row['status'] = 'error'
        row['notes'] = 'ERROR: ' + data['error']
        return row

    notes: List[str] = list(data['notes'])
    odom: List[Dict[str, Any]] = data['odom']
    status_msgs: List[Tuple[float, str, Tuple[str, ...], bool]] = data['status']
    row['duration_sec'] = data['span']
    row['n_odom_msgs'] = len(odom)
    row['n_status_msgs'] = len(status_msgs)
    if not odom and not status_msgs:
        add_note(notes, 'neither odometry nor fault_monitor/status messages are usable')
        row['status'] = 'error'
        row['notes'] = '; '.join(notes)
        return row
    if not odom:
        add_note(notes, 'no odometry samples: robot motion during fault not evaluated')
    if data['t_status'] is None:
        add_note(notes, 'no /bot_1/fault_monitor/status topic in bag')

    # ---- fault events / bag triggers from fault_monitor status ----------------------
    fault_events = 0
    bag_triggers = 0
    faults_seen = set()
    first_fault_t: Optional[float] = None
    prev_state = ''
    for t, state, faults, bag_triggered in status_msgs:
        if state == 'fault':
            if prev_state != 'fault':
                fault_events += 1
                if first_fault_t is None:
                    first_fault_t = t
            for item in faults:
                faults_seen.add(item)
            if bag_triggered:
                bag_triggers += 1
        prev_state = state
    recovered_t: Optional[float] = None
    if first_fault_t is not None:
        for t, state, _faults, _trig in status_msgs:
            if t > first_fault_t + 1e-9 and state in ('recovered', 'ok'):
                recovered_t = t
                break
    row['fault_events'] = fault_events
    row['bag_triggers'] = bag_triggers
    row['faults_observed'] = ';'.join(sorted(faults_seen))

    # ---- fault window: manifest/CLI explicit window > fault_monitor status ----------
    fstart: Optional[float] = None
    fend: Optional[float] = None
    source = 'missing'
    recovered: Optional[bool] = None
    recovery_time: Optional[float] = None
    has_start = spec.fault_start is not None
    has_end = spec.fault_end is not None
    if has_start and has_end:
        if spec.fault_end < spec.fault_start:
            add_note(notes, 'ignored explicit fault window: fault_end < fault_start')
        else:
            fstart, fend = float(spec.fault_start), float(spec.fault_end)
            source = spec.fault_source if spec.fault_source in ('manifest', 'cli') else 'manifest'
            recovered = True
            recovery_time = fend - fstart
    elif has_start or has_end:
        add_note(notes, 'ignored explicit fault window: both fault_start and fault_end required')

    if fstart is None:
        if first_fault_t is not None:
            source = 'fault_monitor_status'
            fstart = first_fault_t
            if recovered_t is not None:
                fend = recovered_t
                recovered = True
                recovery_time = recovered_t - first_fault_t
            else:
                last_t = odom[-1]['t'] if odom else data['span']
                fend = last_t
                recovered = False
                recovery_time = None
                add_note(notes, 'fault_monitor reported FAULT but no later recovered/ok state')
        else:
            add_note(notes, 'no fault window: fault_monitor status has no fault state and no '
                            'fault_start/fault_end was supplied')

    row['fault_source'] = source
    row['fault_start_sec'] = fstart
    row['fault_end_sec'] = fend
    row['recovered'] = recovered
    row['recovery_time_sec'] = recovery_time

    # ---- behaviour during / around the fault window ---------------------------------
    if fstart is not None and fend is not None:
        window = [o for o in odom if fstart - 1e-9 <= o['t'] <= fend + 1e-9]
        before_pts = [(o['x'], o['y']) for o in odom if o['t'] <= fstart + 1e-9]
        after_pts = [(o['x'], o['y']) for o in odom if o['t'] >= fend - 1e-9]
        row['distance_before_fault_m'] = polyline_length(before_pts) if len(before_pts) >= 2 else 0.0
        row['distance_after_fault_m'] = polyline_length(after_pts) if len(after_pts) >= 2 else 0.0
        if window:
            stopped = [1.0 if (abs(o['vx']) <= STOP_LINEAR_EPS and
                               abs(o['wz']) <= STOP_ANGULAR_EPS) else 0.0 for o in window]
            fraction = sum(stopped) / len(stopped)
            row['stopped_fraction'] = fraction
            row['stopped_during_fault'] = fraction >= STOP_FRACTION_THRESHOLD
            row['mean_speed_during_fault_mps'] = mean_or_none([abs(o['vx']) for o in window])
        elif odom:
            add_note(notes, 'no odometry samples inside the fault window')
    row['fault_start_sec'] = fstart
    row['fault_end_sec'] = fend

    if notes:
        row['status'] = 'warning'
    row['notes'] = '; '.join(notes)
    return row


def summarize_b(rows: Sequence[Dict[str, Any]]) -> Tuple[List[Dict[str, Any]],
                                                         List[List[str]]]:
    summary_rows: List[Dict[str, Any]] = []
    md_rows: List[List[str]] = []
    configs: List[str] = []
    for r in rows:
        if r['config'] not in configs:
            configs.append(r['config'])
    for cfg in configs:
        sub = [r for r in rows if r['config'] == cfg]
        ok = [r for r in sub if r['status'] != 'error']
        rec_eval = [r for r in ok if isinstance(r.get('recovered'), bool)]
        recovered_rate = (sum(1 for r in rec_eval if r['recovered']) / len(rec_eval)
                          if rec_eval else None)
        stopped_eval = [r for r in ok if isinstance(r.get('stopped_during_fault'), bool)]
        stopped_rate = (sum(1 for r in stopped_eval if r['stopped_during_fault'])
                        / len(stopped_eval) if stopped_eval else None)
        rec_times = numeric_values(ok, 'recovery_time_sec')
        events = [int(r['fault_events']) for r in ok if isinstance(r.get('fault_events'), int)]
        triggers = [int(r['bag_triggers']) for r in ok if isinstance(r.get('bag_triggers'), int)]
        row = {
            'config': cfg,
            'runs': len(sub),
            'valid_runs': len(ok),
            'recovered_rate': recovered_rate,
            'recovery_time_mean_sec': mean_or_none(rec_times),
            'recovery_time_median_sec': median_or_none(rec_times),
            'stopped_during_fault_rate': stopped_rate,
            'total_fault_events': sum(events) if events else None,
            'total_bag_triggers': sum(triggers) if triggers else None,
            'mean_stopped_fraction': mean_or_none(numeric_values(ok, 'stopped_fraction')),
        }
        summary_rows.append(row)
        md_rows.append([
            cfg,
            '%d/%d' % (len(ok), len(sub)),
            fmt_pct(recovered_rate),
            fmt_num(row['recovery_time_mean_sec'], 2),
            fmt_num(row['recovery_time_median_sec'], 2),
            fmt_pct(stopped_rate),
            'n/a' if row['total_fault_events'] is None else str(row['total_fault_events']),
            'n/a' if row['total_bag_triggers'] is None else str(row['total_bag_triggers']),
        ])
    return summary_rows, md_rows


# =====================================================================================
# 9. Experiment C: laptop-offloaded Wi-Fi DDS + ESP32 micro-ROS profiling (CSV)
# =====================================================================================

PROFILE_METRICS = [
    'latency_ms', 'esp32_cpu_pct', 'free_heap_bytes', 'rssi_dbm',
    'laptop_cpu_pct', 'laptop_rss_mb',
]

# alias column name (after canon_key) -> (metric, scale factor applied to the value)
PROFILE_COLUMN_MAP: List[Tuple[str, str, float]] = [
    ('latency_ms', 'latency_ms', 1.0),
    ('rtt_ms', 'latency_ms', 1.0),
    ('e2e_latency_ms', 'latency_ms', 1.0),
    ('end_to_end_latency_ms', 'latency_ms', 1.0),
    ('latency', 'latency_ms', 1.0),
    ('rtt', 'latency_ms', 1.0),
    ('esp32_cpu_pct', 'esp32_cpu_pct', 1.0),
    ('mcu_cpu_pct', 'esp32_cpu_pct', 1.0),
    ('cpu_pct', 'esp32_cpu_pct', 1.0),
    ('cpu_percent', 'esp32_cpu_pct', 1.0),
    ('cpu', 'esp32_cpu_pct', 1.0),
    ('free_heap_bytes', 'free_heap_bytes', 1.0),
    ('free_heap', 'free_heap_bytes', 1.0),
    ('free_heap_kb', 'free_heap_bytes', 1024.0),
    ('free_ram_bytes', 'free_heap_bytes', 1.0),
    ('free_ram', 'free_heap_bytes', 1.0),
    ('free_ram_kb', 'free_heap_bytes', 1024.0),
    ('min_free_heap_bytes', 'free_heap_bytes', 1.0),
    ('rssi_dbm', 'rssi_dbm', 1.0),
    ('rssi', 'rssi_dbm', 1.0),
    ('wifi_rssi_dbm', 'rssi_dbm', 1.0),
    ('wifi_rssi', 'rssi_dbm', 1.0),
    ('laptop_cpu_pct', 'laptop_cpu_pct', 1.0),
    ('laptop_cpu', 'laptop_cpu_pct', 1.0),
    ('host_cpu_pct', 'laptop_cpu_pct', 1.0),
    ('laptop_cpu_usage_pct', 'laptop_cpu_pct', 1.0),
    ('laptop_rss_mb', 'laptop_rss_mb', 1.0),
    ('laptop_rss', 'laptop_rss_mb', 1.0),
    ('host_rss_mb', 'laptop_rss_mb', 1.0),
    ('laptop_memory_mb', 'laptop_rss_mb', 1.0),
    ('rss_mb', 'laptop_rss_mb', 1.0),
]

COLUMNS_C = ['run_id', 'config', 'metric', 'count', 'mean', 'median', 'p95', 'p99',
             'max', 'min', 'source_file', 'notes']
SUMMARY_C_COLUMNS = ['config', 'metric', 'runs', 'count', 'mean', 'median', 'p95',
                     'p99', 'max', 'min']


def canon_key(name: str) -> str:
    s = str(name).strip().lower().replace('%', '_pct')
    s = re.sub(r'[^a-z0-9]+', '_', s).strip('_')
    return s


def parse_number(raw: Any) -> Optional[float]:
    if raw is None:
        return None
    s = str(raw).strip().strip('"').strip("'")
    if not s:
        return None
    if s.endswith('%'):
        s = s[:-1].strip()
    try:
        value = float(s)
    except ValueError:
        try:
            value = float(s.replace(',', ''))
        except ValueError:
            return None
    return value if math.isfinite(value) else None


def read_profile_csv(path: Path) -> Dict[str, Any]:
    """Return {'columns': {metric: header}, 'values': {metric: [float]},
    'skipped': {metric: int}, 'rows': int, 'unknown_columns': [str]}."""
    with open(path, 'r', encoding='utf-8-sig', newline='') as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            raise ValueError('empty CSV (no header row)')
        canonical: Dict[str, str] = {}
        for raw_name in reader.fieldnames:
            if raw_name is None:
                continue
            key = canon_key(raw_name)
            if key and key not in canonical:
                canonical[key] = raw_name

        columns: Dict[str, str] = {}
        scales: Dict[str, float] = {}
        for alias, metric, scale in PROFILE_COLUMN_MAP:
            if metric in columns:
                continue
            if alias in canonical:
                columns[metric] = canonical[alias]
                scales[metric] = scale
        if not columns:
            raise ValueError(
                'no recognised profiling columns; found %s; expected e.g. '
                '"Latency (ms)", "CPU (%%)", "Free heap (bytes)", "RSSI (dBm)", '
                '"Laptop CPU (%%)", "Laptop RSS (MB)"' % list(reader.fieldnames))

        values: Dict[str, List[float]] = {m: [] for m in columns}
        skipped: Dict[str, int] = {m: 0 for m in columns}
        total_rows = 0
        for row in reader:
            if not any((v or '').strip() for v in row.values() if isinstance(v, str)):
                continue  # completely blank line
            total_rows += 1
            for metric in columns:
                raw = row.get(columns[metric])
                number = parse_number(raw)
                if number is None:
                    skipped[metric] += 1
                    continue
                values[metric].append(number * scales[metric])

    unknown = [name for name in (reader.fieldnames or [])
               if name is not None and canon_key(name) not in {a for a, _m, _s in PROFILE_COLUMN_MAP}]
    return {'columns': columns, 'values': values, 'skipped': skipped,
            'rows': total_rows, 'unknown_columns': unknown,
            'fieldnames': list(reader.fieldnames)}


def _profile_notes(metric: str, count: int, skipped: int, total_rows: int, rows_with_data: int,
                   present: Dict[str, str]) -> str:
    notes: List[str] = []
    missing = [m for m in PROFILE_METRICS if m not in present]
    if missing:
        notes.append('columns not found: ' + ','.join(missing))
    if skipped:
        notes.append('%s: %d non-numeric/empty value(s) skipped' % (metric, skipped))
    del count, total_rows, rows_with_data
    return '; '.join(notes)


def analyze_embedded_profile(spec: RunSpec, args: argparse.Namespace
                             ) -> Tuple[List[Dict[str, Any]], Dict[Tuple[str, str], List[float]],
                                        Dict[Tuple[str, str], set], Dict[str, Any]]:
    path = Path(spec.path)
    status_row = {'run_id': spec.run_id, 'config': spec.config, 'input': str(path),
                  'status': 'ok', 'notes': ''}
    rows: List[Dict[str, Any]] = []
    pools: Dict[Tuple[str, str], List[float]] = {}
    run_sets: Dict[Tuple[str, str], set] = {}

    try:
        parsed = read_profile_csv(path)
    except (OSError, ValueError, UnicodeDecodeError) as exc:
        status_row['status'] = 'error'
        status_row['notes'] = 'ERROR: ' + str(exc)
        rows.append({
            'run_id': spec.run_id, 'config': spec.config, 'metric': '', 'count': 0,
            'mean': None, 'median': None, 'p95': None, 'p99': None, 'max': None,
            'min': None, 'source_file': str(path), 'notes': 'ERROR: ' + str(exc),
        })
        return rows, pools, run_sets, status_row

    present = parsed['columns']
    skipped = parsed['skipped']
    all_notes: List[str] = []
    metrics_with_data = 0
    for metric in PROFILE_METRICS:
        if metric not in present:
            continue
        values = parsed['values'][metric]
        stats = describe(values)
        notes_for_metric = _profile_notes(metric, stats['count'], skipped[metric],
                                          parsed['rows'], len(values), present)
        if stats['count'] > 0:
            metrics_with_data += 1
            pools.setdefault((spec.config, metric), []).extend(values)
            run_sets.setdefault((spec.config, metric), set()).add(spec.run_id)
        rows.append({
            'run_id': spec.run_id, 'config': spec.config, 'metric': metric,
            'count': stats['count'], 'mean': stats['mean'], 'median': stats['median'],
            'p95': stats['p95'], 'p99': stats['p99'], 'max': stats['max'],
            'min': stats['min'], 'source_file': str(path), 'notes': notes_for_metric,
        })
        if skipped[metric]:
            all_notes.append('%s: %d skipped value(s)' % (metric, skipped[metric]))
    if parsed['rows'] == 0:
        all_notes.append('CSV has a header but no data rows')
    if metrics_with_data == 0:
        status_row['status'] = 'error'
        all_notes.append('no usable numeric values for any recognised metric')
    elif all_notes:
        status_row['status'] = 'warning'
    status_row['notes'] = '; '.join(all_notes)
    return rows, pools, run_sets, status_row


def summarize_c(pools: Dict[Tuple[str, str], List[float]],
                run_sets: Dict[Tuple[str, str], set],
                config_order: Sequence[str]) -> Tuple[List[Dict[str, Any]], List[List[str]]]:
    summary_rows: List[Dict[str, Any]] = []
    md_rows: List[List[str]] = []
    for cfg in config_order:
        for metric in PROFILE_METRICS:
            values = pools.get((cfg, metric), [])
            if not values:
                continue
            stats = describe(values)
            runs = len(run_sets.get((cfg, metric), set()))
            summary_rows.append({
                'config': cfg, 'metric': metric, 'runs': runs, 'count': stats['count'],
                'mean': stats['mean'], 'median': stats['median'], 'p95': stats['p95'],
                'p99': stats['p99'], 'max': stats['max'], 'min': stats['min'],
            })
            digits = 1 if metric == 'free_heap_bytes' else 3
            md_rows.append([
                cfg, metric, str(runs), str(stats['count']),
                fmt_num(stats['mean'], digits), fmt_num(stats['median'], digits),
                fmt_num(stats['p95'], digits), fmt_num(stats['p99'], digits),
                fmt_num(stats['max'], digits),
            ])
    return summary_rows, md_rows


# =====================================================================================
# 10. Experiment runners, output writers and Markdown summary
# =====================================================================================

DEFINITIONS_A = [
    '`path_length_m`: planar path length integrated from the `/bot_1/odom` poses.',
    '`success` / `goal_latency_sec`: the first map-frame pose within `--goal-tolerance` '
    '(default 0.35 m) of the goal; latency is measured from the first relevant bag message '
    'to that sample. Empty latency means the goal was not reached.',
    'Goal: manifest/CLI `goal_x`/`goal_y`, else the last pose of the last `/bot_1/plan` path '
    'message; `goal_source` records which one was used.',
    '`final_map_x/y/yaw`: last `/bot_1/odom` pose composed with the nearest `map->odom` '
    'transform from `/bot_1/tf` (max time gap 2.0 s); see `map_tf_available`. Without TF the '
    'odom pose is used as a fallback and the run is marked warning.',
    '`odom_drift_map_correction_m`: planar distance between the final odom-frame pose and the '
    'final map-frame pose (net SLAM correction applied to odometry).',
    '`odom_drift_rms_m` / `odom_drift_final_m`: odometry drift vs `/ground_truth/odom` '
    '(samples matched within 0.25 s; RMS over the run and final-sample error).',
    '`duration_sec`: time span of relevant topics in the bag. Run status: ok / warning '
    '(fallback or missing optional topic) / error.',
]


def run_sim_to_real(specs: Sequence[RunSpec], args: argparse.Namespace) -> Dict[str, Any]:
    rows = [analyze_sim_to_real(spec, args) for spec in specs]
    summary_rows, md_rows = summarize_a(rows)
    status_rows = [{
        'run_id': r['run_id'], 'config': r['config'], 'input': r['bag_path'],
        'status': r['status'], 'notes': r['notes'],
    } for r in rows]
    return {
        'title': 'Metrics summary - Experiment A: Sim-to-Real parity benchmark',
        'table_title': 'Aggregate metrics per config',
        'per_run_cols': COLUMNS_A, 'per_run_rows': rows,
        'summary_cols': SUMMARY_A_COLUMNS, 'summary_rows': summary_rows,
        'md_cols': ['Config', 'Valid runs', 'Success rate', 'Path length mean +/- std (m)',
                    'Goal latency mean (s)', 'Odom drift RMS mean (m)',
                    'Map correction mean (m)'],
        'md_rows': md_rows,
        'status_rows': status_rows,
        'definitions': DEFINITIONS_A,
    }


DEFINITIONS_B = [
    'Fault window: manifest/CLI `fault_start`/`fault_end` (seconds from the first relevant bag '
    'message) take precedence; otherwise the first `state="fault"` and the first later '
    '`state="recovered"` or `state="ok"` message on `/bot_1/fault_monitor/status` '
    '(`fault_source` records which one was used).',
    '`recovery_time_sec`: explicit window length (`fault_end - fault_start`) or status-derived '
    'time from fault to recovery; empty when the fault never recovered inside the bag '
    '(`recovered=false`, window ends at the last odom/status time).',
    '`stopped_during_fault`: at least 80 % of odom samples inside the fault window satisfy '
    '|linear.x| <= 0.02 m/s and |angular.z| <= 0.05 rad/s (`stopped_fraction` is the raw '
    'fraction; `mean_speed_during_fault_mps` averages |linear.x|).',
    '`fault_events`: transitions into `state="fault"`; `bag_triggers`: status messages with '
    '`bag_triggered=true` (rosbag2 capture started by fault_monitor); `faults_observed`: union '
    'of the `faults` entries (e.g. `scan_timeout`, `odom_timeout`).',
    '`distance_before_fault_m` / `distance_after_fault_m`: odom path length up to '
    '`fault_start` and from `fault_end` to the end of the bag.',
    'Ablation: compare config labels such as `full_lifecycle_bt_bag` against '
    '`baseline_no_recovery` in the manifest `config` column.',
]


def run_fault_ablation(specs: Sequence[RunSpec], args: argparse.Namespace) -> Dict[str, Any]:
    rows = [analyze_fault_ablation(spec, args) for spec in specs]
    summary_rows, md_rows = summarize_b(rows)
    status_rows = [{
        'run_id': r['run_id'], 'config': r['config'], 'input': r['bag_path'],
        'status': r['status'], 'notes': r['notes'],
    } for r in rows]
    return {
        'title': 'Metrics summary - Experiment B: fault-recovery ablation',
        'table_title': 'Aggregate metrics per config',
        'per_run_cols': COLUMNS_B, 'per_run_rows': rows,
        'summary_cols': SUMMARY_B_COLUMNS, 'summary_rows': summary_rows,
        'md_cols': ['Config', 'Valid runs', 'Recovery rate', 'Recovery time mean (s)',
                    'Recovery time median (s)', 'Stopped during fault', 'Fault events',
                    'Bag triggers'],
        'md_rows': md_rows,
        'status_rows': status_rows,
        'definitions': DEFINITIONS_B,
    }


DEFINITIONS_C = [
    'Recognised CSV columns (case-insensitive; units in parentheses are converted to canonical '
    'keys): "Latency (ms)" or "RTT (ms)" -> `latency_ms`; "CPU (%)" or "ESP32 CPU (%)" -> '
    '`esp32_cpu_pct`; "Free heap (bytes)" / "Free heap (KB)" -> `free_heap_bytes` (KB x1024); '
    '"RSSI (dBm)" -> `rssi_dbm`; "Laptop CPU (%)" -> `laptop_cpu_pct`; "Laptop RSS (MB)" -> '
    '`laptop_rss_mb`.',
    'Statistics: count, mean, median, p95, p99, max (and min in the CSV). Percentiles use '
    'linear interpolation between the two closest ranks.',
    '`per_run.csv`: one row per run x metric with statistics of that run only. '
    '`summary.csv`: all samples of the same config pooled across runs, unweighted by run.',
    'Non-numeric or empty cells are skipped and counted in the `notes` column / summary '
    'warnings; rows with errors are listed in the run status table.',
    'Expected units: latency/RTT in ms, CPU in percent, free heap in bytes, RSSI in dBm, '
    'laptop RSS in MB. Generate the CSV with your profiling script or serial log parser.',
]


def run_embedded_profile(specs: Sequence[RunSpec], args: argparse.Namespace) -> Dict[str, Any]:
    per_run_rows: List[Dict[str, Any]] = []
    pools: Dict[Tuple[str, str], List[float]] = {}
    run_sets: Dict[Tuple[str, str], set] = {}
    status_rows: List[Dict[str, Any]] = []
    configs: List[str] = []
    for spec in specs:
        rows, run_pools, run_run_sets, status_row = analyze_embedded_profile(spec, args)
        per_run_rows.extend(rows)
        status_rows.append(status_row)
        for key, vals in run_pools.items():
            pools.setdefault(key, []).extend(vals)
        for key, ids in run_run_sets.items():
            run_sets.setdefault(key, set()).update(ids)
        if spec.config not in configs:
            configs.append(spec.config)
    summary_rows, md_rows = summarize_c(pools, run_sets, configs)
    return {
        'title': 'Metrics summary - Experiment C: embedded micro-ROS + Wi-Fi DDS profiling',
        'table_title': 'Pooled statistics per config and metric (all runs of a config)',
        'per_run_cols': COLUMNS_C, 'per_run_rows': per_run_rows,
        'summary_cols': SUMMARY_C_COLUMNS, 'summary_rows': summary_rows,
        'md_cols': ['Config', 'Metric', 'Runs', 'N', 'Mean', 'Median', 'P95', 'P99', 'Max'],
        'md_rows': md_rows,
        'status_rows': status_rows,
        'definitions': DEFINITIONS_C,
    }


def csv_cell(value: Any) -> str:
    if value is None:
        return ''
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, float):
        if not math.isfinite(value):
            return ''
        return repr(round(value, 4))
    return str(value)


def write_csv_file(path: Path, columns: Sequence[str], rows: Sequence[Dict[str, Any]]) -> None:
    with open(path, 'w', encoding='utf-8', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(list(columns))
        for row in rows:
            writer.writerow([csv_cell(row.get(col)) for col in columns])


def md_table(headers: Sequence[str], rows: Sequence[Sequence[Any]]) -> List[str]:
    def clean(cell: Any) -> str:
        return str(cell).replace('|', '\\|').replace('\n', ' ').strip()

    lines = ['| ' + ' | '.join(clean(h) for h in headers) + ' |',
             '| ' + ' | '.join(['---'] * len(headers)) + ' |']
    for row in rows:
        lines.append('| ' + ' | '.join(clean(c) for c in row) + ' |')
    return lines


def build_markdown(result: Dict[str, Any], args: argparse.Namespace,
                   specs: Sequence[RunSpec]) -> str:
    configs: List[str] = []
    for spec in specs:
        if spec.config not in configs:
            configs.append(spec.config)
    lines: List[str] = ['# ' + result['title'], '']
    lines.append('- Experiment: `%s`' % args.experiment)
    lines.append('- Runs: %d | configs: %s' % (len(specs), ', '.join('`%s`' % c for c in configs)))
    lines.append('- Outputs: `per_run.csv`, `summary.csv`, `summary.md` in `%s`' % args.out_dir)
    lines.append('')
    lines.append('## Run status')
    lines += md_table(
        ['Run ID', 'Config', 'Input', 'Status', 'Notes'],
        [[s['run_id'], s['config'], s['input'], s['status'], s['notes'] or '']
         for s in result['status_rows']])
    lines.append('')
    lines.append('## ' + result['table_title'])
    if result['md_rows']:
        lines += md_table(result['md_cols'], result['md_rows'])
    else:
        lines.append('_No valid runs to aggregate._')
    lines.append('')
    lines.append('## Metric definitions & notes')
    for item in result['definitions']:
        lines.append('- ' + item)
    lines.append('')
    return '\n'.join(lines)


# =====================================================================================
# 11. Manifest loading and CLI
# =====================================================================================

class CliError(Exception):
    """Invalid command-line combination or manifest content."""


MANIFEST_REQUIRED = ('run_id', 'config', 'path')
MANIFEST_OPTIONAL = ('goal_x', 'goal_y', 'fault_start', 'fault_end')


def _manifest_float(raw: str, column: str, row_number: int) -> Optional[float]:
    text = raw.strip()
    if not text:
        return None
    try:
        value = float(text)
    except ValueError:
        raise CliError("manifest row %d: %s must be numeric, got '%s'"
                       % (row_number, column, raw))
    if not math.isfinite(value):
        raise CliError("manifest row %d: %s must be finite, got '%s'"
                       % (row_number, column, raw))
    return value


def load_manifest(path: Path, experiment: str) -> List[RunSpec]:
    try:
        handle = open(path, 'r', encoding='utf-8-sig', newline='')
    except OSError as exc:
        raise CliError("cannot open manifest '%s': %s" % (path, exc))
    specs: List[RunSpec] = []
    with handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            raise CliError("manifest '%s' is empty (no header row)" % path)
        raw_fields = [f for f in reader.fieldnames if f is not None]
        normalized = {canon_key(f): f for f in raw_fields}
        lookup: Dict[str, str] = {}
        for key, original in normalized.items():
            lookup[key] = original
        missing = [c for c in MANIFEST_REQUIRED if c not in lookup]
        if missing:
            raise CliError("manifest '%s' is missing required column(s): %s (found: %s)"
                           % (path, ', '.join(missing), ', '.join(raw_fields)))

        base_dir = path.resolve().parent
        for index, raw_row in enumerate(reader, start=2):
            if not any((v or '').strip() for v in raw_row.values()
                       if isinstance(v, str)):
                continue

            def cell(name: str) -> str:
                original = lookup.get(name)
                if original is None:
                    return ''
                value = raw_row.get(original)
                return value.strip() if isinstance(value, str) else ''

            run_id = cell('run_id')
            config = cell('config')
            raw_path = cell('path')
            if not run_id:
                raise CliError("manifest row %d: run_id is empty" % index)
            if not config:
                raise CliError("manifest row %d: config is empty" % index)
            if not raw_path:
                raise CliError("manifest row %d: path is empty" % index)
            resolved = Path(raw_path)
            if not resolved.is_absolute():
                resolved = (base_dir / resolved).resolve()

            goal_x = _manifest_float(cell('goal_x'), 'goal_x', index) \
                if 'goal_x' in lookup else None
            goal_y = _manifest_float(cell('goal_y'), 'goal_y', index) \
                if 'goal_y' in lookup else None
            if (goal_x is None) != (goal_y is None):
                raise CliError("manifest row %d: goal_x and goal_y must both be set "
                               "or both be empty" % index)
            fault_start = _manifest_float(cell('fault_start'), 'fault_start', index) \
                if 'fault_start' in lookup else None
            fault_end = _manifest_float(cell('fault_end'), 'fault_end', index) \
                if 'fault_end' in lookup else None
            if (fault_start is None) != (fault_end is None):
                raise CliError("manifest row %d: fault_start and fault_end must both "
                               "be set or both be empty" % index)

            specs.append(RunSpec(
                run_id=run_id,
                config=config,
                path=str(resolved),
                goal_x=goal_x,
                goal_y=goal_y,
                goal_source='manifest' if goal_x is not None else 'none',
                fault_start=fault_start,
                fault_end=fault_end,
                fault_source='manifest' if fault_start is not None else 'auto',
            ))
    if not specs:
        raise CliError("manifest '%s' has a header but no data rows" % path)
    return specs


def build_cli_specs(args: argparse.Namespace, start_index: int = 1) -> List[RunSpec]:
    inputs: List[str] = list(args.bag or [])
    if args.experiment == 'embedded_profile':
        inputs += list(args.csv or [])
    elif args.csv:
        raise CliError("--csv is only valid with --experiment embedded_profile "
                       "(use --bag for rosbag2 inputs)")

    if '--goal-x' in args._provided and '--goal-y' not in args._provided:
        raise CliError("--goal-x requires --goal-y")
    if '--goal-y' in args._provided and '--goal-x' not in args._provided:
        raise CliError("--goal-y requires --goal-x")
    if '--fault-start' in args._provided and '--fault-end' not in args._provided:
        raise CliError("--fault-start requires --fault-end")
    if '--fault-end' in args._provided and '--fault-start' not in args._provided:
        raise CliError("--fault-end requires --fault-start")

    if not inputs:
        return []

    configs: List[str] = list(args.config or [])
    if not configs:
        configs = ['default']
    if len(configs) == 1:
        configs = configs * len(inputs)
    elif len(configs) != len(inputs):
        raise CliError("number of --config values (%d) must be 1 or match the number of "
                       "input bags/CSVs (%d)" % (len(configs), len(inputs)))

    run_ids: List[str] = list(args.run_id or [])
    if not run_ids:
        run_ids = ['run_%02d' % (start_index + i) for i in range(len(inputs))]
    elif len(run_ids) != len(inputs):
        raise CliError("number of --run-id values (%d) must match the number of input "
                       "bags/CSVs (%d)" % (len(run_ids), len(inputs)))

    goal_x = args.goal_x if args.goal_x is not None else None
    goal_y = args.goal_y if args.goal_y is not None else None
    fault_start = args.fault_start if args.fault_start is not None else None
    fault_end = args.fault_end if args.fault_end is not None else None

    specs: List[RunSpec] = []
    for bag, config, run_id in zip(inputs, configs, run_ids):
        resolved = Path(bag)
        specs.append(RunSpec(
            run_id=run_id,
            config=config,
            path=str(resolved),
            goal_x=goal_x,
            goal_y=goal_y,
            goal_source='cli' if goal_x is not None else 'none',
            fault_start=fault_start,
            fault_end=fault_end,
            fault_source='cli' if fault_start is not None else 'auto',
        ))
    return specs


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog='extract_metrics.py',
        description='Offline metrics extraction for the semantic-amr-ros2-humble FYP '
                    'experiments (standard library only, no ROS 2 installation needed).',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            'Experiments:\n'
            '  sim_to_real       A: success rate, path length, goal latency, odometry drift\n'
            '  fault_ablation    B: recovery time, stopped during fault, fault events/bags\n'
            '  embedded_profile  C: latency/CPU/heap/RSSI/RSS statistics from CSV logs\n\n'
            'Manifest CSV header: run_id,config,path[,goal_x,goal_y,fault_start,fault_end]\n'
            'Relative manifest paths resolve against the manifest directory.\n\n'
            'Examples:\n'
            '  python3 scripts/extract_metrics.py --experiment sim_to_real \\\n'
            '      --manifest experiments/sim_to_real/runs.csv --out-dir metrics_output/sim\n'
            '  python3 scripts/extract_metrics.py --experiment fault_ablation \\\n'
            '      --manifest experiments/fault_ablation/runs.csv --out-dir metrics_output/fault\n'
            '  python3 scripts/extract_metrics.py --experiment embedded_profile \\\n'
            '      --csv profile_full.csv --config full_offload --out-dir metrics_output/profile\n'
        ))
    parser.add_argument('--experiment', required=True, choices=EXPERIMENTS,
                        help='which experiment to process')
    parser.add_argument('--manifest', action='append', default=[], metavar='CSV',
                        help='manifest CSV (repeatable); values take precedence over '
                             'CLI defaults')
    parser.add_argument('--bag', action='append', default=[], metavar='PATH',
                        help='rosbag2 bag directory or .db3 file (repeatable); for '
                             'embedded_profile this is the profiling CSV')
    parser.add_argument('--csv', action='append', default=[], metavar='CSV',
                        help='profiling CSV for embedded_profile (repeatable, alias of --bag)')
    parser.add_argument('--config', action='append', default=[], metavar='LABEL',
                        help='config label (repeatable): one value applies to every CLI '
                             'input, otherwise one per input')
    parser.add_argument('--run-id', action='append', default=[], metavar='ID',
                        help='run id (repeatable): one per CLI input; default run_01, run_02, ...')
    parser.add_argument('--goal-x', type=float, default=None,
                        help='sim_to_real: default goal x (m) when not in the manifest')
    parser.add_argument('--goal-y', type=float, default=None,
                        help='sim_to_real: default goal y (m) when not in the manifest')
    parser.add_argument('--goal-tolerance', type=float, default=0.35, metavar='M',
                        help='sim_to_real: distance to the goal counted as success '
                             '(default: %(default)s m)')
    parser.add_argument('--fault-start', type=float, default=None, metavar='SEC',
                        help='fault_ablation: default fault start (s from first relevant '
                             'message) when not in the manifest')
    parser.add_argument('--fault-end', type=float, default=None, metavar='SEC',
                        help='fault_ablation: default fault end (s)')
    parser.add_argument('--out-dir', default='metrics_output', metavar='DIR',
                        help='output directory (default: %(default)s)')
    parser.add_argument('--quiet', action='store_true',
                        help='do not print the Markdown summary to stdout')
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    args = parser.parse_args(raw_argv)

    # Track which options were explicitly supplied (argparse does not expose this).
    args._provided = {token.split('=', 1)[0] for token in raw_argv
                      if token.startswith('--')}

    if args.goal_tolerance <= 0:
        parser.error('--goal-tolerance must be positive')

    if args.experiment == 'sim_to_real':
        # goal_tolerance only matters there, but validate regardless for consistency.
        pass

    specs: List[RunSpec] = []
    try:
        for manifest in args.manifest or []:
            specs.extend(load_manifest(Path(manifest), args.experiment))
        specs.extend(build_cli_specs(args, start_index=len(specs) + 1))
    except CliError as exc:
        parser.error(str(exc))
    if not specs:
        parser.error('no runs supplied: use --manifest and/or --bag/--csv')

    seen_ids = set()
    for spec in specs:
        if spec.run_id in seen_ids:
            parser.error("duplicate run_id '%s' (run ids must be unique)" % spec.run_id)
        seen_ids.add(spec.run_id)

    if args.experiment == 'sim_to_real':
        result = run_sim_to_real(specs, args)
    elif args.experiment == 'fault_ablation':
        result = run_fault_ablation(specs, args)
    else:
        result = run_embedded_profile(specs, args)

    out_dir = Path(args.out_dir)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
        write_csv_file(out_dir / 'per_run.csv', result['per_run_cols'], result['per_run_rows'])
        write_csv_file(out_dir / 'summary.csv', result['summary_cols'], result['summary_rows'])
        markdown = build_markdown(result, args, specs)
        (out_dir / 'summary.md').write_text(markdown, encoding='utf-8')
    except OSError as exc:
        sys.stderr.write('error: cannot write outputs to %s: %s\n' % (out_dir, exc))
        return 2

    if not args.quiet:
        sys.stdout.write(markdown)
        if not markdown.endswith('\n'):
            sys.stdout.write('\n')

    status_rows = result['status_rows']
    errors = [s for s in status_rows if s['status'] == 'error']
    if errors and len(errors) == len(status_rows):
        sys.stderr.write('error: every run failed; see summary and per_run.csv in %s\n'
                         % out_dir)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())





