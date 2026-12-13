"""Timestamp coverage for ROS 2 transform trees with fixed parent relationships."""
import argparse
from bisect import bisect_left
from collections import Counter
import json
import math
from pathlib import Path
import sys

TF = "tf2_msgs/msg/TFMessage"
NANO = 1_000_000_000


def frame(name):
    if not name or name.startswith("/") or any(c.isspace() for c in name):
        raise ValueError("expected a nonempty relative TF frame name")
    return name


class Tree:
    def __init__(self):
        self.parent = {}
        self.times = {}
        self.paths = {}

    def add(self, parent, child, stamp, static=False):
        frame(parent)
        frame(child)
        if child in self.parent:
            if self.parent[child] != parent:
                raise ValueError(f"multiple parents for {child}")
            if (self.times[child] is None) != static:
                raise ValueError(f"mixed static and dynamic edge for {child}")
        else:
            self.parent[child] = parent
            self.times[child] = None if static else []
        if not static:
            stamps = self.times[child]
            if stamps and stamp < stamps[-1]:
                raise ValueError(f"reversed transform stamps for {child}, split clock epochs first")
            if not stamps or stamps[-1] != stamp:
                stamps.append(stamp)

    def chain(self, source):
        path, seen = [], set()
        while source in self.parent:
            if source in seen:
                raise ValueError("cycle in TF graph")
            path.append(source)
            seen.add(source)
            source = self.parent[source]
        return path + [source]

    def prepare(self):
        self.paths.clear()
        for child in self.parent:
            self.chain(child)

    def edges(self, source, target):
        key = source, target
        if key not in self.paths:
            a, b = self.chain(source), self.chain(target)
            if a[-1] != b[-1]:
                self.paths[key] = None
            else:
                # Strip the shared suffix including the nearest common ancestor.
                while a and b and a[-1] == b[-1]:
                    a.pop()
                    b.pop()
                self.paths[key] = a + b[::-1]
        return self.paths[key]

    def gaps(self, source, target, t, max_gap_ns=None):
        if t == 0:
            return [dict(reason="zero_stamp")]
        path = self.edges(source, target)
        if path is None:
            return [dict(reason="disconnected")]
        problems = []
        for child in path:
            times = self.times[child]
            if times is None:
                continue
            i = bisect_left(times, t)
            if i < len(times) and times[i] == t:
                continue
            if i == 0:
                reason, delta = "before_first", times[0]-t
            elif i == len(times):
                reason, delta = "after_last", t-times[-1]
            elif max_gap_ns is not None and times[i]-times[i-1] > max_gap_ns:
                reason, delta = "wide_gap", times[i]-times[i-1]
            else:
                continue
            problems.append(dict(reason=reason, parent=self.parent[child], child=child, delta_ns=delta))
        return problems


def stamp_ns(stamp):
    if not 0 <= stamp.nanosec < NANO:
        raise ValueError("invalid timestamp")
    return stamp.sec*NANO + stamp.nanosec


def load_bag(path, sensor, dynamic, static):
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    if len({sensor, dynamic, static}) != 3:
        raise ValueError("choose three distinct topics")
    if not (path / "metadata.yaml").is_file():
        raise ValueError("pass a ROS 2 bag directory with metadata.yaml")
    tree, samples = Tree(), []
    store = get_typestore(Stores.ROS2_JAZZY)
    try:
        with Reader(path) as reader:
            selected = [c for c in reader.connections if c.topic in (sensor, dynamic, static)]
            if len([c for c in selected if c.topic == sensor]) != 1:
                raise ValueError("expected a single connection on the sensor topic")
            for c in selected:
                if c.ext.serialization_format != "cdr":
                    raise ValueError(f"not CDR on {c.topic}")
                if c.topic != sensor and c.msgtype != TF:
                    raise ValueError(f"expected TFMessage on {c.topic}")
            last = None
            for c, _, raw in reader.messages(connections=selected):
                msg = store.deserialize_cdr(raw, c.msgtype)
                if c.topic == sensor:
                    stamp = stamp_ns(msg.header.stamp)
                    if last is not None and stamp and stamp < last:
                        raise ValueError("reversed sensor timestamps, split clock epochs first")
                    if stamp:
                        last = stamp
                    samples.append((frame(msg.header.frame_id), stamp))
                else:
                    for tf in msg.transforms:
                        tree.add(tf.header.frame_id, tf.child_frame_id, stamp_ns(tf.header.stamp),
                                 c.topic == static)
    except Exception as exc:
        raise ValueError(f"cannot read selected topics: {exc}") from exc
    return tree, samples


def analyze(tree, samples, target, max_gap_ns=None):
    frame(target)
    tree.prepare()
    if not samples:
        raise ValueError("no sensor messages")
    counts = Counter()
    failures = 0
    examples = []
    for source, t in samples:
        issues = tree.gaps(source, target, t, max_gap_ns)
        if issues:
            failures += 1
            counts.update({issue["reason"] for issue in issues})
            if len(examples) < 10:
                examples.append(dict(frame=source, stamp_ns=t, issues=issues))
    return dict(target=target, total=len(samples), covered=len(samples)-failures,
                uncovered=failures, max_gap_ns=max_gap_ns, reasons=dict(counts), examples=examples)


def demo(path, gap, storage):
    """Create an original two-edge graph and eleven laser scans."""
    import numpy as np
    from rosbags.rosbag2 import StoragePlugin, Writer
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS2_JAZZY)
    types = store.types

    def header(name, t):
        return types["std_msgs/msg/Header"](types["builtin_interfaces/msg/Time"](*divmod(t, NANO)), name)

    def transform(parent, child, t):
        v = types["geometry_msgs/msg/Vector3"](0., 0., 0.)
        q = types["geometry_msgs/msg/Quaternion"](0., 0., 0., 1.)
        pose = types["geometry_msgs/msg/Transform"](v, q)
        return types[TF]([types["geometry_msgs/msg/TransformStamped"](header(parent, t), child, pose)])

    if path.exists():
        raise ValueError("choose a new directory")
    scan_type = "sensor_msgs/msg/LaserScan"
    with Writer(path, version=9, storage_plugin=StoragePlugin[storage]) as writer:
        dynamic = writer.add_connection("/tf", TF, typestore=store)
        static = writer.add_connection("/tf_static", TF, typestore=store)
        scan = writer.add_connection("/scan", scan_type, typestore=store)

        def emit(connection, t, msg):
            writer.write(connection, t, store.serialize_cdr(msg, connection.msgtype))

        emit(static, NANO, transform("base", "laser", 0))
        for i in range(11):
            t = NANO + i*100_000_000
            if not gap or i not in (4, 5, 6):
                emit(dynamic, t, transform("odom", "base", t))
            msg = types[scan_type](header("laser", t), 0., 0., 0.1, 0., 0.1, 0.1, 10.,
                                   np.ones(1, dtype=np.float32), np.zeros(0, dtype=np.float32))
            emit(scan, t, msg)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="operation", required=True)
    example = sub.add_parser("demo", help="create a synthetic ROS 2 bag")
    example.add_argument("directory", type=Path)
    example.add_argument("--gap", action="store_true")
    example.add_argument("--storage", choices=["MCAP", "SQLITE3"], default="MCAP")
    check = sub.add_parser("check")
    check.add_argument("directory", type=Path)
    check.add_argument("--sensor", required=True)
    check.add_argument("--target", required=True)
    check.add_argument("--tf", default="/tf")
    check.add_argument("--tf-static", default="/tf_static")
    check.add_argument("--max-gap-ms", type=float)
    args = p.parse_args(argv)
    try:
        if args.operation == "demo":
            demo(args.directory, args.gap, args.storage)
            print("Synthetic bag created", args.directory)
            return 0
        gap = args.max_gap_ms
        if gap is not None and not (math.isfinite(gap) and 0 < gap <= 1e9):
            raise ValueError("gap must be positive and finite (at most 1e9 ms)")
        tree, samples = load_bag(args.directory, args.sensor, args.tf, args.tf_static)
        report = analyze(tree, samples, args.target, None if gap is None else round(gap*1e6))
        print(json.dumps(report, sort_keys=True))
        return int(report["uncovered"] > 0)
    except (ValueError, OSError, ImportError) as exc:
        print("Input error:", ascii(str(exc)), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
