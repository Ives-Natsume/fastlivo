#!/usr/bin/env python3
"""Report sensor timestamp gaps and estimate the Xsens-to-Livox IMU offset."""

import argparse
import json
import math
from pathlib import Path


def summarize(rows, np):
    if not rows:
        return {"count": 0}
    stamps, recorded = np.asarray(rows)[:, :2].T
    result = {
        "count": len(rows),
        "stamp_minus_record_s_p05_p50_p95": np.percentile(stamps - recorded, [5, 50, 95]).tolist(),
    }
    if len(rows) < 2:
        return result

    delta = np.diff(stamps)
    positive = delta[delta > 0]
    median = float(np.median(positive)) if positive.size else None
    i = int(np.argmax(delta))
    result.update(
        median_period_s=median,
        largest_gap_s=max(0.0, float(delta[i])),
        largest_gap_at_bag_s=float(recorded[i + 1]),
        nonincreasing=int(np.count_nonzero(delta <= 0)),
        gaps=int(np.count_nonzero(delta > 1.7 * median)) if median is not None else 0,
    )
    return result


def gyro_windows(xsens, livox, np):
    """Match angular-speed magnitudes; FAST-LIVO2 subtracts the returned offset."""
    if len(xsens) < 2 or len(livox) < 2:
        return []
    xt, _, xg = np.asarray(xsens).T
    lt, _, lg = np.asarray(livox).T
    if np.any(np.diff(xt) <= 0) or np.any(np.diff(lt) <= 0):
        return []

    windows = []
    coarse_offsets = np.arange(-100, 101) * 0.01
    for start in np.arange(xt[0] + 1, xt[-1] - 9, 12):
        x0, x1 = np.searchsorted(xt, [start, start + 10])
        l0, l1 = np.searchsorted(lt, [start - 1.2, start + 11.2])
        x_times, l_times = xt[x0:x1], lt[l0:l1]
        if min(len(x_times), len(l_times)) < 1500:
            continue
        if max(np.diff(x_times).max(), np.diff(l_times).max()) > 0.045:
            continue
        grid = start + np.arange(10, 990) * 0.01
        if l_times[0] > grid[0] - 1 or l_times[-1] < grid[-1] + 1:
            continue
        reference = np.interp(grid, x_times, xg[x0:x1])
        if reference.std() < 0.045:
            continue
        reference -= reference.mean()
        reference_norm = np.linalg.norm(reference)

        def score(offset):
            sample = np.interp(grid - offset, l_times, lg[l0:l1])
            sample -= sample.mean()
            return float(sample @ reference / max(1e-12, np.linalg.norm(sample) * reference_norm))

        scores = np.array([score(offset) for offset in coarse_offsets])
        best = int(scores.argmax())
        offset = coarse_offsets[best]
        other_peaks = scores[np.abs(coarse_offsets - offset) > 0.10]
        if abs(offset) >= 0.99 or scores[best] < 0.85 or scores[best] - max(other_peaks) < 0.025:
            continue
        offset = max(offset + np.arange(-10, 11) * 0.001, key=score)
        windows.append({"bag_s": round(float(start), 2), "offset_s": round(float(offset), 4),
                        "correlation": round(score(offset), 4)})
    return windows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="input ROS 1 bag; JSON report is written to stdout")
    parser.add_argument("--xsens-topic", default="/imu/data")
    parser.add_argument("--livox-imu-topic", default="/livox/imu")
    parser.add_argument("--lidar-topic", default="/livox/lidar")
    parser.add_argument("--image-topic", default="/camera/color/image_raw")
    args = parser.parse_args()
    imu_topics = (args.xsens_topic, args.livox_imu_topic)
    topics = (*imu_topics, args.lidar_topic, args.image_topic)
    if len(set(topics)) != len(topics):
        parser.error("sensor topics must be distinct")

    try:
        import numpy as np
        import rosbag
        from genpy import DeserializationError
        from sensor_msgs.msg import Imu
        from std_msgs.msg import Header
    except ImportError as error:
        parser.exit(1, f"Source the ROS Noetic environment and install python3-numpy: {error}\n")

    rows = {topic: [] for topic in topics}
    try:
        with rosbag.Bag(str(args.bag)) as bag:
            start = bag.get_start_time()
            for topic, raw, recorded in bag.read_messages(topics=topics, raw=True):
                message_type, data = raw[:2]
                gyro = 0.0
                if topic in imu_topics:
                    if message_type != Imu._type or raw[2] != Imu._md5sum:
                        raise ValueError(f"{topic}: expected {Imu._type}, found {message_type}")
                    message = Imu().deserialize(data)
                    omega = message.angular_velocity
                    gyro = math.hypot(omega.x, omega.y, omega.z)
                    if not math.isfinite(gyro):
                        raise ValueError(f"{topic}: non-finite angular velocity at {recorded.to_sec()}")
                    stamp = message.header.stamp
                else:
                    # Standard ROS sensor messages put Header first. Avoid decoding image pixels.
                    if not raw[-1]._has_header:
                        raise ValueError(f"{topic}: {message_type} has no leading ROS header")
                    stamp = Header().deserialize(data).stamp
                rows[topic].append((stamp.to_sec() - start, recorded.to_sec() - start, gyro))
    except (OSError, ValueError, DeserializationError, rosbag.ROSBagException) as error:
        parser.exit(1, f"Cannot inspect {args.bag}: {error}\n")
    if not any(rows.values()):
        parser.exit(1, "No messages on the selected sensor topics\n")

    windows = gyro_windows(rows[args.xsens_topic], rows[args.livox_imu_topic], np)
    offsets = np.array([window["offset_s"] for window in windows])
    candidate = float(np.median(offsets)) if windows else None
    stable = len(windows) >= 3 and np.percentile(abs(offsets - candidate), 90) <= 0.012
    report = {
        "bag": str(args.bag.resolve()),
        "topics": {topic: summarize(values, np) for topic, values in rows.items()},
        "imu_time_offset_s": candidate if stable else None,
        "gyro_windows": windows,
    }
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
