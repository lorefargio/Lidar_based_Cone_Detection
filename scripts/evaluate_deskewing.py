#!/usr/bin/env python3
"""
Quality of the deskewing: consistency of the cone centres between scans.

The cones of a scan are aligned with a rigid 2D motion to those of `--scans` scans before; the residual of a scan is the
RMS distance of the paired centres. The motion is estimated from the cones, so the errors of the odometry do not count.

Usage: evaluate_deskewing.py <bag recorded with /perception/cones> [...] [--scans 5] [--step 2]
Use --step 2 for bags at 20 Hz, so that the pairs are 0.1 s apart as at 10 Hz.
"""
import argparse

import numpy as np


def load_cones(bag, topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    scans = []
    while reader.has_next():
        msg = deserialize_message(reader.read_next()[1], PointCloud2)
        p = point_cloud2.read_points(msg, field_names=['x', 'y'], skip_nans=True)
        xy = np.stack([p['x'], p['y']], 1).astype(float) if len(p) else np.zeros((0, 2))
        scans.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, xy))
    return scans


def rigid(a, b):
    """Rigid motion (3x3) that maps the points a to b in the least squares sense."""
    ca, cb = a.mean(0), b.mean(0)
    h = (a - ca).T @ (b - cb)
    th = np.arctan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
    m = np.eye(3)
    m[:2, :2] = [[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]]
    m[:2, 2] = cb - m[:2, :2] @ ca
    return m


def icp(a, b, motion, gates, min_pairs):
    """Aligns a to b with mutual nearest neighbours. Returns motion and residuals, or None."""
    for gate in gates:
        d = np.linalg.norm((a @ motion[:2, :2].T + motion[:2, 2])[:, None] - b[None], axis=2)
        i, j = np.arange(len(a)), d.argmin(1)
        ok = (d[i, j] < gate) & (d.argmin(0)[j] == i)
        if ok.sum() < min_pairs:
            return None
        motion = rigid(a[ok], b[j[ok]])
    return motion, np.linalg.norm(a[ok] @ motion[:2, :2].T + motion[:2, 2] - b[j[ok]], axis=1)


def evaluate(scans, k):
    """RMS residual [m] and mean speed [m/s] of every scan against the one k scans before."""
    steps = [None]
    for (t0, a), (t1, b) in zip(scans[:-1], scans[1:]):
        ok = len(a) > 4 and len(b) > 4 and 0.05 < t1 - t0 < 0.25
        steps.append(icp(b, a, np.eye(3), [max(0.8 * 0.75 ** i, 0.25) for i in range(12)], 4) if ok else None)
    rms, speed = [], []
    for i in range(k, len(scans)):
        chain = steps[i - k + 1:i + 1]
        if any(s is None for s in chain):
            continue
        guess = np.eye(3)
        for s in chain:
            guess = guess @ s[0]
        r = icp(scans[i][1], scans[i - k][1], guess, [0.8] * 3 + [0.45] * 5, 5)
        if r is None:
            continue
        rms.append(np.sqrt((r[1] ** 2).mean()))
        speed.append(np.linalg.norm(r[0][:2, 2]) / (scans[i][0] - scans[i - k][0]))
    return np.array(rms), np.array(speed)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bags', nargs='+')
    p.add_argument('--topic', default='/perception/cones')
    p.add_argument('--scans', type=int, default=5)
    p.add_argument('--step', type=int, default=1)
    args = p.parse_args()

    for bag in args.bags:
        rms, speed = evaluate(load_cones(bag, args.topic)[::args.step], args.scans)
        text = []
        for name, m in (('all', speed >= 0), ('2-5 m/s', (speed > 2) & (speed < 5)), ('>5 m/s', speed > 5)):
            text.append(f'{name} {np.median(rms[m]) * 100:.2f} cm (n={m.sum()})' if m.sum() > 5 else f'{name} -')
        print(f'{bag}: median {" | ".join(text)}')


if __name__ == '__main__':
    main()
