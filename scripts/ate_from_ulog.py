#!/usr/bin/env python3
"""
ate_from_ulog.py - how far was PX4's position estimate from the truth?

In SITL, PX4 logs both its EKF2 estimate (vehicle_local_position) and the
simulator's ground truth (vehicle_local_position_groundtruth). This script
lines them up and reports the Absolute Trajectory Error (ATE), the standard
number for comparing odometry / SLAM systems.

    python3 ~/drone/scripts/ate_from_ulog.py              # newest PX4 SITL log
    python3 ~/drone/scripts/ate_from_ulog.py path/to/log.ulg

With GPS-denied (vision) flight the EKF frame has an arbitrary heading, so the
estimate is first rotated and shifted onto the ground truth (2D best fit), then
the remaining error is measured. A plot is saved next to the log as *_ate.png.

Run it in a plain terminal (no `ap`): it uses pyulog, numpy and matplotlib from
~/.local, which PX4's setup installed.
"""
import argparse
import glob
import os

import numpy as np
from pyulog import ULog

LOG_DIR = os.path.expanduser('~/drone/PX4-Autopilot/build/px4_sitl_default/rootfs/fs/log')


def newest_log():
    logs = glob.glob(os.path.join(LOG_DIR, '**', '*.ulg'), recursive=True)
    if not logs:
        raise SystemExit(f'No .ulg files under {LOG_DIR}')
    return max(logs, key=os.path.getmtime)


def topic(ulog, name):
    try:
        d = ulog.get_dataset(name).data
    except (KeyError, IndexError, ValueError):
        raise SystemExit(f'Topic {name} is not in this log')
    return d['timestamp'] / 1e6, np.column_stack([d['x'], d['y'], d['z']])


def align_2d(est, gt):
    """Rotation about z + translation that best maps est onto gt (Umeyama, no scale)."""
    mu_e, mu_g = est[:, :2].mean(0), gt[:, :2].mean(0)
    h = (est[:, :2] - mu_e).T @ (gt[:, :2] - mu_g)
    u, _, vt = np.linalg.svd(h)
    d = np.diag([1.0, np.sign(np.linalg.det(vt.T @ u.T))])
    r = vt.T @ d @ u.T
    out = est.copy()
    out[:, :2] = (r @ (est[:, :2] - mu_e).T).T + mu_g
    out[:, 2] += (gt[:, 2] - est[:, 2]).mean()
    return out, np.degrees(np.arctan2(r[1, 0], r[0, 0]))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('log', nargs='?', help='.ulg file (default: newest SITL log)')
    parser.add_argument('--min-alt', type=float, default=0.5,
                        help='only use samples this high above the ground (default: %(default)s m)')
    args = parser.parse_args()
    path = args.log or newest_log()
    print(f'Log: {path}')

    ulog = ULog(path, ['vehicle_local_position', 'vehicle_local_position_groundtruth'])
    t_est, est = topic(ulog, 'vehicle_local_position')
    t_gt, gt = topic(ulog, 'vehicle_local_position_groundtruth')

    # Ground truth resampled at the EKF's timestamps; keep only the airborne part.
    gt_i = np.column_stack([np.interp(t_est, t_gt, gt[:, k]) for k in range(3)])
    ground_z = gt_i[:20, 2].mean()
    air = (ground_z - gt_i[:, 2]) > args.min_alt
    if air.sum() < 50:
        raise SystemExit('Hardly any airborne samples in this log - was it a flight?')
    t, est, gt_i = t_est[air], est[air], gt_i[air]

    aligned, yaw_offset = align_2d(est, gt_i)
    err_xy = np.linalg.norm(aligned[:, :2] - gt_i[:, :2], axis=1)
    err_z = np.abs(aligned[:, 2] - gt_i[:, 2])
    path_len = np.sum(np.linalg.norm(np.diff(gt_i[:, :2], axis=0), axis=1))

    print(f'Airborne: {t[-1] - t[0]:.0f} s, {path_len:.1f} m flown (horizontal)')
    print(f'Heading offset between EKF frame and true north: {yaw_offset:+.1f} deg')
    print(f'Horizontal ATE: RMSE {np.sqrt(np.mean(err_xy ** 2)):.3f} m, '
          f'max {err_xy.max():.3f} m, at the end {err_xy[-1]:.3f} m')
    print(f'Vertical error: RMSE {np.sqrt(np.mean(err_z ** 2)):.3f} m')
    print(f'Drift: {100 * err_xy[-1] / max(path_len, 1e-6):.2f} % of distance flown')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
    ax1.plot(gt_i[:, 1], gt_i[:, 0], label='ground truth')
    ax1.plot(aligned[:, 1], aligned[:, 0], '--', label='EKF2 estimate (aligned)')
    ax1.set_xlabel('east [m]')
    ax1.set_ylabel('north [m]')
    ax1.axis('equal')
    ax1.legend()
    ax1.set_title('Top view')
    ax2.plot(t - t[0], err_xy, label='horizontal')
    ax2.plot(t - t[0], err_z, label='vertical')
    ax2.set_xlabel('time in air [s]')
    ax2.set_ylabel('error [m]')
    ax2.legend()
    ax2.set_title('Position error')
    fig.tight_layout()
    png = os.path.splitext(path)[0] + '_ate.png'
    fig.savefig(png, dpi=100)
    print(f'Plot: {png}')


if __name__ == '__main__':
    main()
