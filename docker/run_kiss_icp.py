#!/usr/bin/env python3
"""Produce a LiDAR odometry trajectory with KISS-ICP (open source; the paper's Table I backend).

Writes KITTI-format poses of the velodyne frame (12 values / line, first pose = identity),
which is the format evaluation_test/kitti_experiments.py reads for LiODOM.
Also writes a "yaw-biased" variant (constant heading-rate bias injected into the relative
motions) to emulate a strongly drifting odometer, as in the paper's severe-drift cases.

usage: run_kiss_icp.py <kitti_base_dir> <seq> <out_dir> <out_dir_biased> [bias_deg_per_frame] [out_dir_gt]
"""
import os
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation


def save(poses, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savetxt(path, poses[:, :3, :].reshape(len(poses), -1), fmt="%.9f")


def main():
    base, seq, out, out_b = sys.argv[1:5]
    bias = float(sys.argv[5]) if len(sys.argv) > 5 else 0.01
    path = os.path.join(out, f"{seq}.txt")
    if os.path.exists(path):
        print(f"[kiss-icp] {path} exists, skipping odometry")
        poses = np.loadtxt(path).reshape(-1, 3, 4)
        poses = np.concatenate([poses, np.tile([0, 0, 0, 1.0], (len(poses), 1, 1))], axis=1)
    else:
        from kiss_icp.datasets import dataset_factory
        from kiss_icp.pipeline import OdometryPipeline

        ds = dataset_factory(dataloader="kitti", data_dir=os.path.join(base), sequence=int(seq))
        pipe = OdometryPipeline(dataset=ds, config=None, visualize=False)  # default KISS-ICP config
        t0 = time.time()
        pipe._run_pipeline()  # odometry only (skip result-folder writing)
        dt = time.time() - t0
        poses = np.asarray(pipe.poses)
        print(f"[kiss-icp] seq {seq}: {len(poses)} scans in {dt:.1f} s ({len(poses) / dt:.1f} Hz)")
        save(poses, path)
    # Inject a constant yaw-rate bias into relative motions
    Rb = np.eye(4)
    Rb[:3, :3] = Rotation.from_euler("z", bias, degrees=True).as_matrix()
    biased = [poses[0]]
    for i in range(1, len(poses)):
        rel = np.linalg.inv(poses[i - 1]) @ poses[i]
        biased.append(biased[-1] @ Rb @ rel)
    save(np.array(biased), os.path.join(out_b, f"{seq}.txt"))
    print(f"[kiss-icp] seq {seq}: wrote {path} and yaw-biased variant ({bias} deg/frame)")
    # Sanity variant: the GT trajectory itself (velodyne frame) fed as "odometry". The corrector
    # should leave it (nearly) untouched if the OSM map is well geo-registered.
    if len(sys.argv) > 6:
        import pykitti

        odo = pykitti.odometry(base, seq)
        gt = np.array(odo.poses) @ odo.calib.T_cam0_velo
        save(np.linalg.inv(gt[0]) @ gt, os.path.join(sys.argv[6], f"{seq}.txt"))


if __name__ == "__main__":
    main()
