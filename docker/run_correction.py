#!/usr/bin/env python3
"""Run the paper's OSM lane correction (OdomCorrector) on odometry trajectories and report APE.

Re-uses the upstream evaluation code verbatim: evaluation_test/kitti_experiments.py
(precompute_liodom_sequence_data + run_single_experiment, i.e. KITTI-format velodyne-frame
poses, ENU rotation, per-sequence map, evo APE translation, projected to XY, no alignment).

usage: run_correction.py <kitti_base_dir> <out_dir> <variant>=<pose_dir> [...] --seqs 04 07
"""
import argparse
import csv
import multiprocessing
import os
import sys

sys.path.insert(0, "/osm_align")
sys.path.insert(0, "/osm_align/evaluation_test")
import kitti_experiments as ke  # noqa: E402

# Paper Table I (APE-2D mean, m): KISS-ICP raw / Ours
PAPER = {"00": (3.54, 1.31), "01": (2.97, 2.81), "02": (12.95, 2.23), "04": (0.47, 0.37),
         "05": (1.45, 0.89), "06": (1.57, 1.20), "07": (0.38, 1.10), "08": (10.51, 2.10),
         "09": (1.79, 1.04), "10": (1.79, 0.85)}
# Paper Sec. IV-E, KISS-ICP backend: M_min, N, E_max, eps, M_max
PARAMS = dict(min_segment_size=150, knn_neighbors=100, max_error_consecutive=1000,
              icp_error_threshold=1.5, max_segment_size=1000)


def read_csv(p):
    with open(p) as f:
        return {r["metric"]: float(r["value"]) for r in csv.DictReader(f)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kitti_base")
    ap.add_argument("out_dir")
    ap.add_argument("variants", nargs="+")
    ap.add_argument("--seqs", nargs="+", required=True)
    a = ap.parse_args()
    lock = multiprocessing.Lock()
    rows = []
    for var in a.variants:
        name, pose_dir = var.split("=")
        for seq in a.seqs:
            data = ke.precompute_liodom_sequence_data(int(seq), pose_dir, a.kitti_base)
            folder = os.path.join(a.out_dir, name)
            for f in ("results", "poses"):
                p = os.path.join(folder, f, f"{seq}.txt" if f == "poses" else f"{seq}.csv")
                if os.path.exists(p):
                    os.remove(p)
            print(f"[correct] {name} seq {seq}: {len(data['odom_poses'])} poses, "
                  f"{len(data['points_lane_map'])} lane points, params {PARAMS}")
            ke.run_single_experiment(int(seq), PARAMS["min_segment_size"], PARAMS["knn_neighbors"],
                                     PARAMS["max_error_consecutive"], PARAMS["icp_error_threshold"],
                                     PARAMS["max_segment_size"], folder, data, name, lock)
            res = os.path.join(folder, "results", f"{seq}.csv")
            if not os.path.exists(res):
                print(f"[correct] ERROR: no result for {name} seq {seq}")
                rows.append((name, seq, None, None))
                continue
            rows.append((name, seq, data["ape_baseline"], read_csv(res)))

    print("\n[demo] APE-2D (evo, translation projected to XY, no alignment), metres")
    print(f"{'variant':<16}{'seq':>4}{'raw mean':>10}{'corr mean':>10}{'raw rmse':>10}{'corr rmse':>10}"
          f"{'paper raw':>11}{'paper ours':>11}")
    ok = True
    for name, seq, b, c in rows:
        pr = PAPER.get(seq, (float("nan"),) * 2) if name == "kiss_icp" else ("-", "-")
        if c is None:
            ok = False
            print(f"{name:<16}{seq:>4}  FAILED")
            continue
        print(f"{name:<16}{seq:>4}{b['mean']:>10.2f}{c['mean']:>10.2f}{b['rmse']:>10.2f}{c['rmse']:>10.2f}"
              f"{pr[0]:>11}{pr[1]:>11}")
        ok &= all(v == v and v < 1e4 for v in (c["mean"], c["rmse"]))
    print(f"[demo] RESULT: {'PASS' if ok and rows else 'FAIL'}")


if __name__ == "__main__":
    main()
