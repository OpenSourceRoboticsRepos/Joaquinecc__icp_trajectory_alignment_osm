#!/usr/bin/env python3
"""Build the per-sequence OSM lane map expected by evaluation_test/kitti_experiments.py.

Computes a bounding box around the KITTI ground-truth trajectory (in the ENU frame used by
the repo: origin = kitti_utils.cordinta_dict[seq], heading = angle_dict[seq]), adds a margin,
and calls the upstream script/generate_map_utils.py (Overpass -> crdesigner -> Lanelet2 ->
<seq>_map_points.npz).  One small Overpass request per sequence; cached on disk.

usage: build_osm_map.py <kitti_base_dir> <seq> [margin_m]
"""
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import requests

import lanelet2
import numpy as np
import pykitti
from scipy.spatial.transform import Rotation

sys.path.insert(0, "/osm_align")
from osm_align.utils.kitti_utils import angle_dict, cordinta_dict  # noqa: E402


# Same query and patch as script/generate_map_utils.py. Done here because Overpass now answers
# "406 Not Acceptable" to the default python-requests User-Agent used upstream; when
# <name>_result.osm exists the upstream script skips its own download.
QUERY = """[timeout:180][out:xml][bbox:{},{},{},{}];
way[highway~"^(motorway|trunk|primary|secondary|tertiary|unclassified|residential|living_street)(_link)?$"];
(._;>;);
out meta qt;"""
ENDPOINTS = ["https://overpass-api.de/api/interpreter", "https://overpass.private.coffee/api/interpreter"]


def fetch_osm(bbox, path):
    if os.path.exists(path):
        return
    os.makedirs(os.path.dirname(path), exist_ok=True)
    q = QUERY.format(*bbox)
    for attempt in range(8):
        url = ENDPOINTS[attempt % len(ENDPOINTS)]
        try:
            r = requests.post(url, data=q.encode(), timeout=200, headers={
                "Content-Type": "text/plain; charset=UTF-8",
                "User-Agent": "osrr-replication/1.0 (research reproducibility test)"})
            root = ET.fromstring(r.content) if r.status_code == 200 else None
            if root is not None and root.find("way") is None:
                print(f"[map] Overpass {url}: no ways in answer (server error page?), retrying")
            elif root is not None:
                for tag in root.iter("tag"):
                    if tag.attrib.get("k") == "highway" and tag.attrib.get("v") == "unclassified":
                        tag.set("v", "residential")
                ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
                print(f"[map] Overpass ({url}): {len(r.content)} bytes, "
                      f"{len(root.findall('way'))} ways -> {path}")
                return
            else:
                print(f"[map] Overpass {url} HTTP {r.status_code}, retrying")
        except requests.RequestException as e:
            print(f"[map] Overpass {url} error {e}, retrying")
        time.sleep(20 + 10 * attempt)
    raise RuntimeError("Overpass download failed")


def main():
    base, seq = sys.argv[1], sys.argv[2]
    margin = float(sys.argv[3]) if len(sys.argv) > 3 else 150.0
    out_dir = os.path.join(base, "map", seq)
    npz = os.path.join(out_dir, f"{seq}_map_points.npz")
    if os.path.exists(npz):
        print(f"[map] {npz} exists, skipping")
        return
    odo = pykitti.odometry(base, seq)
    T = odo.calib.T_cam0_velo
    gt = np.array(odo.poses) @ T
    R = np.eye(4)
    R[:3, :3] = Rotation.from_euler("z", -angle_dict[seq], degrees=True).as_matrix()
    gt = R @ np.linalg.inv(gt[0]) @ gt
    xy = gt[:, :2, 3]
    lo, hi = xy.min(0) - margin, xy.max(0) + margin
    o = cordinta_dict[seq]
    proj = lanelet2.projection.UtmProjector(lanelet2.io.Origin(o["origin_lat"], o["origin_lon"]))
    sw = proj.reverse(lanelet2.core.BasicPoint3d(lo[0], lo[1], 0.0))
    ne = proj.reverse(lanelet2.core.BasicPoint3d(hi[0], hi[1], 0.0))
    bbox = [sw.lat, sw.lon, ne.lat, ne.lon]
    print(f"[map] seq {seq}: trajectory extent {hi - lo} m (with margin), bbox S W N E = {bbox}")
    fetch_osm(bbox, os.path.join(out_dir, f"{seq}_result.osm"))
    subprocess.run(
        [sys.executable, "/osm_align/script/generate_map_utils.py", "--name", seq,
         "--folder_output", out_dir, "--bbox", *map(str, bbox)],
        check=True,
        cwd=out_dir,  # crdesigner creates ./files (aerial image cache) in the cwd
    )
    d = np.load(npz)
    print(f"[map] seq {seq}: {d['points_lane_map'].shape[0]} lane centerline points -> {npz}")


if __name__ == "__main__":
    main()
