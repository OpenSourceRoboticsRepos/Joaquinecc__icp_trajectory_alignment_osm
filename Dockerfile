# osm_align (icp_trajectory_alignment_osm) -- offline, CPU-only replication image.
#
# The paper's KITTI evaluation path (evaluation_test/kitti_experiments.py) is pure Python:
# OdomCorrector (osm_align/core) + lanelet2 + evo + pykitti. The ROS 2 nodes / launch
# file are NOT needed for it and are not built here (they also need LiODOM and an
# Inertial Labs driver that are not public).
#
# Build:
#   docker build --progress=plain -t osrr/joaquinecc__icp_trajectory_alignment_osm:demo .
#
# Data layout expected under /data (mount read-write, it caches odometry and maps):
#   /data/kitti/sequences/<SEQ>/{velodyne/*.bin,calib.txt,times.txt}   (KITTI odometry)
#   /data/kitti/poses/<SEQ>.txt                                         (KITTI GT poses)
#   docker/fetch_kitti.sh can download a subset (seq 04 = 1.1 GB raw zip, seq 07 = 4.4 GB).
#
# Run the demo (KISS-ICP odometry -> OSM map via Overpass -> OSM lane correction -> APE):
#   docker run --rm --name osrr_osmalign -v /path/to/scratch:/data \
#       osrr/joaquinecc__icp_trajectory_alignment_osm:demo            # default: SEQS="04 07"
#   docker run --rm -e SEQS=07 -v /path/to/scratch:/data osrr/...:demo
#
# Prints a per-sequence table (raw vs corrected APE-2D mean / RMSE, paper Table I values)
# and a final line "[demo] RESULT: PASS|FAIL".

FROM python:3.10-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1 MPLBACKEND=Agg PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential curl unzip ca-certificates libgl1 libglib2.0-0 libgomp1 \
    && rm -rf /var/lib/apt/lists/*

# lanelet2 (PyPI wheels), evo, pykitti, KISS-ICP (open LiDAR odometry used as backend in the
# paper's Table I), CommonRoad Scenario Designer (crdesigner CLI, used by script/generate_map_utils.py)
RUN pip install "numpy<2" scipy requests tqdm lanelet2 evo pykitti opencv-python-headless kiss-icp \
        commonroad-scenario-designer
# crdesigner CLI fixes: it imports commonroad_sumo -> libsumo (libXrender) and PyQt6 (EGL, dbus,
# fontconfig, xkbcommon) even for headless conversions; typer 0.9 breaks with click >= 8.2
# ("Secondary flag is not valid for non-boolean flag").
RUN apt-get update && apt-get install -y --no-install-recommends libxrender1 libxext6 libsm6 \
        libegl1 libdbus-1-3 libfontconfig1 libfreetype6 libxkbcommon0 \
    && rm -rf /var/lib/apt/lists/* && pip install "click<8.2"
ENV QT_QPA_PLATFORM=offscreen

COPY . /osm_align
WORKDIR /osm_align
RUN chmod +x docker/*.sh

ENV SEQS="04 07"
CMD ["/osm_align/docker/run_demo.sh"]
