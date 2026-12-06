#!/usr/bin/env bash
# Headless demo: KISS-ICP odometry -> OSM lane map (Overpass + crdesigner + Lanelet2)
# -> osm_align OdomCorrector -> APE-2D before/after, compared with paper Table I.
# Env: SEQS (default "04 07"), DATA (default /data), BIAS (yaw bias deg/frame for the
# drifting variant, default 0.01)
set -eo pipefail
DATA=${DATA:-/data}
SEQS=${SEQS:-"04 07"}
BIAS=${BIAS:-0.01}
K=$DATA/kitti
OUT=$DATA/results
for s in $SEQS; do
  if [ ! -d "$K/sequences/$s/velodyne" ] || [ ! -f "$K/poses/$s.txt" ]; then
    echo "[demo] missing KITTI data for seq $s under $K (see docker/fetch_kitti.sh)"; echo "[demo] RESULT: FAIL"; exit 1
  fi
done
for s in $SEQS; do
  echo "=== [demo] seq $s: OSM map ==="
  python /osm_align/docker/build_osm_map.py "$K" "$s"
  echo "=== [demo] seq $s: KISS-ICP odometry ==="
  python /osm_align/docker/run_kiss_icp.py "$K" "$s" "$OUT/odom/kiss_icp" "$OUT/odom/kiss_icp_yawbias" "$BIAS" "$OUT/odom/gt_as_odom"
done
echo "=== [demo] OSM lane correction ==="
python /osm_align/docker/run_correction.py "$K" "$OUT/corrected" \
  kiss_icp="$OUT/odom/kiss_icp" kiss_icp_yawbias="$OUT/odom/kiss_icp_yawbias" \
  gt_as_odom="$OUT/odom/gt_as_odom" --seqs $SEQS
