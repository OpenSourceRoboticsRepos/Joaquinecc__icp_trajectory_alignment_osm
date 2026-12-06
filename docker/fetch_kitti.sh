#!/usr/bin/env bash
# Fetch the public KITTI data needed by the demo into <dest>/kitti (odometry layout).
#   usage: fetch_kitti.sh <dest> [SEQ ...]      (supported: 04 07; default 04)
# Odometry GT poses + calib (2 MB) and the KITTI raw "sync" drive for the velodyne scans:
#   04 = 2011_09_30_drive_0016 frames 0-270  (zip 1.1 GB)
#   07 = 2011_09_30_drive_0027 frames 0-1100 (zip 4.4 GB)
set -e
DEST=${1:?dest}; shift; SEQS=${*:-04}
U=https://s3.eu-central-1.amazonaws.com/avg-kitti
mkdir -p "$DEST/dl" "$DEST/kitti/poses"
cd "$DEST/dl"
for z in data_odometry_poses.zip data_odometry_calib.zip; do [ -f $z ] || curl -fLO $U/$z; done
unzip -oq data_odometry_poses.zip; unzip -oq data_odometry_calib.zip
for s in $SEQS; do
  case $s in 04) d=2011_09_30_drive_0016; n=271;; 07) d=2011_09_30_drive_0027; n=1101;; *) echo "unsupported $s"; exit 1;; esac
  [ -f ${d}_sync.zip ] || curl -fLO $U/raw_data/$d/${d}_sync.zip
  unzip -oq ${d}_sync.zip "2011_09_30/${d}_sync/velodyne_points/data/*"
  mkdir -p "$DEST/kitti/sequences/$s/velodyne"
  cp dataset/sequences/$s/calib.txt dataset/sequences/$s/times.txt "$DEST/kitti/sequences/$s/"
  cp dataset/poses/$s.txt "$DEST/kitti/poses/"
  for i in $(seq 0 $((n-1))); do
    f=$(printf %010d $i).bin; cp 2011_09_30/${d}_sync/velodyne_points/data/$f "$DEST/kitti/sequences/$s/velodyne/$(printf %06d $i).bin"
  done
  echo "seq $s: $(ls "$DEST/kitti/sequences/$s/velodyne" | wc -l) scans"
done
