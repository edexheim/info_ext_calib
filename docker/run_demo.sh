#!/bin/bash
# Headless demo: online multi-camera extrinsic calibration on EuRoC (mounted at /data).
set -u
SEQS=${SEQS:-V1_02_medium}
OUT=${OUT:-/out}
mkdir -p "$OUT" /calibration/logs/timing
cd /calibration/build
# fresh session database
python3 ../scripts/clear_database.py euroc
rm -f /calibration/logs/euroc.txt
status=0
for s in $SEQS; do
  mav=/data/$s/mav0
  if [ ! -f "$mav/state_groundtruth_estimate0/data.csv" ]; then
    echo "[demo] missing $mav (run docker/fetch_euroc.sh)"; echo "[demo] RESULT: FAIL"; exit 1
  fi
  # sensor_opencv.yaml (README requirement) is generated into a writable copy of the cam dirs
  w=/tmp/euroc/$s/mav0; mkdir -p $w
  for c in cam0 cam1; do mkdir -p $w/$c; ln -sfn $mav/$c/data $w/$c/data; cp $mav/$c/data.csv $mav/$c/sensor.yaml $w/$c/; done
  ln -sfn $mav/state_groundtruth_estimate0 $w/state_groundtruth_estimate0
  python3 -I /calibration/docker/euroc_to_opencv.py $w
  echo "[demo] === calibrate euroc $s ==="
  start=$(date +%s)
  xvfb-run -a -s "-screen 0 1280x720x24" ./calibrate euroc $w/ 2>&1 | tee "$OUT/calibrate_$s.log"
  rc=${PIPESTATUS[0]}
  echo "[demo] $s: exit code $rc, $(( $(date +%s) - start )) s"
  [ $rc -eq 0 ] || status=1
done
cp -r /calibration/logs "$OUT/" 2>/dev/null; cp -r /calibration/database/euroc "$OUT/database_euroc" 2>/dev/null
python3 -I /calibration/docker/summarize.py "$OUT" $SEQS || status=1
[ $status -eq 0 ] && echo "[demo] RESULT: PASS" || echo "[demo] RESULT: FAIL"
