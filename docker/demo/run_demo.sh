#!/bin/bash
# Runs in the container. A: recorded measurements, B: synthetic GNSS, C: live detectors (only with /bag mounted).
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
SEEDS="${SEEDS:-20}"
SHARE=/ws/install/extrinsic_sensor_calib/share/extrinsic_sensor_calib
fail=0
# Job control: every launch gets its own process group, so that stopping it also stops its nodes
set -m
stop() {
  kill -INT -- "-$1"
  wait "$1"
  if pgrep -f extrinsic_sensor_calib_node_ros2 > /dev/null; then echo "[demo] calibration node still running"; fail=1; fi
}

echo "== A: recorded camera/LiDAR/radar measurements of the authors"
ros2 launch /demo/headless.launch.xml > "$OUT_DIR/node_demo.log" 2>&1 &
pid=$!
python3 /demo/calib_demo.py demo || fail=1
stop "$pid"

echo "== B: synthetic GNSS on top of the real measurements ($SEEDS seeds)"
/ws/gnss_sim/build/gnss_sim /data/measurements_mucar3.bin "$SHARE/config/board_config.yaml" "$SEEDS" || fail=1

if [ -e /bag/metadata.yaml ]; then
  echo "== C: live detectors on the demo recording"
  ros2 launch /demo/headless.launch.xml live:=true > "$OUT_DIR/node_live.log" 2>&1 &
  pid=$!
  python3 /demo/calib_demo.py live || fail=1
  stop "$pid"
else
  echo "== C: skipped (mount the recording at /bag to run the live detectors)"
fi

if [ "$fail" = 0 ]; then echo "[demo] RESULT: PASS (all parts)"; else echo "[demo] RESULT: FAIL"; fi
exit "$fail"
