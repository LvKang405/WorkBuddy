#!/bin/bash
# FAST-Calib2 multi-scene RGB camera + LiDAR extrinsic calibration.
# Data: ~/catkin_ws/src/FAST-Calib2/calib_data/mult_scene/{mid,left,right}.{bag,png}
# Config: /root/qr_params_mult_scene.yaml (uses new camera_pinhole.yaml, distortion=0)
# Output: ~/catkin_ws/src/FAST-Calib2/output_mult_scene/

source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
WS=/root/catkin_ws/src/FAST-Calib2
DATA=$WS/calib_data/mult_scene
OUT=$WS/output_mult_scene
CFG=/root/qr_params_mult_scene.yaml
mkdir -p "$OUT" "$DATA/short"

echo "===== Step 0: Prepare short point-cloud bags (first 10s of each scene) ====="
python3 - << 'PY'
import rosbag, subprocess, os
d = '/root/catkin_ws/src/FAST-Calib2/calib_data/mult_scene'
out = os.path.join(d, 'short')
os.makedirs(out, exist_ok=True)
for name in ['mid', 'left', 'right']:
    src = os.path.join(d, name + '.bag')
    dst = os.path.join(out, name + '_10s.bag')
    if os.path.exists(dst) and os.path.getsize(dst) > 1000000:
        print(name, 'short bag already exists:', os.path.getsize(dst)//1048576, 'MB')
        continue
    b = rosbag.Bag(src)
    t0 = b.get_start_time()
    b.close()
    expr = "topic == '/livox/lidar' and t.to_sec() <= %.3f" % (t0 + 10.0)
    r = subprocess.run(['rosbag', 'filter', src, dst, expr], capture_output=True, text=True)
    print(name, 'filter rc=', r.returncode, 'size=', os.path.getsize(dst)//1048576 if os.path.exists(dst) else -1, 'MB')
    if r.returncode != 0:
        print(r.stderr[-400:])
PY

echo ""
echo "===== Step 1: LiDAR center extraction check (3 scenes) ====="
pkill -f roscore 2>/dev/null || true
sleep 1
roscore >/tmp/roscore_multiscene.log 2>&1 &
sleep 2
rosparam load "$CFG" /
rosparam set /output_path "$OUT"
for s in mid left right; do
  echo "--- $s ---"
  timeout 120 rosrun fast_calib lidar_center_test \
    "$DATA/short/${s}_10s.bag" /livox/lidar solid 2>&1 \
    | grep -E 'centers found|Geometry|Radius|max error|\[LiDAR Test\] (Raw|Sorted|Center)'
done
pkill -f roscore 2>/dev/null || true
sleep 1

echo ""
echo "===== Step 2: Single-scene calibration for each scene (append to circle_center_record.txt) ====="
# IMPORTANT: do NOT remove $OUT/circle_center_record.txt between scenes;
# multi_fast_calib reads the appended records from all scenes.
rm -f "$OUT/circle_center_record.txt" "$OUT/multi_calib_result.txt"
for s in mid left right; do
  echo "--- single scene: $s ---"
  timeout 90 roslaunch fast_calib calib.launch \
    config_file:="$CFG" \
    bag_path:="$DATA/short/${s}_10s.bag" \
    image_path:="$DATA/${s}.png" \
    output_path:="$OUT" \
    rviz:=false > /tmp/calib_${s}.log 2>&1
  echo "  exit=$?  records=$(grep -c '^time:' "$OUT/circle_center_record.txt" 2>/dev/null || echo 0)"
  cp "$OUT/qr_detect.png" "$OUT/qr_detect_${s}.png" 2>/dev/null || true
  cp "$OUT/single_calib_result.txt" "$OUT/single_calib_result_${s}.txt" 2>/dev/null || true
done

echo ""
echo "===== Step 3: Multi-scene joint calibration ====="
timeout 90 roslaunch fast_calib multi_calib.launch \
  config_file:="$CFG" \
  output_path:="$OUT" \
  rviz:=false > /tmp/multi_calib.log 2>&1
echo "  exit=$?"

echo ""
echo "===== Output files ====="
ls -lh "$OUT"
echo ""
echo "===== circle_center_record.txt ====="
cat "$OUT/circle_center_record.txt" 2>/dev/null
echo ""
echo "===== multi_calib_result.txt ====="
cat "$OUT/multi_calib_result.txt" 2>/dev/null || echo "NOT GENERATED (check /tmp/multi_calib.log)"
