# fusion_obstacle — نسخهٔ نهایی بازیابی‌شده
# بازسازی کامل پکیج در ۱۴۰۳/۰۷/۱۲ با تمام پچ‌های نهایی

## ساختار
  src/     — تمام سورس‌ها (obstacle_detection.cpp نسخهٔ نهایی: جراحی خوشه + فیلتر حرکتی + لاگ‌های [CL]/[DET-GATES]/[SURGERY]/[MOTION])
  include/ — هدرها (ground_segmentation_fusion_ros.hpp دارای پچ lidar1/lidar2_stamp_shift_ms)
  config/  — obstacle_detection_final.yaml = کانفیگ نهایی (v4)
  launch/  — TF + سناریوی moving
  scripts/ — stamp_arrival_republisher.py (برای همگام‌سازی stamp سنسورها)

## نصب
  cd ~/ros2_ws/src
  cp -r <مسیر-extract>/fusion_obstacle_final fusion_obstacle
  cd ~/ros2_ws
  colcon build --packages-select fusion_obstacle
  source install/setup.bash

## اجرای سریع (سناریوی approach)
  # ترمینال ۱: bag
  ros2 bag play <bag> --clock --rate 0.8
  # ترمینال ۲: TF
  ros2 launch fusion_obstacle all_sensors_tf.launch_after.py
  # ترمینال ۳: republisher stamp
  python3 ~/ros2_ws/src/fusion_obstacle/scripts/stamp_arrival_republisher.py --ros-args -p use_sim_time:=true
  # ترمینال ۴: نود فیوژن (algorithm:=csf|gem|gpf)
  ros2 run fusion_obstacle ground_segmentation_fusion_node --ros-args \
      --params-file ~/ros2_ws/src/fusion_obstacle/config/obstacle_detection_final.yaml \
      -p use_sim_time:=true \
      -p lidar1_topic:=/fix/airy1/points -p lidar2_topic:=/fix/airy2/points \
      -p depth_topic:=/fix/camera/camera/depth/color/points
  # ترمینال ۵: ارزیابی (motion_start_time را با stamp_sync_check.py تنظیم کنید)
  ros2 run fusion_obstacle evaluation_node --ros-args -p use_sim_time:=true \
      -p experiment_id:=EXP_X -p scenario:=approach_05mps -p distance_m:=2.5 \
      -p approach_speed:=0.5 -p motion_start_time:=<t0>

## نتایج نهایی ثبت‌شده (سناریوی approach 0.5 m/s)
  پوشش پنجره: CSF 94% | GEM 92% | GPF 96%
  خطای برد ≤1.9m: CSF 5.6cm | GEM 3.8cm | GPF 4.4cm
  seg runtime: CSF 12.6ms | GEM 10.7ms | GPF 10.5ms
