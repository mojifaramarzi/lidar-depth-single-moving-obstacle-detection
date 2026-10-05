# moving_experiment.launch.py — اجرای کامل سناریوی approach با یک دستور
# ⚠️ مقادیر بخش «تنظیمات آزمایش» را با موارد واقعی جایگزین کنید.
#
# اجرا:
#   ros2 bag play <bag> --clock          ← bag جدا، بدون --loop
#   ros2 launch fusion_obstacle moving_experiment.launch.py
#
# پیش‌فرض‌های فرضی (در صورت متفاوت بودن، اصلاح کنید):
#   - fake_odom_publisher.py تبدیل odom → base_link را منتشر می‌کند (برای جبران حرکت)
#   - نام پکیج و executable نود ارزیابی: fusion_obstacle / evaluation_node
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

TF_LAUNCH = os.path.expanduser('~/ros2_ws/src/fusion_obstacle/launch/all_sensors_tf.launch_after.py')
CONFIG    = os.path.expanduser('~/ros2_ws/src/fusion_obstacle/config/obstacle_detection_moving.yaml')
FAKE_ODOM = os.path.expanduser('~/ros2_ws/fake_odom_publisher.py')
DOCTOR    = os.path.expanduser('~/ros2_ws/stamp_doctor.py')

# ── تنظیمات آزمایش ─────────────────────────────────────────────────────
# زمان شروع حرکت ربات در دامنهٔ /clock bag (با stamp_sync_check روی /fix/* چک کنید).
# همین مقدار به نود ارزیابی هم داده می‌شود تا expected(t) = d0 − v·(t − START_TIME) درست باشد.
START_TIME     = 1790342387.0
APPROACH_SPEED = 0.5      # [m/s] باید با --vx فیک‌ادومتری یکی باشد
# ⚠️ فاصلهٔ اولیهٔ مانع در لحظهٔ START_TIME [m]. -1 = ارزیابی فاصله غیرفعال.
DISTANCE_M     = 2.50
EXPERIMENT_ID  = 'EXP_MOVING_002'
ALGORITHM      = 'csf'


def generate_launch_description():
    return LaunchDescription([
        # ۱) TFهای ساکن سنسورها
        IncludeLaunchDescription(PythonLaunchDescriptionSource(TF_LAUNCH)),

        # ۲) odom مصنوعی (0.5 m/s روی x) — odom → base_link
        ExecuteProcess(cmd=[
            'python3', FAKE_ODOM,
            '--vx', str(APPROACH_SPEED), '--axis', 'x',
            '--start-time', str(START_TIME),
            '--ros-args', '-p', 'use_sim_time:=true']),

        # ۳) نرمال‌ساز stampها به دامنهٔ /clock (حل مشکل ساعت‌های متفاوت داخل bag)
        #    ⚠️ اگر stamp_doctor stamp را با «زمان دریافت» جایگزین می‌کند، در YAML
        #    motion_compensation را false کنید؛ در غیر این صورت جبران حرکت خطا اضافه می‌کند.
        ExecuteProcess(cmd=[
            'python3', DOCTOR,
            '/airy1/points', '/airy2/points', '/camera/camera/depth/color/points',
            '--ros-args', '-p', 'use_sim_time:=true']),

        # ۴) نود فیوژن روی topicهای اصلاح‌شده (motion_compensation و fixed_frame از YAML)
        Node(
            package='fusion_obstacle',
            executable='ground_segmentation_fusion_node',
            parameters=[
                CONFIG,
                {'lidar1_topic': '/fix/airy1/points'},
                {'lidar2_topic': '/fix/airy2/points'},
                {'depth_topic': '/fix/camera/camera/depth/color/points'},
                {'depth_stamp_shift_ms': 0.0},
                {'use_sim_time': True},
            ],
            output='screen'),

        # ۵) نود ارزیابی
        Node(
            package='fusion_obstacle',
            executable='evaluation_node',
            parameters=[{
                'algorithm': ALGORITHM,
                'experiment_id': EXPERIMENT_ID,
                'sensor': 'fusion_2lidar_1depth',
                'scenario': 'approach_05mps',
                'distance_m': DISTANCE_M,
                'approach_speed': APPROACH_SPEED,
                'motion_start_time': START_TIME,
                'use_sim_time': True,
            }],
            output='screen'),
    ])
