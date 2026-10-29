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
# ⚠️ بازبینی با خروجی ۳ اجرا (EXP_MOVING_002): حرکت واقعی از حدود ۳۹۳٫۰ شروع می‌شود (نه ۳۸۷٫۰):
# مارکر ثابت (−1.48, 3.07) از t≈393.0 شروع به جابه‌جایی می‌کند و تا ≈398.1 می‌رسد به x=+0.49.
START_TIME     = 1790342393.0
APPROACH_SPEED = 0.5      # [m/s] باید با --vx فیک‌ادومتری یکی باشد
# ⚠️ فاصلهٔ اولیهٔ مانع در لحظهٔ START_TIME [m]. -1 = ارزیابی فاصله غیرفعال.
# هدف واقعاً روی محور −x است (z≈0.04، y≈+0.1..0.3) و در t≈393.2 در x≈−2.9..−3.0 دیده می‌شود.
# مقدار ۲٫۸۵ از فیت ترک هدف در ۳ اجرا آمده؛ با متر اندازه‌گیری شده واقعی جایگزین کنید.
DISTANCE_M     = 2.85
# پروفایل واقعی سرعت: ربات با این شتاب [m/s²] از 0 به APPROACH_SPEED می‌رسد.
# 0.0 = پرش آنی (مدل قدیمی، سرعت ثابت). از odom/cmd_vel واقعی یا مشاهده تخمین بزنید.
# از جابه‌جایی مارکر ثابت: سرعت ≈0.06→0.17→0.3→0.52 m/s در ~۱٫۹ s (شتاب ≈0.27) سپس ≈0.5 m/s.
APPROACH_ACCEL = 0.27
# ⚠️ فاصلهٔ توقف واقعی ربات تا مانع [m]؛ −1 = بدون مدل توقف (expected از 0.1 m پایین‌تر
# هدف را non-evaluable می‌کند). اگر ربات مثلاً در 0.5 m می‌ایستد حتماً مقدار دهید.
# مجموع جابه‌جایی صحنه ≈۲٫۰ m؛ پس ربات حدود d0−2.0 ≈ 0.85–0.9 m مانده می‌ایستد (تخمین؛ با متر چک کنید).
STOP_DISTANCE_M = 0.9
EXPERIMENT_ID  = 'EXP_MOVING_002'
# جهت هدف در base_link: 0 = روی +x، 180 = روی −x. در این داده هدف روی −x است
# (قبلاً 0 بود و ارزیابی هدف را سمت اشتباه می‌جست).
EXPECTED_ANGLE_DEG = 180.0
# True = برای هر فریم قابل‌ارزیابی ابر نقاط اطراف هدف را در <exp_dir>/target_clouds/ ذخیره کن
# (برای بازبینی اینکه هدف ground شده / حذف شده / اصلاً نقطه ندارد). بعد از تحلیل False کنید.
DUMP_TARGET_CLOUD = True
ALGORITHM      = 'csf'

# ── ROI ارزیابی (پروتکل §۱ — باید برای همهٔ آزمایش‌ها یکسان باشد) ────────
ROI_MIN_RANGE = 0.30      # [m]
ROI_MAX_RANGE = 12.0      # [m]  — باید با max_range نود فیوژن یکی باشد
ROI_MIN_ANGLE = -180.0    # [deg]
ROI_MAX_ANGLE =  180.0    # [deg]
ROI_MIN_Z     = -0.50     # [m]
ROI_MAX_Z     =  2.00     # [m]
# راهروی عرضی حول مسیر ربات: فقط |y| ≤ w در ROI حساب می‌شود (FP بیرون از مسیر شمرده نمی‌شود).
# −1 = خاموش (کل ۳۶۰°). برای همهٔ الگوریتم‌ها باید یکسان باشد.
ROI_MAX_ABS_Y = -1.0      # [m]
MATCH_TOL_M   = 0.50      # [m] حداکثر خطای 3D تطبیق کاندید با هدف
CONFIRM_FRAMES = 2        # پنجرهٔ تأیید زمانی (باید ≥ min_track_hits نود پردازش)

# ── اهداف مورد انتظار (برای چند جسم؛ هدف اصلی = distance_m روی محور x) ──
# مثال: جسم دوم در ۵۵ درجه چپ، فاصلهٔ نامینال ۴ متر:
# EXTRA_TARGET_ANGLES = [55.0]
# EXTRA_TARGET_DISTANCES = [4.0]
EXTRA_TARGET_ANGLES    = []   # [deg]
EXTRA_TARGET_DISTANCES = []   # [m]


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
        #    (مستندات کامل: docs/MOTION_COMPENSATION_DECISION.md)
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
                # الگوریتم فیوژن باید با برچسب نود ارزیابی یکی باشد (قبلاً فقط از YAML = csf می‌آمد)
                {'algorithm': ALGORITHM},
                {'use_sim_time': True},
            ],
            output='screen'),

        # ۵) نود ارزیابی (ROI + Detection/FP metrics)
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
                'approach_accel': APPROACH_ACCEL,
                'dump_target_cloud': DUMP_TARGET_CLOUD,
                'expected_stop_distance_m': STOP_DISTANCE_M,
                'roi_max_abs_y_m': ROI_MAX_ABS_Y,
                'motion_start_time': START_TIME,
                # ROI (پروتکل §۱)
                'roi_min_range': ROI_MIN_RANGE,
                'roi_max_range': ROI_MAX_RANGE,
                'roi_min_angle_deg': ROI_MIN_ANGLE,
                'roi_max_angle_deg': ROI_MAX_ANGLE,
                'roi_min_z': ROI_MIN_Z,
                'roi_max_z': ROI_MAX_Z,
                # تطبیق (پروتکل §۲)
                'match_tolerance_m': MATCH_TOL_M,
                'confirmation_frames': CONFIRM_FRAMES,
                'expected_angle_deg': EXPECTED_ANGLE_DEG,
                'use_sim_time': True,
                # لیست خالی در launch خطا می‌دهد (tuple)؛ فقط وقتی پر است پاس داده می‌شود
                **({'extra_target_angles_deg': [float(v) for v in EXTRA_TARGET_ANGLES],
                    'extra_target_distances_m': [float(v) for v in EXTRA_TARGET_DISTANCES]}
                   if EXTRA_TARGET_ANGLES else {}),
            }],
            output='screen'),
    ])
