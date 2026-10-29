#include "evaluation_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <pcl/io/pcd_io.h>
#include <sstream>

// حداکثر سن پیام در بافر قبل از پاک شدن [s]
static constexpr double kBufferKeepSec = 5.0;

static double nowWallSec()
{
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

EvaluationNode::EvaluationNode()
    : Node("evaluation_node")
{
    // ── پارامترها ──────────────────────────────────────────────────────────
    declare_parameter("algorithm",    std::string(""));
    declare_parameter("experiment_id", std::string("EXP_UNKNOWN"));
    declare_parameter("output_dir",    std::string("~/experiment_results"));
    declare_parameter("input_topic",    std::string("/fused_cloud"));
    declare_parameter("ground_topic",   std::string("/ground_cloud"));
    declare_parameter("obstacle_topic", std::string("/obstacle_cloud"));
    declare_parameter("markers_topic",  std::string("/obstacle_markers"));
    declare_parameter("sync_tolerance", 0.05);
    // APPROACH: فاصلهٔ اولیهٔ مانع از ربات در لحظهٔ شروع حرکت [m]
    // STATIC  : فاصلهٔ nominal ثابت (−1 = نامشخص)
    declare_parameter("distance_m", -1.0);
    declare_parameter("approach_speed", 0.0);   // [m/s] سرعت ربات (0 = ثابت، رفتار قبلی)
    declare_parameter("motion_start_time", -1.0);  // [s] شروع حرکت (همان START_TIME فایل launch)
    declare_parameter("sensor", std::string(""));
    declare_parameter("scenario", std::string(""));
    declare_parameter("seg_runtime_topic", std::string("/seg_runtime_ms"));
    declare_parameter("pipeline_runtime_topic", std::string("/pipeline_runtime_ms"));
    // دورهٔ نامی فریم ورودی؛ فاصلهٔ stamp بزرگ‌تر از ۱٫۵ برابر آن = فریم(های) گمشده
    declare_parameter("frame_period_s", 0.10);
    // پروفایل سرعت ذوزنقه‌ای: ربات با این شتاب از 0 به approach_speed می‌رسد (0 = پرش آنی)
    declare_parameter("approach_accel", 0.0);
    // ذخیرهٔ ابر نقاط اطراف هدف مورد انتظار در هر فریم قابل‌ارزیابی (<exp_dir>/target_clouds/*.pcd)
    // intensity: 0 = ground، 1 = obstacle. برای دیدن اینکه هدف ground شده، حذف شده یا اصلاً نقطه ندارد.
    declare_parameter("dump_target_cloud", false);
    declare_parameter("dump_window_m", 1.5);
    // راهروی عرضی ROI حول مسیر ربات [m]؛ ≤0 = خاموش (کل ±زاویه‌ها)
    declare_parameter("roi_max_abs_y_m", -1.0);
    // جعبهٔ حذف از ROI [xmin,xmax,ymin,ymax,zmin,zmax]؛ خالی = خاموش
    declare_parameter("roi_exclude_box", std::vector<double>{});
    declare_parameter("use_x_distance", false);   // true = فاصله فقط روی محور x (نه hypot)

    // ── ROI (پروتکل §۱) ────────────────────────────────────────────────────
    declare_parameter("roi_min_range", 0.30);       // [m]
    declare_parameter("roi_max_range", 12.0);       // [m]
    declare_parameter("roi_min_angle_deg", -180.0);
    declare_parameter("roi_max_angle_deg",  180.0);
    declare_parameter("roi_min_z", -0.50);          // [m]
    declare_parameter("roi_max_z",  2.00);          // [m]

    // ── معیار تطبیق (پروتکل §۲) ────────────────────────────────────────────
    declare_parameter("match_tolerance_m", 0.50);   // [m] حداکثر خطای XY تطبیق
    declare_parameter("match_max_dz_m", 0.60);      // [m] حداکثر اختلاف z مرکز جعبه
    declare_parameter("expected_target_z_m", 0.30); // [m] ارتفاع مورد انتظار مرکز جعبه
    declare_parameter("expected_stop_distance_m", -1.0); // [m] فاصلهٔ توقف ربات در approach (−1=غیرفعال)
    declare_parameter("confirmation_frames", 2);    // پنجرهٔ تأیید زمانی [فریم]
    declare_parameter("debug_match", false);        // لاگ تشخیصی تطبیق (دورهٔ دیباگ)
    declare_parameter("include_coasted", false);    // ترک‌های coasted هم «تشخیص» حساب شوند
    declare_parameter("expected_angle_deg", 0.0);   // سمت هدف اصلی [deg]
    declare_parameter("extra_target_angles_deg",
                      std::vector<double>{});       // اهداف اضافه: سمت‌ها [deg]
    declare_parameter("extra_target_distances_m",
                      std::vector<double>{});       // اهداف اضافه: فاصله‌های نامینال [m]

    get_parameter("algorithm",     algorithm_);
    get_parameter("experiment_id", experiment_id_);
    get_parameter("output_dir",    output_dir_);
    get_parameter("input_topic",    input_topic_);
    get_parameter("ground_topic",   ground_topic_);
    get_parameter("obstacle_topic", obstacle_topic_);
    get_parameter("markers_topic",  markers_topic_);
    get_parameter("sync_tolerance", sync_tol_);
    get_parameter("distance_m", distance_m_);
    get_parameter("approach_speed", approach_speed_);
    get_parameter("motion_start_time", motion_start_time_);
    get_parameter("sensor", sensor_);
    get_parameter("scenario", scenario_);
    std::string seg_rt_topic;
    get_parameter("seg_runtime_topic", seg_rt_topic);
    std::string pipeline_rt_topic;
    get_parameter("pipeline_runtime_topic", pipeline_rt_topic);
    get_parameter("frame_period_s", frame_period_s_);
    get_parameter("approach_accel", approach_accel_);
    get_parameter("dump_target_cloud", dump_target_cloud_);
    get_parameter("dump_window_m", dump_window_m_);
    get_parameter("roi_max_abs_y_m", roi_max_abs_y_);
    get_parameter("roi_exclude_box", roi_exclude_box_);
    if (!roi_exclude_box_.empty() && roi_exclude_box_.size() != 6) {
        RCLCPP_WARN(get_logger(), "roi_exclude_box باید ۶ مقدار داشته باشد؛ نادیده گرفته شد");
        roi_exclude_box_.clear();
    }
    if (frame_period_s_ <= 1e-3) frame_period_s_ = 0.10;
    get_parameter("use_x_distance", use_x_distance_);

    get_parameter("roi_min_range", roi_min_range_);
    get_parameter("roi_max_range", roi_max_range_);
    get_parameter("roi_min_angle_deg", roi_min_angle_deg_);
    get_parameter("roi_max_angle_deg", roi_max_angle_deg_);
    get_parameter("roi_min_z", roi_min_z_);
    get_parameter("roi_max_z", roi_max_z_);

    get_parameter("match_tolerance_m", match_tolerance_m_);
    get_parameter("match_max_dz_m", match_max_dz_m_);
    get_parameter("expected_target_z_m", expected_target_z_m_);
    get_parameter("expected_stop_distance_m", expected_stop_distance_m_);
    get_parameter("confirmation_frames", confirmation_frames_);
    get_parameter("debug_match", debug_match_);
    get_parameter("include_coasted", include_coasted_);
    get_parameter("expected_angle_deg", expected_angle_deg_);
    get_parameter("extra_target_angles_deg", extra_target_angles_deg_);
    get_parameter("extra_target_distances_m", extra_target_distances_m_);

    // ── ساخت فهرست اهداف مورد انتظار ───────────────────────────────────────
    // هدف ۰: همیشه وجود دارد (زاویه expected_angle_deg، فاصله distance_m_)
    if (distance_m_ != -1.0) {
        targets_.push_back(ExpectedTarget{expected_angle_deg_, distance_m_});
    }
    // اهداف اضافه: آرایه‌ها باید هم‌طول باشند
    const size_t n_extra = std::min(extra_target_angles_deg_.size(),
                                    extra_target_distances_m_.size());
    for (size_t i = 0; i < n_extra; ++i) {
        if (extra_target_distances_m_[i] <= 0.0) continue;
        targets_.push_back(ExpectedTarget{extra_target_angles_deg_[i],
                                          extra_target_distances_m_[i]});
    }
    if (extra_target_angles_deg_.size() != extra_target_distances_m_.size()) {
        RCLCPP_WARN(get_logger(),
            "extra_target_angles_deg (%zu) != extra_target_distances_m (%zu) — "
            "به تعداد کوچک‌تر اضافه شد.",
            extra_target_angles_deg_.size(), extra_target_distances_m_.size());
    }
    target_match_windows_.resize(targets_.size());

    // ── باز کردن ~ در مسیرها (bash داخل -p آن را باز نمی‌کند) ─────────────
    auto expandTilde = [](std::string path) {
        if (!path.empty() && path[0] == '~') {
            const char* home = std::getenv("HOME");
            if (home) path = std::string(home) + path.substr(1);
        }
        return path;
    };
    output_dir_ = expandTilde(output_dir_);

    RCLCPP_INFO(get_logger(), "================================================");
    RCLCPP_INFO(get_logger(), "  Evaluation Node v2.1 (XY-match + dz-gate + stop-model)");
    RCLCPP_INFO(get_logger(), "  Build check: if you do NOT see 'v2.1' above, the new binary is NOT running!");
    RCLCPP_INFO(get_logger(), "  Experiment : %s", experiment_id_.c_str());
    if (approach_speed_ > 1e-6) {
        RCLCPP_INFO(get_logger(), "  Scenario   : APPROACH (robot speed = %.2f m/s)", approach_speed_);
        RCLCPP_INFO(get_logger(), "  Initial dist: %.2f m (expected(t) = d0 - v*t)", distance_m_);
        if (motion_start_time_ >= 0.0)
            RCLCPP_INFO(get_logger(), "  Motion start: t0 = %.3f s (parameter)", motion_start_time_);
        else
            RCLCPP_WARN(get_logger(), "  motion_start_time not set: t0 = first input frame "
                                      "(expected distance may be offset)");
    } else {
        RCLCPP_INFO(get_logger(), "  Scenario   : STATIC");
    }
    RCLCPP_INFO(get_logger(), "  Targets    : %zu expected", targets_.size());
    for (size_t i = 0; i < targets_.size(); ++i) {
        RCLCPP_INFO(get_logger(), "    [%zu] angle=%.1f deg  d0=%.2f m",
                    i, targets_[i].angle_deg, targets_[i].d0_m);
    }
    printRoiConfig();
    RCLCPP_INFO(get_logger(), "  Match tol  : %.2f m (XY)  dz gate: %.2f m  target z: %.2f m",
                match_tolerance_m_, match_max_dz_m_, expected_target_z_m_);
    if (expected_stop_distance_m_ >= 0.0)
        RCLCPP_INFO(get_logger(), "  Stop model : robot stops at %.2f m", expected_stop_distance_m_);
    RCLCPP_INFO(get_logger(), "  Confirmation: %d frame(s)   Include coasted: %d",
                confirmation_frames_, (int)include_coasted_);
    RCLCPP_INFO(get_logger(), "  Topics     : in=%s ground=%s obstacle=%s markers=%s",
        input_topic_.c_str(), ground_topic_.c_str(),
        obstacle_topic_.c_str(), markers_topic_.c_str());
    RCLCPP_INFO(get_logger(), "================================================");

    openCsvFiles();

    // ── Subscriber ها ──────────────────────────────────────────────────────
    sub_input_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, rclcpp::QoS(50),
        std::bind(&EvaluationNode::inputCallback, this, std::placeholders::_1));
    sub_ground_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        ground_topic_, rclcpp::QoS(50),
        std::bind(&EvaluationNode::groundCallback, this, std::placeholders::_1));
    sub_obstacle_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        obstacle_topic_, rclcpp::QoS(50),
        std::bind(&EvaluationNode::obstacleCallback, this, std::placeholders::_1));
    sub_markers_ = create_subscription<visualization_msgs::msg::MarkerArray>(
        markers_topic_, rclcpp::QoS(50),
        std::bind(&EvaluationNode::markersCallback, this, std::placeholders::_1));
    sub_seg_rt_ = create_subscription<std_msgs::msg::Float64>(
        seg_rt_topic, rclcpp::QoS(100),
        std::bind(&EvaluationNode::segRuntimeCallback, this, std::placeholders::_1));
    sub_pipeline_rt_ = create_subscription<std_msgs::msg::Float64>(
        pipeline_rt_topic, rclcpp::QoS(100),
        std::bind(&EvaluationNode::pipelineRuntimeCallback, this, std::placeholders::_1));
}

// ═══════════════════════════════════════════════════════════════════════════
//  چاپ پیکربندی ROI (پروتکل §۱ — باید در گزارش بازتولید شود)
// ═══════════════════════════════════════════════════════════════════════════
void EvaluationNode::printRoiConfig() const
{
    RCLCPP_INFO(get_logger(), "  ROI        : range [%.2f, %.2f] m | angle [%.1f, %.1f] deg "
                              "| z [%.2f, %.2f] m",
                roi_min_range_, roi_max_range_,
                roi_min_angle_deg_, roi_max_angle_deg_,
                roi_min_z_, roi_max_z_);
    if (roi_max_abs_y_ > 0.0)
        RCLCPP_INFO(get_logger(), "  ROI corridor: |y| <= %.2f m", roi_max_abs_y_);
    if (roi_exclude_box_.size() == 6)
        RCLCPP_INFO(get_logger(), "  ROI exclude box: x[%.2f,%.2f] y[%.2f,%.2f] z[%.2f,%.2f]",
                    roi_exclude_box_[0], roi_exclude_box_[1], roi_exclude_box_[2],
                    roi_exclude_box_[3], roi_exclude_box_[4], roi_exclude_box_[5]);
    if (approach_accel_ > 1e-6)
        RCLCPP_INFO(get_logger(), "  Speed profile: trapezoid, accel = %.2f m/s^2", approach_accel_);
}

// ═══════════════════════════════════════════════════════════════════════════
//  ابزارهای ROI
// ═══════════════════════════════════════════════════════════════════════════
double EvaluationNode::pointRange(double x, double y)
{
    return std::hypot(x, y);
}

double EvaluationNode::pointAngleDeg(double x, double y)
{
    return std::atan2(y, x) * 180.0 / M_PI;   // 0 = محور +x (جلو)، + = چپ/CCW
}

bool EvaluationNode::markerInRoi(double x, double y, double z,
                                 double min_r, double max_r,
                                 double min_ang_deg, double max_ang_deg,
                                 double min_z, double max_z)
{
    const double r   = pointRange(x, y);
    const double ang = pointAngleDeg(x, y);
    if (r < min_r || r > max_r) return false;
    if (ang < min_ang_deg || ang > max_ang_deg) return false;
    if (z < min_z || z > max_z) return false;
    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
//  باز کردن فایل‌های CSV خروجی
// ═══════════════════════════════════════════════════════════════════════════
void EvaluationNode::openCsvFiles()
{
    exp_dir_ = output_dir_ + "/" + experiment_id_;
    std::filesystem::create_directories(exp_dir_);

    // ── فایل جامع نتایج (یک ردیف به ازای هر آزمایش) ────────────────────────
    // v2: ستون‌های جدید (فریم‌های گمشده، e2e، pipeline) → فایل جدا تا با جدول قدیمی قاطی نشود
    const std::string table_path = output_dir_ + "/results_table_v2.csv";
    table_header_written_ = std::filesystem::exists(table_path);
    f_summary_.open(table_path, std::ios::app);

    f_frames_.open(exp_dir_ + "/frames.csv");
    // raw_fp_points = تاپیک /obstacle_cloud (نقاط obstacle «قبل از خوشه‌بندی»)
    // محدود به ROI؛ n_in_roi/n_matched/n_fp معیارهای مارکری پروتکل §۲-§۳
    f_frames_ << "stamp_sec,n_input,n_ground,n_obstacle,raw_fp_points,"
                 "n_detections,n_in_roi,n_matched,n_fp,latency_ms,"
                 "expected_distance_m,det_range_m,range_err_m,"
                 "cand_x,cand_y,cand_z,dxy_to_target,dz_to_target,"
                 "frames_missed_before,n_markers,"
                 "marker0_x,marker0_y,marker0_z,marker1_x,marker1_y,marker1_z,"
                 "marker2_x,marker2_y,marker2_z\n";

    f_timing_.open(exp_dir_ + "/timing.csv");
    f_timing_ << "stamp_sec,pipeline_latency_ms\n";

    files_open_ = true;
    RCLCPP_INFO(get_logger(), "[EVAL] خروجی‌ها در: %s", exp_dir_.c_str());
}

// ═══════════════════════════════════════════════════════════════════════════
//  Callback ها
// ═══════════════════════════════════════════════════════════════════════════
void EvaluationNode::inputCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    InputArrival a;
    a.id          = next_arrival_id_++;
    a.stamp       = rclcpp::Time(msg->header.stamp);
    a.msg         = *msg;
    a.arrival_sec = nowWallSec();
    // پخش مجدد bag (زمان به عقب پرید): بافرها را پاک کن تا فریم‌های دور قبلی با
    // stamp مشابه جفت نشوند (باعث latency منفی −26 s و آمار مخلوط می‌شد).
    const double in_sec = a.stamp.seconds();
    if (last_input_stamp_sec_ >= 0.0 && in_sec < last_input_stamp_sec_ - 2.0) {
        bag_restarts_++;
        RCLCPP_WARN(get_logger(),
            "[EVAL] زمان bag %.1f s به عقب برگشت (پخش مجدد #%ld). بافرها پاک شدند؛ "
            "آمار این اجرا چند پخش را مخلوط می‌کند — بهتر است نود را برای هر پخش دوباره راه بیندازید.",
            last_input_stamp_sec_ - in_sec, bag_restarts_);
        input_arrivals_.clear();
        ground_buf_.clear();
        obstacle_buf_.clear();
        markers_buf_.clear();
        processed_ids_.clear();
        last_stamp_sec_ = -1.0;
    }
    last_input_stamp_sec_ = in_sec;
    input_arrivals_.push_back(std::move(a));
    tryProcessFrame();
}

void EvaluationNode::groundCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    Timed<sensor_msgs::msg::PointCloud2> t;
    t.msg         = *msg;
    t.arrival_sec = nowWallSec();
    ground_buf_[rclcpp::Time(msg->header.stamp)] = std::move(t);
    tryProcessFrame();
}

void EvaluationNode::obstacleCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    Timed<sensor_msgs::msg::PointCloud2> t;
    t.msg         = *msg;
    t.arrival_sec = nowWallSec();
    obstacle_buf_[rclcpp::Time(msg->header.stamp)] = std::move(t);
    tryProcessFrame();
}

void EvaluationNode::markersCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
{
    // نکته: مارکر DELETEALL در نود پردازش stamp صفر دارد و معمولاً اول آرایه
    // است؛ جدیدترین stamp غیرصفر را انتخاب می‌کنیم.
    rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
    for (const auto& mk : msg->markers) {
        const rclcpp::Time t(mk.header.stamp);
        if (t > stamp) stamp = t;
    }
    if (stamp.nanoseconds() == 0) return;

    Timed<visualization_msgs::msg::MarkerArray> t;
    t.msg         = *msg;
    t.arrival_sec = nowWallSec();
    markers_buf_[stamp] = std::move(t);
    tryProcessFrame();
}

void EvaluationNode::segRuntimeCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
    if (std::isfinite(msg->data) && msg->data >= 0.0) seg_rt_ms_vec_.push_back(msg->data);
}

void EvaluationNode::pipelineRuntimeCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
    if (std::isfinite(msg->data) && msg->data >= 0.0) pipeline_ms_vec_.push_back(msg->data);
}

// ═══════════════════════════════════════════════════════════════════════════
//  مدل هدف: موقعیت مورد انتظار و قابل‌ارزیابی بودن در لحظهٔ t
//  (یک تعریف مشترک برای ارزیابی فریم و برای شمارش فریم‌های گمشده)
// ═══════════════════════════════════════════════════════════════════════════
double EvaluationNode::motionStartSec(double fallback_stamp) const
{
    if (motion_start_time_ >= 0.0) return motion_start_time_;
    return first_input_stamp_sec_ >= 0.0 ? first_input_stamp_sec_ : fallback_stamp;
}

double EvaluationNode::expectedDistanceAt(size_t i, double t_sec) const
{
    if (approach_speed_ <= 1e-6) return targets_[i].d0_m;      // STATIC
    const double elapsed = std::max(0.0, t_sec - motionStartSec(t_sec));
    // مسافت طی‌شدهٔ ربات: شتاب ثابت تا سرعت نامی، سپس سرعت ثابت
    double travelled = approach_speed_ * elapsed;
    if (approach_accel_ > 1e-6) {
        const double t_acc = approach_speed_ / approach_accel_;
        travelled = (elapsed < t_acc)
            ? 0.5 * approach_accel_ * elapsed * elapsed
            : 0.5 * approach_speed_ * t_acc + approach_speed_ * (elapsed - t_acc);
    }
    double d = targets_[i].d0_m - travelled;
    // مدل توقف: ربات واقعی متوقف است ولی odom فیک ادامه می‌دهد
    if (expected_stop_distance_m_ >= 0.0 && d < expected_stop_distance_m_)
        d = expected_stop_distance_m_;
    return std::max(0.0, d);
}

bool EvaluationNode::anyTargetEvaluableAt(double t_sec) const
{
    for (size_t i = 0; i < targets_.size(); ++i) {
        if (approach_speed_ <= 1e-6) return true;
        // فریم‌های انتهایی (مانع زیر ربات/عبور کرده) ارزیابی نمی‌شوند
        if (expectedDistanceAt(i, t_sec) >= 0.1) return true;
    }
    return false;
}

// فریمی که پردازش یا ثبت نشده (throttle، TF، exception، گم‌شدن sync ...) در
// stamp ها «حفره» می‌گذارد. هر حفره اگر طبق مدل هدف قابل‌ارزیابی بود شکست
// تشخیص حساب می‌شود (نه اینکه بی‌صدا از مخرج حذف شود).
void EvaluationNode::accountMissedFrames(double stamp_sec)
{
    if (last_stamp_sec_ >= 0.0 && stamp_sec > last_stamp_sec_) {
        const double gap = stamp_sec - last_stamp_sec_;
        if (gap > 5.0) {
            gap_discontinuities_++;
        } else if (gap > 1.5 * frame_period_s_) {
            const long n_missing = std::lround(gap / frame_period_s_) - 1;
            for (long k = 1; k <= n_missing; ++k) {
                const double t_k = last_stamp_sec_ + gap * static_cast<double>(k) / (n_missing + 1);
                frames_missed_total_++;
                if (anyTargetEvaluableAt(t_k)) frames_missed_evaluable_++;
            }
        }
    }
    if (stamp_sec > last_stamp_sec_) last_stamp_sec_ = stamp_sec;
}

template <typename MsgT>
const Timed<MsgT>* EvaluationNode::findByStamp(
    const std::map<rclcpp::Time, Timed<MsgT>>& buf,
    const rclcpp::Time& stamp,
    double tol) const
{
    // ۱) تطبیق دقیق stamp
    auto it = buf.find(stamp);
    if (it != buf.end()) return &it->second;

    // ۲) نزدیک‌ترین پیام در بازه tol
    auto ub = buf.lower_bound(stamp);
    const Timed<MsgT>* best = nullptr;
    double best_dt = tol;
    auto check = [&](typename std::map<rclcpp::Time, Timed<MsgT>>::const_iterator i) {
        if (i == buf.end()) return;
        const double dt = std::fabs((i->first - stamp).seconds());
        if (dt <= best_dt) { best_dt = dt; best = &i->second; }
    };
    check(ub);
    if (ub != buf.begin()) check(std::prev(ub));
    return best;
}

// ═══════════════════════════════════════════════════════════════════════════
//  همگام‌سازی و پردازش فریم
// ═══════════════════════════════════════════════════════════════════════════
void EvaluationNode::tryProcessFrame()
{
    if (!files_open_ || input_arrivals_.empty()) return;

    const rclcpp::Time newest = input_arrivals_.back().stamp;

    // پاک‌سازی بافر از پیام‌های قدیمی
    const rclcpp::Time cutoff = newest - rclcpp::Duration::from_seconds(kBufferKeepSec);
    while (!ground_buf_.empty()   && ground_buf_.begin()->first   < cutoff) ground_buf_.erase(ground_buf_.begin());
    while (!obstacle_buf_.empty() && obstacle_buf_.begin()->first < cutoff) obstacle_buf_.erase(obstacle_buf_.begin());
    while (!markers_buf_.empty()  && markers_buf_.begin()->first  < cutoff) markers_buf_.erase(markers_buf_.begin());

    // رسیدهای بسیار قدیمی که پردازش نشدند را حذف کن (مثلاً ground نرسید)
    while (!input_arrivals_.empty() &&
           input_arrivals_.front().stamp < cutoff) {
        processed_ids_.erase(input_arrivals_.front().id);
        input_arrivals_.erase(input_arrivals_.begin());
    }

    for (const auto& arrival : input_arrivals_) {
        if (processed_ids_.count(arrival.id)) continue;

        const auto* g = findByStamp(ground_buf_,  arrival.stamp, sync_tol_);
        const auto* o = findByStamp(obstacle_buf_, arrival.stamp, sync_tol_);
        const auto* m = findByStamp(markers_buf_,  arrival.stamp, sync_tol_);

        // ground تقریباً همیشه منتشر می‌شود؛ اگر نبود صبر کن
        if (!g) continue;

        // مارکرها همیشه publish می‌شوند (حتی DELETEALL با stamp معتبر).
        // باید صبر کرد تا مارکرها برسند — چون نود فیوژن مارکرها را
        // بعد از obstacle منتشر می‌کند وگرنه فریم قبل از رسیدن مارکرها
        // پردازش و تشخیص‌ها گم می‌شد (n_detections همیشه صفر می‌ماند).
        if (!m) continue;

        processed_ids_.insert(arrival.id);
        processFrame(arrival, g, o, m);
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  پردازش یک فریم همگام
// ═══════════════════════════════════════════════════════════════════════════
void EvaluationNode::processFrame(
    const InputArrival& arrival,
    const Timed<sensor_msgs::msg::PointCloud2>* ground,
    const Timed<sensor_msgs::msg::PointCloud2>* obstacle,
    const Timed<visualization_msgs::msg::MarkerArray>* markers)
{
    const rclcpp::Time stamp(arrival.msg.header.stamp);
    const double stamp_sec = stamp.seconds();

    if (first_input_stamp_sec_ < 0.0) {
        first_input_stamp_sec_ = stamp_sec;
        // دامنهٔ زمانی stamp ورودی با motion_start_time نمی‌خواند → expected(t) ثابت می‌ماند
        if (motion_start_time_ >= 0.0 && approach_speed_ > 1e-6 &&
            std::fabs(stamp_sec - motion_start_time_) > 120.0) {
            time_domain_mismatch_ = true;
            RCLCPP_ERROR(get_logger(),
                "[EVAL] ⚠ ناهماهنگی دامنهٔ زمانی: اولین stamp ورودی = %.3f ولی motion_start_time = %.3f "
                "(اختلاف %.0f s). expected distance تا آخر ثابت می‌ماند و DR بی‌معناست. "
                "motion_start_time را در دامنهٔ همین bag بدهید (launch: t0:=<مقدار>).",
                stamp_sec, motion_start_time_, stamp_sec - motion_start_time_);
        }
    }
    const long missed_before_total = frames_missed_total_;
    accountMissedFrames(stamp_sec);
    const long missed_before_row = frames_missed_total_ - missed_before_total;

    // ── تبدیل به ابر PCL و شمارش نقاط ──────────────────────────────────────
    pcl::PointCloud<eval::PointT>::Ptr input(new pcl::PointCloud<eval::PointT>);
    pcl::PointCloud<eval::PointT>::Ptr pred_ground(new pcl::PointCloud<eval::PointT>);
    pcl::PointCloud<eval::PointT>::Ptr pred_obstacle(new pcl::PointCloud<eval::PointT>);
    pcl::fromROSMsg(arrival.msg, *input);
    pcl::fromROSMsg(ground->msg, *pred_ground);
    if (obstacle) pcl::fromROSMsg(obstacle->msg, *pred_obstacle);

    // ── شمارش مارکرهای CUBE (کاندیدهای تشخیص در این فریم) ─────────────────
    // ساختار: (x, y, z, range) برای هر کاندید داخل ROI
    struct Candidate { double x, y, z, r; };
    std::vector<Candidate> candidates;
    std::vector<std::array<double, 3>> marker_pos;   // همهٔ CUBEهای شمرده‌شده (برای CSV)
    int n_detections = 0;
    if (markers) {
        for (const auto& mk : markers->msg.markers) {
            if (mk.type != visualization_msgs::msg::Marker::CUBE ||
                mk.action != visualization_msgs::msg::Marker::ADD) continue;
            if (mk.ns.find("_ids") != std::string::npos) continue;
            if (!include_coasted_ &&
                mk.ns.find("coasted") != std::string::npos) continue;
            n_detections++;
            const double x = mk.pose.position.x;
            const double y = mk.pose.position.y;
            const double z = mk.pose.position.z;
            marker_pos.push_back({{x, y, z}});
            if (markerInRoi(x, y, z,
                            roi_min_range_, roi_max_range_,
                            roi_min_angle_deg_, roi_max_angle_deg_,
                            roi_min_z_, roi_max_z_) &&
                (roi_max_abs_y_ <= 0.0 || std::fabs(y) <= roi_max_abs_y_) &&
                !inExcludeBox(x, y, z)) {
                candidates.push_back(Candidate{x, y, z,
                    use_x_distance_ ? std::fabs(x) : pointRange(x, y)});
            }
        }
    }
    const long n_in_roi = static_cast<long>(candidates.size());

    // ── Raw false-positive points (قبل از خوشه‌بندی) ────────────────────────
    // /obstacle_cloud = خروجی segmentation (نقاط non-ground) که مستقیم وارد
    // مسیر خوشه‌بندی می‌شوند. شمارش نقاط داخل ROI معیار «حجم خام FP» است:
    // هرچه بیشتر، فیلترهای بعدی (چگالی/خوشه/ابعاد) نقش بیشتری دارند.
    long raw_fp_points = 0;
    for (const auto& p : pred_obstacle->points) {
        if (p.z < roi_min_z_ || p.z > roi_max_z_) continue;
        if (roi_max_abs_y_ > 0.0 && std::fabs(p.y) > roi_max_abs_y_) continue;
        if (inExcludeBox(p.x, p.y, p.z)) continue;
        const double r = pointRange(p.x, p.y);
        if (r < roi_min_range_ || r > roi_max_range_) continue;
        const double ang = pointAngleDeg(p.x, p.y);
        if (ang < roi_min_angle_deg_ || ang > roi_max_angle_deg_) continue;
        raw_fp_points++;
    }

    // ── موقعیت مورد انتظار هر هدف در این فریم ─────────────────────────────
    // STATIC : (angle_i, d0_i)
    // APPROACH: (angle_i, d0_i − v·(t−t0))
    std::vector<double> expected_dist(targets_.size(),
                                      std::numeric_limits<double>::quiet_NaN());
    std::vector<bool>   target_evaluable(targets_.size(), false);
    for (size_t i = 0; i < targets_.size(); ++i) {
        expected_dist[i]   = expectedDistanceAt(i, stamp_sec);
        // APPROACH: فریم‌های انتهایی (مانع زیر ربات/عبور کرده) ارزیابی نمی‌شوند
        target_evaluable[i] = (approach_speed_ <= 1e-6) || (expected_dist[i] >= 0.1);
    }

    // ── تطبیق هدف↔کاندید (پروتکل §۲) ──────────────────────────────────────
    // موقعیت مورد انتظار هدف در فریم base_link:
    //   ex = d·cos(angle), ey = d·sin(angle), ez = 0 (پای جسم روی کف)
    // هر کاندید حداکثر به یک هدف نسبت داده می‌شود (گرedy نزدیک‌ترین).
    std::vector<bool> cand_matched(candidates.size(), false);
    std::vector<bool> target_matched_now(targets_.size(), false);
    long n_matched = 0;

    {
        // لیست (فاصلهٔ XY، target_idx, cand_idx) برای همهٔ جفت‌های ممکن.
        // تطبیق در صفحهٔ XY با گیت جداگانهٔ ارتفاع: z مارکر = مرکز جعبهٔ OBB
        // (≈ نیم‌ارتفاع جسم)، نه کف — پس dz نسبت به expected_target_z سنجیده
        // می‌شود، نه نسبت به صفر.
        struct Pair { double dist; size_t t; size_t c; };
        std::vector<Pair> pairs;
        for (size_t ti = 0; ti < targets_.size(); ++ti) {
            if (!target_evaluable[ti]) continue;
            const double th = targets_[ti].angle_deg * M_PI / 180.0;
            const double ex = expected_dist[ti] * std::cos(th);
            const double ey = expected_dist[ti] * std::sin(th);
            for (size_t ci = 0; ci < candidates.size(); ++ci) {
                const double dz = std::fabs(candidates[ci].z - expected_target_z_m_);
                if (dz > match_max_dz_m_) continue;
                const double dxy = std::hypot(candidates[ci].x - ex,
                                              candidates[ci].y - ey);
                if (dxy <= match_tolerance_m_)
                    pairs.push_back(Pair{dxy, ti, ci});
            }
        }
        std::sort(pairs.begin(), pairs.end(),
                  [](const Pair& a, const Pair& b) { return a.dist < b.dist; });
        std::vector<bool> target_taken(targets_.size(), false);
        for (const auto& pr : pairs) {
            if (target_taken[pr.t] || cand_matched[pr.c]) continue;
            target_taken[pr.t]  = true;
            cand_matched[pr.c]  = true;
            target_matched_now[pr.t] = true;
            n_matched++;
            matched_x_sum_ += candidates[pr.c].x;
            matched_x_n_++;
        }
        // تشخیص علامت محور x: هدفی که match نشد ولی کاندیدی در موقعیت آینه‌ای
        // (−ex, ey) دارد → احتمالاً جهت x ارزیابی با جهت واقعی مانع برعکس است.
        for (size_t ti = 0; ti < targets_.size(); ++ti) {
            if (!target_evaluable[ti] || target_taken[ti]) continue;
            const double th = targets_[ti].angle_deg * M_PI / 180.0;
            const double ex = expected_dist[ti] * std::cos(th);
            const double ey = expected_dist[ti] * std::sin(th);
            if (std::fabs(ex) < 0.3) continue;
            for (size_t ci = 0; ci < candidates.size(); ++ci) {
                if (cand_matched[ci]) continue;
                if (std::fabs(candidates[ci].z - expected_target_z_m_) > match_max_dz_m_) continue;
                if (std::hypot(candidates[ci].x + ex, candidates[ci].y - ey) <= match_tolerance_m_) {
                    mirrored_x_hits_++;
                    break;
                }
            }
        }
    }

    // ── FP: کاندیدهای داخل ROI که به هدفی match نشدند (پروتکل §۳) ──────────
    long n_fp = 0;
    for (size_t ci = 0; ci < candidates.size(); ++ci)
        if (!cand_matched[ci]) n_fp++;

    // ── دیباگ تطبیق: نزدیک‌ترین کاندید به هدف ۰ + فواصلش ────────────────────
    double dbg_x = std::numeric_limits<double>::quiet_NaN();
    double dbg_y = std::numeric_limits<double>::quiet_NaN();
    double dbg_z = std::numeric_limits<double>::quiet_NaN();
    double dbg_dxy = std::numeric_limits<double>::quiet_NaN();
    double dbg_dz  = std::numeric_limits<double>::quiet_NaN();
    if (!targets_.empty() && target_evaluable[0] && !candidates.empty()) {
        const double th = targets_[0].angle_deg * M_PI / 180.0;
        const double ex = expected_dist[0] * std::cos(th);
        const double ey = expected_dist[0] * std::sin(th);
        double best = std::numeric_limits<double>::max();
        for (const auto& cd : candidates) {
            const double d = std::hypot(cd.x - ex, cd.y - ey);
            if (d < best) {
                best = d;
                dbg_x = cd.x; dbg_y = cd.y; dbg_z = cd.z;
                dbg_dxy = d;
                dbg_dz  = std::fabs(cd.z - expected_target_z_m_);
            }
        }
        if (debug_match_ && n_matched == 0) {
            RCLCPP_INFO(get_logger(),
                "[DBG-MATCH] t=%.3f expected=(%.3f,%.3f) nearest_cand=(%.3f,%.3f,%.3f) "
                "dxy=%.3f (tol %.2f) dz=%.3f (tol %.2f)",
                stamp_sec, ex, ey, dbg_x, dbg_y, dbg_z,
                dbg_dxy, match_tolerance_m_, dbg_dz, match_max_dz_m_);
        }
    }

    // ── تأیید زمانی تشخیص (پنجرهٔ confirmation_frames) ─────────────────────
    // هدف در این فریم «تشخیص‌یافته» است اگر همین فریم یا
    // confirmation_frames−1 فریم اخیر match داشته باشد. این جبران‌کنندهٔ
    // تأخیر تأیید ترک (min_track_hits) در نود پردازش است.
    int n_targets_confirmed = 0;
    int n_targets_evaluable = 0;
    for (size_t ti = 0; ti < targets_.size(); ++ti) {
        if (!target_evaluable[ti]) continue;
        n_targets_evaluable++;
        auto& win = target_match_windows_[ti];
        win.push_back(target_matched_now[ti]);
        while (static_cast<int>(win.size()) > std::max(1, confirmation_frames_))
            win.pop_front();
        const bool confirmed = std::any_of(win.begin(), win.end(),
                                           [](bool v) { return v; });
        if (confirmed) n_targets_confirmed++;
    }
    const bool frame_evaluable = (n_targets_evaluable > 0);
    const bool frame_detected  = frame_evaluable && (n_targets_confirmed > 0);
    if (frame_evaluable) {
        frames_evaluable_++;
        if (frame_detected) frames_detected_++;
        det_rate_per_frame_.push_back(
            static_cast<double>(n_targets_confirmed) / n_targets_evaluable);
    }
    if (n_fp > 0) frames_with_fp_++;
    total_matched_    += n_matched;
    total_fp_markers_ += n_fp;

    // ── فاصلهٔ مورد انتظار (ستون‌های قبلی، برای سازگاری) ───────────────────
    // هدف ۰ به‌عنوان مرجع فاصله گزارش می‌شود.
    double expected_dist_ref = std::numeric_limits<double>::quiet_NaN();
    bool   dist_eval_on      = false;
    if (!targets_.empty()) {
        expected_dist_ref = expected_dist[0];
        dist_eval_on      = target_evaluable[0];
    } else if (distance_m_ != -1.0) {
        expected_dist_ref = distance_m_;
        dist_eval_on      = true;
    }

    // ── فاصلهٔ جسم از مارکرهای تشخیص ──────────────────────────────────────
    // نزدیک‌ترین تشخیصِ match‌شده به فاصلهٔ مورد انتظار گزارش می‌شود.
    double det_range = std::numeric_limits<double>::quiet_NaN();
    {
        std::vector<double> det_ranges;
        for (size_t ci = 0; ci < candidates.size(); ++ci) {
            if (!cand_matched[ci]) continue;
            det_ranges.push_back(candidates[ci].r);
        }
        // اگر هدفِ قابل‌ارزیابی match نشده بود، نزدیک‌ترین کاندید به هدف ۰
        if (det_ranges.empty() && dist_eval_on) {
            const double th = targets_[0].angle_deg * M_PI / 180.0;
            const double ex = expected_dist[0] * std::cos(th);
            const double ey = expected_dist[0] * std::sin(th);
            double best = std::numeric_limits<double>::max();
            for (const auto& c : candidates) {
                const double d = std::hypot(c.x - ex, c.y - ey);
                if (d < best) { best = d; det_range = c.r; }
            }
            if (best == std::numeric_limits<double>::max())
                det_range = std::numeric_limits<double>::quiet_NaN();
        } else if (!det_ranges.empty()) {
            if (dist_eval_on) {
                det_range = *std::min_element(
                    det_ranges.begin(), det_ranges.end(),
                    [&](double a, double b) {
                        return std::fabs(a - expected_dist_ref) < std::fabs(b - expected_dist_ref);
                    });
            } else {
                det_range = *std::min_element(det_ranges.begin(), det_ranges.end());
            }
        }
    }
    const double range_err =
        (dist_eval_on && std::isfinite(det_range))
            ? std::fabs(det_range - expected_dist_ref)
            : std::numeric_limits<double>::quiet_NaN();

    frame_count_++;
    n_input_vec_.push_back(static_cast<long>(input->size()));
    n_ground_vec_.push_back(static_cast<long>(pred_ground->size()));
    n_obstacle_vec_.push_back(static_cast<long>(pred_obstacle->size()));
    raw_fp_points_vec_.push_back(raw_fp_points);
    n_in_roi_vec_.push_back(n_in_roi);
    fp_count_per_frame_.push_back(static_cast<int>(n_fp));
    det_count_vec_.push_back(n_detections);
    if (std::isfinite(det_range)) {
        det_range_vec_.push_back(det_range);
        if (!has_first_det_) {
            has_first_det_    = true;
            first_det_range_  = det_range;   // اولین برداشت: از چه متری دیده شد
        }
        if (det_range < min_det_range_) min_det_range_ = det_range;  // نزدیک‌ترین برداشت
    }
    if (std::isfinite(range_err)) range_err_vec_.push_back(range_err);

    // ── ذخیرهٔ ابر اطراف هدف (اختیاری) ──────────────────────────────────────
    if (dump_target_cloud_ && !targets_.empty() && target_evaluable[0]) {
        const double th = targets_[0].angle_deg * M_PI / 180.0;
        const double ex = expected_dist[0] * std::cos(th);
        const double ey = expected_dist[0] * std::sin(th);
        pcl::PointCloud<pcl::PointXYZI> out;
        auto add = [&](const pcl::PointCloud<eval::PointT>& c, float label) {
            for (const auto& p : c.points)
                if (std::fabs(p.x - ex) <= dump_window_m_ && std::fabs(p.y - ey) <= dump_window_m_) {
                    pcl::PointXYZI q; q.x = p.x; q.y = p.y; q.z = p.z; q.intensity = label;
                    out.points.push_back(q);
                }
        };
        add(*pred_ground, 0.0f);
        add(*pred_obstacle, 1.0f);
        out.width = static_cast<uint32_t>(out.points.size());
        out.height = 1;
        out.is_dense = false;
        std::filesystem::create_directories(exp_dir_ + "/target_clouds");
        char name[160];
        std::snprintf(name, sizeof(name), "/target_clouds/f%04ld_t%.3f_exp%.2f.pcd",
                      frame_count_, stamp_sec, expected_dist[0]);
        pcl::io::savePCDFileBinary(exp_dir_ + name, out);
    }

    // ── ردیف frames.csv ─────────────────────────────────────────────────────
    f_frames_ << std::fixed << std::setprecision(6)
              << stamp_sec << "," << input->size() << ","
              << pred_ground->size() << "," << pred_obstacle->size() << ","
              << raw_fp_points << ","
              << n_detections << "," << n_in_roi << "," << n_matched << "," << n_fp;

    // ── latency: فاصله wall-clock رسیدن input تا رسیدن ground ─────────────
    // نکته: نمونه‌های منفی یعنی تحویل نامرتب زیر فشار صف DDS (ground قبل از
    // input به eval رسیده) — مصنوع اندازه‌گیری‌اند و از آمار حذف می‌شوند.
    const double latency_ms = (ground->arrival_sec - arrival.arrival_sec) * 1000.0;
    if (latency_ms >= 0.0) {
        latency_ms_vec_.push_back(latency_ms);
    } else {
        latency_invalid_n_++;
    }
    // e2e: از رسیدن /fused_cloud تا رسیدن مارکرها (segmentation + clustering + tracking)
    const double e2e_ms = (markers->arrival_sec - arrival.arrival_sec) * 1000.0;
    if (e2e_ms >= 0.0) e2e_latency_ms_vec_.push_back(e2e_ms);
    else               e2e_invalid_n_++;
    f_frames_ << "," << std::setprecision(3) << latency_ms;
    if (distance_m_ != -1.0 && std::isfinite(expected_dist_ref))
        f_frames_ << "," << std::setprecision(3) << expected_dist_ref;
    else
        f_frames_ << ",";
    if (std::isfinite(det_range))
        f_frames_ << "," << std::setprecision(3) << det_range;
    else
        f_frames_ << ",";
    if (std::isfinite(range_err))
        f_frames_ << "," << std::setprecision(3) << range_err;
    else
        f_frames_ << ",";
    if (std::isfinite(dbg_x)) {
        f_frames_ << "," << std::setprecision(3)
                  << dbg_x << "," << dbg_y << "," << dbg_z << ","
                  << dbg_dxy << "," << dbg_dz;
    } else {
        f_frames_ << ",,,,,";
    }
    f_frames_ << "," << missed_before_row << "," << marker_pos.size();
    for (size_t i = 0; i < 3; ++i) {
        if (i < marker_pos.size())
            f_frames_ << "," << std::setprecision(3)
                      << marker_pos[i][0] << "," << marker_pos[i][1] << "," << marker_pos[i][2];
        else
            f_frames_ << ",,,";
    }
    f_frames_ << "\n";
    f_frames_.flush();

    f_timing_ << std::fixed << std::setprecision(6)
              << stamp_sec << "," << std::setprecision(3) << latency_ms << "\n";
}

// ═══════════════════════════════════════════════════════════════════════════
//  Summary نهایی (پس از توقف spin صدا زده می‌شود)
// ═══════════════════════════════════════════════════════════════════════════
void EvaluationNode::writeSummaryAndClose()
{
    if (!files_open_) return;

    const eval::TimingSummary t   = eval::summarizeTimings(latency_ms_vec_);
    const eval::TimingSummary srt = eval::summarizeTimings(seg_rt_ms_vec_);
    const eval::TimingSummary e2e = eval::summarizeTimings(e2e_latency_ms_vec_);
    const eval::TimingSummary tot = eval::summarizeTimings(pipeline_ms_vec_);

    // ── مقایسهٔ FP: قبل و بعد از خوشه‌بندی (خواستهٔ سوپروایزر) ─────────
    std::vector<double> raw_d(raw_fp_points_vec_.begin(), raw_fp_points_vec_.end());
    std::vector<double> fp_d(fp_count_per_frame_.begin(), fp_count_per_frame_.end());
    const eval::TimingSummary raw_s = eval::summarizeTimings(raw_d);
    const eval::TimingSummary fp_s  = eval::summarizeTimings(fp_d);
    const double cleaning_factor =
        (fp_s.mean > 1e-9) ? (raw_s.mean / fp_s.mean)
                           : std::numeric_limits<double>::infinity();
    long frames_raw_fp_ = 0;
    for (long v : raw_fp_points_vec_) if (v > 0) frames_raw_fp_++;

    // میانگین تعداد نقاط/تشخیص‌ها روی فریم‌ها
    auto meanLong = [](const std::vector<long>& v) -> double {
        if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
        double s = 0.0;
        for (long x : v) s += static_cast<double>(x);
        return s / v.size();
    };
    auto meanInt = [](const std::vector<int>& v) -> double {
        if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
        double s = 0.0;
        for (int x : v) s += static_cast<double>(x);
        return s / v.size();
    };

    // ── معیارهای ROI/تشخیص/FP (پروتکل §۵) ──────────────────────────────────
    // معیار اصلی: فریم‌های قابل‌ارزیابی که پردازش/ثبت نشده‌اند شکست حساب می‌شوند
    const long dr_den = frames_evaluable_ + frames_missed_evaluable_;
    const double detection_rate =
        (dr_den > 0)
            ? 100.0 * static_cast<double>(frames_detected_) / dr_den
            : std::numeric_limits<double>::quiet_NaN();
    // فقط روی فریم‌های پردازش‌شده (خوش‌بینانه — برای مقایسه با نتایج قبلی)
    const double detection_rate_processed =
        (frames_evaluable_ > 0)
            ? 100.0 * static_cast<double>(frames_detected_) / frames_evaluable_
            : std::numeric_limits<double>::quiet_NaN();
    const long frames_seen = frame_count_ + frames_missed_total_;
    const double frame_coverage =
        (frames_seen > 0) ? 100.0 * static_cast<double>(frame_count_) / frames_seen
                          : std::numeric_limits<double>::quiet_NaN();
    const double frame_fp_rate =
        (frame_count_ > 0)
            ? 100.0 * static_cast<double>(frames_with_fp_) / frame_count_
            : std::numeric_limits<double>::quiet_NaN();
    const double mean_frame_det_rate = eval::meanOf(det_rate_per_frame_);

    std::ostringstream s;
    s << "experiment_id: " << experiment_id_ << "\n"
      << "algorithm: " << (algorithm_.empty() ? "-" : algorithm_) << "\n"
      << "frames: " << frame_count_ << "\n"
      << "time_domain_mismatch:   " << (time_domain_mismatch_ ? "YES — DR/range invalid (stamp vs motion_start_time)" : "no") << "\n"
      << "bag_restarts:           " << bag_restarts_
      << "   (>0 یعنی bag بیش از یک بار پخش شده؛ آمار مخلوط است)\n"
      << "frames_missed_total:      " << frames_missed_total_
      << "  (gap in stamps; time jumps >5s ignored: " << gap_discontinuities_ << ")\n"
      << "frames_missed_evaluable:  " << frames_missed_evaluable_ << "\n"
      << "frame_coverage_percent:   " << std::fixed << std::setprecision(1)
      << (std::isnan(frame_coverage) ? 0.0 : frame_coverage) << "\n"
      << "\n[ROI definition - protocol §1]\n"
      << std::fixed << std::setprecision(2)
      << "range_m:        [" << roi_min_range_ << ", " << roi_max_range_ << "]\n"
      << "angle_deg:      [" << roi_min_angle_deg_ << ", " << roi_max_angle_deg_ << "]\n"
      << "z_m:            [" << roi_min_z_ << ", " << roi_max_z_ << "]\n"
      << "match_tol_m:    " << match_tolerance_m_ << " (XY)\n"
      << "match_max_dz_m: " << match_max_dz_m_ << "\n"
      << "expected_z_m:   " << expected_target_z_m_ << "\n"
      << "stop_dist_m:    " << expected_stop_distance_m_ << "\n"
      << "confirmation:   " << confirmation_frames_ << " frame(s)\n"
      << "include_coasted: " << (include_coasted_ ? 1 : 0) << "\n"
      << "targets:        " << targets_.size() << " expected\n"
      << "\n[Frame statistics]\n"
      << std::fixed << std::setprecision(2)
      << "mean_input_points:    " << meanLong(n_input_vec_) << "\n"
      << "mean_ground_points:   " << meanLong(n_ground_vec_) << "\n"
      << "mean_obstacle_points: " << meanLong(n_obstacle_vec_) << "\n"
      << "mean_raw_fp_points:   " << meanLong(raw_fp_points_vec_) << "\n"
      << "mean_detections:      " << meanInt(det_count_vec_) << "\n"
      << "mean_in_roi:          " << meanLong(n_in_roi_vec_) << "\n"
      << "mean_fp_markers:      " << meanInt(fp_count_per_frame_) << "\n"
      << "\n[Detection / FP metrics - protocol §2-§4]\n"
      << std::setprecision(2)
      << "frames_evaluable:       " << frames_evaluable_ << "\n"
      << "frames_detected:        " << frames_detected_ << "\n"
      << "detection_rate_percent: "
      << (std::isnan(detection_rate) ? std::string("-")
                                     : std::to_string(detection_rate))
      << "   (missed evaluable frames count as failures: " << frames_detected_
      << " / " << dr_den << ")\n"
      << "detection_rate_processed_percent: "
      << (std::isnan(detection_rate_processed) ? std::string("-")
                                               : std::to_string(detection_rate_processed))
      << "   (processed frames only)\n"
      << "mean_frame_det_rate:    "
      << (std::isnan(mean_frame_det_rate) ? std::string("-")
                                          : std::to_string(mean_frame_det_rate * 100.0))
      << " %\n"
      << "frames_with_fp:         " << frames_with_fp_ << " / " << frame_count_ << "\n"
      << "fp_rate_percent:        "
      << (std::isnan(frame_fp_rate) ? std::string("-")
                                    : std::to_string(frame_fp_rate))
      << "   (over processed frames; FP cannot be observed in missed frames)\n"
      << "total_fp_markers:       " << total_fp_markers_ << "\n"
      << "total_target_matches:   " << total_matched_ << "\n"
      << "matched_mean_x_m:       "
      << (matched_x_n_ > 0 ? std::to_string(matched_x_sum_ / matched_x_n_) : std::string("-"))
      << "   (علامت x کاندیدهای match‌شده؛ باید با علامت x مورد انتظار یکی باشد)\n"
      << "mirrored_x_frames:      " << mirrored_x_hits_
      << "   (>0 و DR کم → احتمال برعکس بودن جهت x در ارزیابی)\n"
      << "\n[FP comparison - pre vs post clustering (supervisor)]\n"
      << std::fixed << std::setprecision(2)
      << "raw_fp_points/frame (pre-clustering):  mean " << raw_s.mean
      << " | median " << raw_s.median << " | max " << raw_s.max_v << "\n"
      << "fp_markers/frame (post-clustering):    mean " << fp_s.mean
      << " | median " << fp_s.median << " | max " << fp_s.max_v << "\n"
      << "clustering cleaning: "
      << (std::isinf(cleaning_factor)
              ? std::string("inf (zero FP post-clustering)")
              : std::to_string(cleaning_factor) + "x fewer FP (-"
                + std::to_string(100.0 * (1.0 - 1.0 / cleaning_factor)) + "%)")
      << " | frames_with_raw_fp>0: " << frames_raw_fp_
      << " / " << frame_count_ << "\n"
      << "\n[Distance evaluation]\n";
    if (approach_speed_ > 1e-6) {
        s << "scenario:                 APPROACH (moving robot)\n"
          << std::setprecision(3)
          << "approach_speed_mps:       " << approach_speed_ << "\n"
          << "initial_distance_m:       " << distance_m_ << "\n"
          << (use_x_distance_ ? "det_x_m (mean/min):       " : "det_range_m (mean/min):   ")
          << eval::meanOf(det_range_vec_) << " / "
          << (has_first_det_ ? std::to_string(min_det_range_) : std::string("-")) << "\n"
          << "first_detection_range_m:  "
          << (has_first_det_ ? std::to_string(first_det_range_) : std::string("-")) << "\n"
          << "closest_detection_range_m:"
          << (has_first_det_ ? std::to_string(min_det_range_) : std::string("-")) << "\n"
          << (use_x_distance_ ? "mean_abs_x_err_m:         " : "mean_abs_range_err_m:     ")
          << eval::meanOf(range_err_vec_) << "\n"
          << "frames_with_detection:    " << det_range_vec_.size() << " / " << frame_count_ << "\n";
    } else {
        s << "scenario:              STATIC\n"
          << std::setprecision(3)
          << "nominal_distance_m:    " << (distance_m_ != -1.0 ? std::to_string(distance_m_) : std::string("-")) << "\n"
          << (use_x_distance_ ? "mean_det_x_m:          " : "mean_det_range_m:      ")
          << eval::meanOf(det_range_vec_) << "\n"
          << (use_x_distance_ ? "mean_abs_x_err_m:      " : "mean_abs_range_err_m:  ")
          << eval::meanOf(range_err_vec_) << "\n"
          << "frames_with_detection: " << det_range_vec_.size() << " / " << frame_count_ << "\n";
    }
    s << "\n[Runtime / pipeline latency]\n"
      << std::setprecision(3)
      << "n:      " << t.n
      << "  (invalid: " << latency_invalid_n_ << ")\n"
      << "mean:   " << t.mean   << " ms\n"
      << "median: " << t.median << " ms\n"
      << "p95:    " << t.p95    << " ms\n"
      << "p99:    " << t.p99    << " ms\n"
      << "max:    " << t.max_v  << " ms\n"
      << "\n[End-to-end latency: fused_cloud -> markers]\n"
      << "n:      " << e2e.n << "  (invalid: " << e2e_invalid_n_ << ")\n"
      << "mean:   " << e2e.mean   << " ms\n"
      << "median: " << e2e.median << " ms\n"
      << "p95:    " << e2e.p95    << " ms\n"
      << "max:    " << e2e.max_v  << " ms\n"
      << "\n[Total cycle time in fusion node: transform + voxel + crop + segmentation + detection]\n"
      << "n:      " << tot.n << "\n"
      << "mean:   " << tot.mean   << " ms\n"
      << "median: " << tot.median << " ms\n"
      << "p95:    " << tot.p95    << " ms\n"
      << "max:    " << tot.max_v  << " ms\n"
      << "\n[Segmentation runtime (in-node, protocol §11)]\n"
      << "n:      " << srt.n << "\n"
      << "mean:   " << srt.mean   << " ms\n"
      << "median: " << srt.median << " ms\n"
      << "p95:    " << srt.p95    << " ms\n"
      << "p99:    " << srt.p99    << " ms\n"
      << "max:    " << srt.max_v  << " ms\n";

    const std::string summary_path = exp_dir_ + "/summary.txt";
    std::ofstream summary_file(summary_path);
    summary_file << s.str();
    summary_file.close();

    // ── جدول FP: قبل/بعد خوشه‌بندی (خواستهٔ سوپروایزر) ────────────────
    double raw_total = 0.0;
    for (long v : raw_fp_points_vec_) raw_total += static_cast<double>(v);
    std::ofstream fp_table(exp_dir_ + "/fp_summary.csv");
    fp_table << "metric,pre_clustering,post_clustering\n"
             << std::fixed << std::setprecision(3)
             << "per_frame_mean," << raw_s.mean << "," << fp_s.mean << "\n"
             << "per_frame_median," << raw_s.median << "," << fp_s.median << "\n"
             << "per_frame_max," << raw_s.max_v << "," << fp_s.max_v << "\n"
             << "total," << raw_total << "," << total_fp_markers_ << "\n"
             << "rate_percent_frames_with_any,"
             << (frame_count_ > 0 ? 100.0 * frames_raw_fp_ / frame_count_ : 0.0)
             << "," << (std::isnan(frame_fp_rate) ? -1.0 : frame_fp_rate) << "\n"
             << "cleaning_factor_x,"
             << (std::isinf(cleaning_factor) ? -1.0 : cleaning_factor) << ",\n";
    fp_table.close();

    // ── ردیف جامع نتایج (جدول اصلی) ────────────────────────────────────────
    // ستون‌های جدید: raw_fp_points_mean, det_rate_percent, fp_rate_percent
    if (f_summary_.is_open()) {
        if (!table_header_written_) {
            f_summary_ << "experiment_id,algorithm,sensor,scenario,distance_m,approach_speed_mps,frames,"
                          "mean_input_points,mean_ground_points,mean_obstacle_points,"
                          "raw_fp_points_mean,"
                          "mean_detections,mean_det_range_m,mean_abs_range_err_m,"
                          "first_det_range_m,min_det_range_m,"
                          "det_rate_percent,mean_frame_det_rate_percent,"
                          "fp_rate_percent,total_fp_markers,fp_markers_mean,fp_cleaning_factor_x,"
                          "latency_mean_ms,latency_median_ms,latency_p95_ms,"
                          "latency_p99_ms,latency_max_ms,"
                          "seg_rt_mean_ms,seg_rt_median_ms,seg_rt_p95_ms,"
                          "seg_rt_p99_ms,seg_rt_max_ms,"
                          "det_rate_processed_percent,frames_missed,frames_missed_evaluable,"
                          "frame_coverage_percent,"
                          "e2e_mean_ms,e2e_median_ms,e2e_p95_ms,"
                          "pipeline_mean_ms,pipeline_median_ms,pipeline_p95_ms\n";
            table_header_written_ = true;
        }
        f_summary_ << std::fixed << std::setprecision(4)
                   << experiment_id_ << "," << algorithm_ << ","
                   << sensor_ << "," << scenario_ << ",";
        if (distance_m_ != -1.0) f_summary_ << distance_m_;
        f_summary_ << "," << approach_speed_ << ","
                   << frame_count_ << ","
                   << std::setprecision(2)
                   << meanLong(n_input_vec_) << ","
                   << meanLong(n_ground_vec_) << ","
                   << meanLong(n_obstacle_vec_) << ","
                   << meanLong(raw_fp_points_vec_) << ","
                   << meanInt(det_count_vec_) << ","
                   << eval::meanOf(det_range_vec_) << ","
                   << eval::meanOf(range_err_vec_) << ",";
        if (has_first_det_) {
            f_summary_ << std::setprecision(3)
                       << first_det_range_ << "," << min_det_range_;
        } else {
            f_summary_ << ",,";
        }
        f_summary_ << "," << std::setprecision(2)
                   << (std::isnan(detection_rate) ? "" : std::to_string(detection_rate))
                   << ","
                   << (std::isnan(mean_frame_det_rate) ? ""
                        : std::to_string(mean_frame_det_rate * 100.0))
                   << ","
                   << (std::isnan(frame_fp_rate) ? "" : std::to_string(frame_fp_rate))
                   << "," << total_fp_markers_
                   << "," << std::setprecision(2) << meanInt(fp_count_per_frame_)
                   << "," << std::setprecision(1)
                   << (std::isinf(cleaning_factor) ? -1.0 : cleaning_factor);
        if (std::isnan(t.mean)) f_summary_ << ",,,,,";
        else
            f_summary_ << "," << std::setprecision(3)
                       << t.mean << "," << t.median << "," << t.p95 << ","
                       << t.p99 << "," << t.max_v;
        if (std::isnan(srt.mean)) f_summary_ << ",,,,,";
        else
            f_summary_ << "," << srt.mean << "," << srt.median << ","
                       << srt.p95 << "," << srt.p99 << "," << srt.max_v;
        f_summary_ << "," << std::setprecision(2)
                   << (std::isnan(detection_rate_processed) ? "" : std::to_string(detection_rate_processed))
                   << "," << frames_missed_total_ << "," << frames_missed_evaluable_
                   << "," << std::setprecision(1) << (std::isnan(frame_coverage) ? 0.0 : frame_coverage)
                   << "," << std::setprecision(3);
        if (std::isnan(e2e.mean)) f_summary_ << ",,";
        else f_summary_ << e2e.mean << "," << e2e.median << "," << e2e.p95;
        if (std::isnan(tot.mean)) f_summary_ << ",,,\n";
        else f_summary_ << "," << tot.mean << "," << tot.median << "," << tot.p95 << "\n";
        f_summary_.flush();
    }

    RCLCPP_INFO(get_logger(), "[EVAL] خلاصه آزمایش %s:\n%s",
        experiment_id_.c_str(), s.str().c_str());
}

// ═══════════════════════════════════════════════════════════════════════════
//  main
// ═══════════════════════════════════════════════════════════════════════════
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    // summary باید پس از توقف spin نوشته شود
    auto node = std::make_shared<EvaluationNode>();
    rclcpp::spin(node);

    node->writeSummaryAndClose();
    rclcpp::shutdown();
    return 0;
}
