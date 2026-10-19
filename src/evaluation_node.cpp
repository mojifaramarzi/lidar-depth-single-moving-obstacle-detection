#include "evaluation_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <limits>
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
    const std::string table_path = output_dir_ + "/results_table.csv";
    table_header_written_ = std::filesystem::exists(table_path);
    f_summary_.open(table_path, std::ios::app);

    f_frames_.open(exp_dir_ + "/frames.csv");
    // raw_fp_points = تاپیک /obstacle_cloud (نقاط obstacle «قبل از خوشه‌بندی»)
    // محدود به ROI؛ n_in_roi/n_matched/n_fp معیارهای مارکری پروتکل §۲-§۳
    f_frames_ << "stamp_sec,n_input,n_ground,n_obstacle,raw_fp_points,"
                 "n_detections,n_in_roi,n_matched,n_fp,latency_ms,"
                 "expected_distance_m,det_range_m,range_err_m,"
                 "cand_x,cand_y,cand_z,dxy_to_target,dz_to_target\n";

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
            if (markerInRoi(x, y, z,
                            roi_min_range_, roi_max_range_,
                            roi_min_angle_deg_, roi_max_angle_deg_,
                            roi_min_z_, roi_max_z_)) {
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
    if (!targets_.empty()) {
        if (approach_speed_ > 1e-6) {
            if (first_input_stamp_sec_ < 0.0) first_input_stamp_sec_ = stamp_sec;
            const double t0_motion = (motion_start_time_ >= 0.0)
                                         ? motion_start_time_ : first_input_stamp_sec_;
            const double elapsed = std::max(0.0, stamp_sec - t0_motion);
            for (size_t i = 0; i < targets_.size(); ++i) {
                expected_dist[i] = targets_[i].d0_m - approach_speed_ * elapsed;
                // مدل توقف: اگر ربات در فاصلهٔ معلومی می‌ایستد (odom فیک ادامه
                // می‌دهد ولی ربات واقعی متوقف است)، expected روی همان فاصله می‌ماند
                if (expected_stop_distance_m_ >= 0.0 &&
                    expected_dist[i] < expected_stop_distance_m_) {
                    expected_dist[i] = expected_stop_distance_m_;
                }
                if (expected_dist[i] < 0.0) expected_dist[i] = 0.0;
                // فریم‌های انتهایی (مانع زیر ربات/عبور کرده) ارزیابی نمی‌شوند
                target_evaluable[i] = (expected_dist[i] >= 0.1);
            }
        } else {
            for (size_t i = 0; i < targets_.size(); ++i) {
                expected_dist[i] = targets_[i].d0_m;
                target_evaluable[i] = true;
            }
        }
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
                  << dbg_dxy << "," << dbg_dz << "\n";
    } else {
        f_frames_ << ",,,,,\n";
    }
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
    const double detection_rate =
        (frames_evaluable_ > 0)
            ? 100.0 * static_cast<double>(frames_detected_) / frames_evaluable_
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
                                     : std::to_string(detection_rate)) << "\n"
      << "mean_frame_det_rate:    "
      << (std::isnan(mean_frame_det_rate) ? std::string("-")
                                          : std::to_string(mean_frame_det_rate * 100.0))
      << " %\n"
      << "frames_with_fp:         " << frames_with_fp_ << " / " << frame_count_ << "\n"
      << "fp_rate_percent:        "
      << (std::isnan(frame_fp_rate) ? std::string("-")
                                    : std::to_string(frame_fp_rate)) << "\n"
      << "total_fp_markers:       " << total_fp_markers_ << "\n"
      << "total_target_matches:   " << total_matched_ << "\n"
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
                          "seg_rt_p99_ms,seg_rt_max_ms\n";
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
        if (std::isnan(srt.mean)) f_summary_ << ",,,,,\n";
        else
            f_summary_ << "," << srt.mean << "," << srt.median << ","
                       << srt.p95 << "," << srt.p99 << "," << srt.max_v << "\n";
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
