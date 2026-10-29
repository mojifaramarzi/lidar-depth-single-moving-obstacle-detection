#ifndef EVALUATION_NODE_HPP_
#define EVALUATION_NODE_HPP_

/******************************************************************************
 * EvaluationNode — نود ارزیابی (نسخه با ROI و معیار تشخیص/FP)
 *
 * تغییرات این نسخه (پروتکل ارزیابی — EVALUATION_PROTOCOL.md):
 *
 *  [۱] تعریف رسمی ROI:
 *        roi_min/max_range      → بازهٔ شعاعی [m] از مبدأ base_link
 *        roi_min/max_angle_deg  → بازهٔ زاویه‌ای [deg] (۰ = جلو، مثبت = چپ/CCW)
 *        roi_min/max_z          → بازهٔ ارتفاع [m] در فریم base_link
 *      هر مارکر CUBE که داخل ROI باشد «کاندید» است؛ خارج از ROI نه تشخیص
 *      حساب می‌شود نه FP (نادیده گرفته می‌شود).
 *
 *  [۲] معیار «تشخیص» (Detected):
 *      هر هدف مورد انتظار (expected target) موقعیت مورد انتظارش را دارد:
 *        STATIC : (angle_i, distance_i) ثابت
 *        APPROACH: (angle_i, d0_i − v·(t−t0)) — نزدیک‌شونده با ربات
 *      یک کاندید «تشخیص» هدف است اگر فاصلهٔ سه‌بعدی‌اش از موقعیت مورد
 *      انتظار ≤ match_tolerance_m باشد (نزدیک‌ترین کاندید به هر هدف گرفته
 *      می‌شود؛ هر کاندید حداکثر به یک هدف نسبت داده می‌شود).
 *      confirmation_frames: هدف در فریم فعلی «تشخیص‌یافته» گزارش می‌شود
 *      اگر در همین فریم یا confirmation_frames−1 فریم اخیر حداقل یک‌بار
 *      match داشته باشد (جبران تأخیر تأیید ترک — min_track_hits نود پردازش).
 *
 *  [۳] معیار «False Positive»:
 *      هر کاندید داخل ROI که به هیچ هدفی match نشود = FP.
 *      FP Rate = نسبت فریم‌های دارای ≥۱ FP به فریم‌های ارزیابی‌شونده.
 *
 *  [۴] Raw false-positive points (خواستهٔ سوپروایزر):
 *      تاپیک obstacle_topic (همان /obstacle_cloud) «قبل از خوشه‌بندی»
 *      منتشر می‌شود؛ تعداد نقاط آن داخل ROI در هر فریم به‌عنوان
 *      raw_fp_points در frames.csv و جدول نتایج ثبت می‌شود — نشان می‌دهد
 *      چه حجمی از نقاط «خام» وارد مسیر خوشه‌بندی می‌شوند، قبل از اینکه
 *      فیلترهای بعدی آن‌ها را حذف کنند.
 *
 * خروجی‌ها در:  output_dir/<experiment_id>/
 *   frames.csv  timing.csv  summary.txt
 * و یک ردیف جمع در: output_dir/results_table.csv
 ******************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <cstdint>
#include <deque>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

#include "metrics.hpp"

// پیام همراه با زمان wall-clock رسیدن (برای latency و پشتیبانی از --loop)
template <typename T>
struct Timed {
    T msg;
    double arrival_sec = 0.0;   // steady_clock هنگام دریافت
};

// یک هدف مورد انتظار در صحنه (جسم واقعی که باید دیده شود)
struct ExpectedTarget {
    double angle_deg = 0.0;      // سمت هدف [deg] (۰ = محور x جلو)
    double d0_m      = -1.0;     // فاصلهٔ اولیه/نامینال [m] (−1 = نامشخص)
};

class EvaluationNode : public rclcpp::Node
{
public:
    EvaluationNode();
    ~EvaluationNode() override = default;

    // پس از توقف rclcpp::spin صدا زده می‌شود تا summary و جدول نتایج نوشته شود
    void writeSummaryAndClose();

private:
    struct InputArrival {
        std::uint64_t id = 0;
        rclcpp::Time stamp;
        sensor_msgs::msg::PointCloud2 msg;
        double arrival_sec = 0.0;
    };

    // ── callback ها ────────────────────────────────────────────────────────
    void inputCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void groundCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void obstacleCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void markersCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg);
    void segRuntimeCallback(const std_msgs::msg::Float64::SharedPtr msg);
    void pipelineRuntimeCallback(const std_msgs::msg::Float64::SharedPtr msg);

    // ── همگام‌سازی پیام‌ها با stamp مشترک ─────────────────────────────────
    void tryProcessFrame();
    template <typename MsgT>
    const Timed<MsgT>* findByStamp(const std::map<rclcpp::Time, Timed<MsgT>>& buf,
                                   const rclcpp::Time& stamp, double tol) const;

    // ── اجرای ارزیابی روی یک فریم همگام ────────────────────────────────────
    void processFrame(const InputArrival& arrival,
                      const Timed<sensor_msgs::msg::PointCloud2>* ground,
                      const Timed<sensor_msgs::msg::PointCloud2>* obstacle,
                      const Timed<visualization_msgs::msg::MarkerArray>* markers);

    // ── مدل هدف (مشترک بین ارزیابی فریم و حسابداری فریم‌های گمشده) ─────────
    double motionStartSec(double fallback_stamp) const;
    double expectedDistanceAt(size_t target_idx, double t_sec) const;  // بعد از مدل توقف
    bool   anyTargetEvaluableAt(double t_sec) const;
    // فریم‌های گمشده بین دو فریم پردازش‌شدهٔ متوالی را (از روی فاصلهٔ stamp) می‌شمارد
    void   accountMissedFrames(double stamp_sec);

    // ── ابزارهای ROI ───────────────────────────────────────────────────────
    static bool markerInRoi(double x, double y, double z,
                            double min_r, double max_r,
                            double min_ang_deg, double max_ang_deg,
                            double min_z, double max_z);
    static double pointRange(double x, double y);
    static double pointAngleDeg(double x, double y);

    // ── خروجی ──────────────────────────────────────────────────────────────
    void openCsvFiles();
    void printRoiConfig() const;

    // ── پارامترها ──────────────────────────────────────────────────────────
    std::string algorithm_;   // نام الگوریتم (gem/gpf/csf) — فقط برای جدول نتایج
    std::string experiment_id_;
    std::string output_dir_;
    std::string input_topic_;
    std::string ground_topic_;
    std::string obstacle_topic_;
    std::string markers_topic_;
    double sync_tol_;        // [s]
    double distance_m_;      // APPROACH: فاصلهٔ اولیهٔ مانع در شروع حرکت [m]
                             // STATIC  : فاصلهٔ nominal ثابت (−1 = نامشخص)
    double approach_speed_;  // [m/s] سرعت ربات به سمت مانع (0 = سناریوی ثابت قبلی)
    double motion_start_time_ = -1.0;  // [s] زمان شروع حرکت در دامنهٔ stamp (<0 = اولین فریم)
    bool   use_x_distance_ = false;  // true = فاصله/خطا فقط روی محور x محاسبه شود
    double approach_accel_ = 0.0;    // [m/s²] شتاب شروع حرکت؛ 0 = پرش آنی به سرعت نامی (رفتار قبلی)
    // جعبهٔ حذف از ROI: [xmin,xmax,ymin,ymax,zmin,zmax] (base_link). خالی = خاموش.
    // برای اشیای متصل به ربات / مصنوع لبهٔ crop که marker ثابت می‌دهند و FP حساب می‌شدند.
    std::vector<double> roi_exclude_box_;
    bool inExcludeBox(double x, double y, double z) const {
        return roi_exclude_box_.size() == 6 &&
               x >= roi_exclude_box_[0] && x <= roi_exclude_box_[1] &&
               y >= roi_exclude_box_[2] && y <= roi_exclude_box_[3] &&
               z >= roi_exclude_box_[4] && z <= roi_exclude_box_[5];
    }
    double roi_max_abs_y_  = -1.0;   // [m] راهروی عرضی |y| ≤ w حول مسیر ربات؛ ≤0 = خاموش
    // تشخیص خودکار اشتباه علامت محور x (خروجی در summary)
    long   mirrored_x_hits_ = 0;     // فریم‌هایی که هدف match نشد ولی کاندیدی در موقعیت آینه‌ای (−x) بود
    double matched_x_sum_   = 0.0;   // مجموع x کاندیدهای match‌شده
    long   matched_x_n_     = 0;
    double frame_period_s_ = 0.10;   // [s] دورهٔ نامی فریم‌های ورودی (لیدار ۱۰Hz) برای حسابداری فریم‌های گمشده
    std::string sensor_;     // برچسب سنسور/پیکربندی (مثلاً fusion_2lidar_1depth)
    std::string scenario_;   // برچسب سناریو (مثلاً approach_05mps)

    // ── ROI (پروتکل §۱) ────────────────────────────────────────────────────
    double roi_min_range_ = 0.30;    // [m]
    double roi_max_range_ = 12.0;    // [m]
    double roi_min_angle_deg_ = -180.0;
    double roi_max_angle_deg_ =  180.0;
    double roi_min_z_ = -0.50;       // [m]
    double roi_max_z_ =  2.00;       // [m]

    // ── معیار تطبیق (پروتکل §۲) ────────────────────────────────────────────
    double match_tolerance_m_ = 0.50;   // [m] حداکثر فاصلهٔ XY کاندید از هدف
    double match_max_dz_m_    = 0.60;   // [m] حداکثر اختلاف z مرکز جعبه با ارتفاع مورد انتظار
    double expected_target_z_m_ = 0.30; // [m] ارتفاع مورد انتظار مرکز جعبهٔ هدف
    double expected_stop_distance_m_ = -1.0; // [m] APPROACH: فاصلهٔ توقف ربات (−1 = مدل بدون توقف)
    int    confirmation_frames_ = 2;    // پنجرهٔ زمانی تأیید تشخیص [فریم]
    bool   debug_match_ = false;        // لاگ تشخیصی تطبیق
    bool   include_coasted_ = false;    // شمارش ترک‌های coasted به‌عنوان تشخیص (پروتکل)
    double expected_angle_deg_ = 0.0;   // سمت هدف اصلی [deg]
    std::vector<double> extra_target_angles_deg_;     // اهداف اضافه
    std::vector<double> extra_target_distances_m_;    // فاصلهٔ نامینال هر هدف اضافه

    // ── وضعیت سناریوی approach ─────────────────────────────────────────────
    double first_input_stamp_sec_ = -1.0;  // stamp اولین فریم ورودی (t0)
    bool   has_first_det_ = false;
    double first_det_range_ = std::numeric_limits<double>::quiet_NaN();
    double min_det_range_   = std::numeric_limits<double>::infinity();

    // ── بافر پیام‌ها ───────────────────────────────────────────────────────
    std::vector<InputArrival> input_arrivals_;
    std::map<rclcpp::Time, Timed<sensor_msgs::msg::PointCloud2>> ground_buf_;
    std::map<rclcpp::Time, Timed<sensor_msgs::msg::PointCloud2>> obstacle_buf_;
    std::map<rclcpp::Time, Timed<visualization_msgs::msg::MarkerArray>> markers_buf_;
    std::unordered_set<std::uint64_t> processed_ids_;
    std::uint64_t next_arrival_id_ = 1;

    // ── وضعیت تطبیق هدف-به-کاندید (تأیید زمانی) ─────────────────────────────
    std::vector<std::deque<bool>> target_match_windows_;  // یک پنجره به ازای هر هدف
    std::vector<ExpectedTarget> targets_;                 // هدف‌های ساخته‌شده از پارامترها

    // ── داده‌های جمع‌شده برای summary ─────────────────────────────────────
    std::vector<double> latency_ms_vec_;
    std::vector<double> seg_rt_ms_vec_;   // runtime اندازه‌گیری‌شده داخل نود segmentation
    std::vector<int>    det_count_vec_;   // تعداد مارکرهای CUBE در هر فریم
    std::vector<double> det_range_vec_;   // فاصلهٔ تشخیص منتخب در هر فریم [m]
    std::vector<double> range_err_vec_;   // |فاصلهٔ اندازه‌شده − فاصلهٔ مورد انتظار| [m]
    std::vector<long>   n_input_vec_;     // تعداد نقاط ابر ورودی در هر فریم
    std::vector<long>   n_ground_vec_;
    std::vector<long>   n_obstacle_vec_;
    long frame_count_   = 0;
    // ── فریم‌های گمشده (پردازش/ثبت نشده) — شکست تشخیص حساب می‌شوند ──────────
    double last_stamp_sec_ = -1.0;
    long   frames_missed_total_     = 0;   // همهٔ فریم‌های گمشده بین فریم‌های پردازش‌شده
    long   frames_missed_evaluable_ = 0;   // آن‌هایی که طبق مدل هدف قابل‌ارزیابی بودند
    bool   dump_target_cloud_       = false; // ذخیرهٔ PCD اطراف هدف مورد انتظار (برای بازبینی دستی)
    double dump_window_m_           = 1.5;   // نیم‌اندازهٔ پنجرهٔ XY حول هدف [m]
    double last_input_stamp_sec_    = -1.0;  // برای تشخیص شروع مجدد bag
    bool   time_domain_mismatch_    = false; // stamp ورودی با motion_start_time هم‌دامنه نیست
    long   bag_restarts_            = 0;     // تعداد دفعاتی که زمان bag به عقب برگشته (پخش مجدد)
    long   gap_discontinuities_     = 0;   // پرش‌های زمانی > ۵s (شمرده نمی‌شوند)
    std::vector<double> e2e_latency_ms_vec_;   // از رسیدن /fused_cloud تا رسیدن مارکرها
    std::vector<double> pipeline_ms_vec_;      // کل چرخهٔ نود فیوژن (/pipeline_runtime_ms)
    long e2e_invalid_n_ = 0;
    long latency_invalid_n_ = 0; // نمونه‌های منفی (تحویل نامرتب زیر فشار صف)

    // ── معیارهای ROI/تشخیص/FP (پروتکل §۲-§۴) ────────────────────────────────
    long frames_evaluable_ = 0;    // فریم‌هایی که حداقل یک هدف ارزیابی‌شونده داشتند
    long frames_detected_  = 0;    // فریم‌هایی با ≥۱ هدف confirmed-detected
    long frames_with_fp_   = 0;    // فریم‌هایی با ≥۱ FP داخل ROI
    long total_matched_    = 0;    // مجموع matchهای هدف-کاندید
    long total_fp_markers_ = 0;    // مجموع FPها
    std::vector<long>   n_in_roi_vec_;      // کاندیدهای داخل ROI در هر فریم
    std::vector<long>   raw_fp_points_vec_; // نقاط obstacle_cloud داخل ROI (قبل خوشه‌بندی)
    std::vector<double> det_rate_per_frame_; // نرخ تشخیص فریم (matched/targets_evaluable)
    std::vector<int>    fp_count_per_frame_; // تعداد FP در هر فریم

    // ── فایل‌ها ────────────────────────────────────────────────────────────
    std::ofstream f_frames_, f_timing_, f_summary_;
    std::string exp_dir_;
    bool files_open_ = false;
    bool table_header_written_ = false;

    // ── Subscriber ها ──────────────────────────────────────────────────────
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_input_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_ground_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_obstacle_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr sub_markers_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_seg_rt_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_pipeline_rt_;
};

#endif // EVALUATION_NODE_HPP_
