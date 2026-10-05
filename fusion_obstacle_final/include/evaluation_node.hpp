#ifndef EVALUATION_NODE_HPP_
#define EVALUATION_NODE_HPP_

/******************************************************************************
 * EvaluationNode — نود ارزیابی (نسخه بدون Ground Truth)
 * نسخهٔ اصلاح‌شده برای سناریوی APPROACH:
 *   ربات با سرعت approach_speed [m/s] به سمت مانع ثابت حرکت می‌کند.
 *
 * کاملاً مجزا از نودهای پردازش؛ فقط subscribe می‌کند:
 *
 *   input_topic    ← ابر ورودی پردازش (/fused_cloud یا ابر خام سنسور)
 *   ground_topic   ← /ground_cloud
 *   obstacle_topic ← /obstacle_cloud
 *   markers_topic  ← /obstacle_markers  (جعبه‌های OBB)
 *
 * برای هر فریم همگام:
 *   - تعداد نقاط input/ground/obstacle و تعداد مارکرهای تشخیص را ثبت می‌کند
 *   - latency را به‌صورت «رسیدن input → رسیدن ground» ثبت می‌کند
 *   - در سناریوی approach: فاصلهٔ مورد انتظار = distance_m − approach_speed·t
 *     و معیارهای first/closest detection range گزارش می‌شود
 *
 * خروجی‌ها در:  output_dir/<experiment_id>/
 *   frames.csv  timing.csv  summary.txt
 * و یک ردیف جمع در: output_dir/results_table.csv
 *
 * سازگاری با نسخهٔ قبلی: approach_speed=0 → رفتار دقیقاً مثل قبل (فاصله ثابت)
 ******************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <cstdint>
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

    // ── خروجی ──────────────────────────────────────────────────────────────
    void openCsvFiles();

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
                             // STATIC  : فاصلهٔ nominal ثابت (-1 = نامشخص)
    double approach_speed_;  // [m/s] سرعت ربات به سمت مانع (0 = سناریوی ثابت قبلی)
    double motion_start_time_ = -1.0;  // [s] زمان شروع حرکت در دامنهٔ stamp (<0 = اولین فریم)
    bool   use_x_distance_ = false;  // true = فاصله/خطا فقط روی محور x محاسبه شود
    std::string sensor_;     // برچسب سنسور/پیکربندی (مثلاً fusion_2lidar_1depth)
    std::string scenario_;   // برچسب سناریو (مثلاً approach_05mps)

    // ── وضعیت سناریوی approach ─────────────────────────────────────────────
    double first_input_stamp_sec_ = -1.0;  // stamp اولین فریم ورودی (t0)
    bool   has_first_det_ = false;
    double first_det_range_ = std::numeric_limits<double>::quiet_NaN();
    double min_det_range_   = std::numeric_limits<double>::infinity();

    // ── بافر پیام‌ها ───────────────────────────────────────────────────────
    // پیام‌های ground/obstacle/markers با stamp هدر کلید می‌شوند؛
    // ابر ورودی با شماره رسیدن (id) — تا تکرار stamp در --loop bag هم پردازش شود
    std::vector<InputArrival> input_arrivals_;
    std::map<rclcpp::Time, Timed<sensor_msgs::msg::PointCloud2>> ground_buf_;
    std::map<rclcpp::Time, Timed<sensor_msgs::msg::PointCloud2>> obstacle_buf_;
    std::map<rclcpp::Time, Timed<visualization_msgs::msg::MarkerArray>> markers_buf_;
    std::unordered_set<std::uint64_t> processed_ids_;
    std::uint64_t next_arrival_id_ = 1;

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
    long latency_invalid_n_ = 0; // نمونه‌های منفی (تحویل نامرتب زیر فشار صف)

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
};

#endif // EVALUATION_NODE_HPP_
