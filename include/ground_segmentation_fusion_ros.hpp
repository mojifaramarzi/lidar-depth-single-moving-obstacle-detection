#ifndef GROUND_SEGMENTATION_FUSION_ROS_HPP_
#define GROUND_SEGMENTATION_FUSION_ROS_HPP_

/******************************************************************************
 * Ground Segmentation + Obstacle Detection — Fusion Node
 *  نسخهٔ ۲ لیدار + ۱ دوربین عمق
 *
 * سنسورها (طبق all_sensors_tf.launch.py):
 *   لیدار ۱ → frame: airy1_link  (z=1.50, متمایل)   topic: /airy1/points
 *   لیدار ۲ → frame: airy2_link  (z=0.00, نزدیک کف) topic: /airy2/points
 *   دوربین عمق → frame: camera_depth_optical_frame   topic: /camera/camera/depth/color/points
 *
 * همهٔ ابرها با tf2 به target_frame (پیش‌فرض base_link) برده می‌شوند،
 * داون‌سیемпل جداگانه، سپس ادغام و crop تا max_range، سپس سگمنت و detection.
 *
 * الگوریتم‌ها: csf / gem / gpf
 * خروجی‌های obstacle:
 *   /obstacle_markers  ← جعبه‌های 3D (OBB) + شناسه track در RViz2
 *   /obstacle_poses    ← مرکز هر مانع
 *
 * Obstacle Detection:
 *   فیلتر چگالی پلاری + Adaptive Euclidean Clustering + OBB + ردیابی
 ******************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/search/kdtree.h>
#include <mutex>
#include <deque>
#include <algorithm>
#include <cmath>
#include <tf2/exceptions.h>
#include <chrono>

#include "ground_segmentation.hpp"
#include "obstacle_detection.hpp"

using PointT = pcl::PointXYZ;

struct FusionSegmentationOutput {
    pcl::PointCloud<PointT>::Ptr ground;
    pcl::PointCloud<PointT>::Ptr obstacle;
    FusionSegmentationOutput() {
        ground   = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
        obstacle = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    }
};

// ============================================================
//  Plugin Interface
// ============================================================
class FusionAlgorithmPlugin {
public:
    virtual ~FusionAlgorithmPlugin() = default;
    virtual std::string getName() const = 0;
    virtual void declareParameters(rclcpp::Node* node) = 0;
    virtual void fetchParameters(rclcpp::Node* node) = 0;
    virtual void process(const pcl::PointCloud<PointT>::Ptr& input,
                         FusionSegmentationOutput& output) = 0;
};

class CSFFusionPlugin : public FusionAlgorithmPlugin {
public:
    std::string getName() const override { return "csf"; }
    void declareParameters(rclcpp::Node* node) override;
    void fetchParameters(rclcpp::Node* node) override;
    void process(const pcl::PointCloud<PointT>::Ptr& input,
                 FusionSegmentationOutput& output) override;
private:
    GroundSegmentation seg_;
};

class GEMFusionPlugin : public FusionAlgorithmPlugin {
public:
    std::string getName() const override { return "gem"; }
    void declareParameters(rclcpp::Node* node) override;
    void fetchParameters(rclcpp::Node* node) override;
    void process(const pcl::PointCloud<PointT>::Ptr& input,
                 FusionSegmentationOutput& output) override;
private:
    GEMSegmentation seg_;
};

class GPFFusionPlugin : public FusionAlgorithmPlugin {
public:
    std::string getName() const override { return "gpf"; }
    void declareParameters(rclcpp::Node* node) override;
    void fetchParameters(rclcpp::Node* node) override;
    void process(const pcl::PointCloud<PointT>::Ptr& input,
                 FusionSegmentationOutput& output) override;
private:
    GPFSegmentation seg_;
};

// ============================================================
//  Fusion + Obstacle Detection Node
// ============================================================
class GroundSegmentationFusionNode : public rclcpp::Node {
public:
    GroundSegmentationFusionNode();

private:
    // شناسهٔ سنسورها (برای محافظت در برابر پردازش مجدد پیام تکراری)
    enum class SensorId : int { LIDAR1 = 0, LIDAR2 = 1, DEPTH = 2, COUNT = 3 };

    std::unique_ptr<FusionAlgorithmPlugin> createPlugin(const std::string& name);

    void lidar1Callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void lidar2Callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void depthCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void tryProcessFusion();

    // قبول/رد پیام بر اساس stamp + تشخیص پخش مجدد bag (--loop / replay)
    bool acceptMessage(const rclcpp::Time& stamp,
                       SensorId sensor,
                       const std::string& frame_id);

    void detectObstacles(const pcl::PointCloud<PointT>::Ptr& obstacle_cloud,
                         const std_msgs::msg::Header& header);

    void declareObstacleParameters();
    void fetchObstacleParameters();

    // تبدیل ابر به target_frame در زمان ref_stamp.
    // اگر motion_compensation فعال باشد، از فریم ثابت (fixed_frame_، مثلاً odom)
    // برای جبران حرکت ربات بین زمان ثبت ابر (msg.header.stamp) و ref_stamp
    // استفاده می‌شود. sensor→base_link ساکن است و به‌تنهایی حرکت را جبران نمی‌کند.
    pcl::PointCloud<PointT>::Ptr transformCloud(
        const sensor_msgs::msg::PointCloud2& msg,
        const std::string& source_frame,
        const std::string& target_frame,
        const rclcpp::Time& ref_stamp);

    // نزدیک‌ترین پیام بافر به stamp مرجع
    sensor_msgs::msg::PointCloud2::SharedPtr nearestMsg(
        const std::deque<sensor_msgs::msg::PointCloud2::SharedPtr>& buf,
        const rclcpp::Time& ref) const;

    pcl::PointCloud<PointT>::Ptr voxelDownsample(
        const pcl::PointCloud<PointT>::Ptr& cloud, double leaf_size);

    pcl::PointCloud<PointT>::Ptr cropByRange(
        const pcl::PointCloud<PointT>::Ptr& cloud, double max_range);

    pcl::PointCloud<PointT>::Ptr cropByZMin(
        const pcl::PointCloud<PointT>::Ptr& cloud, double z_min);

    // PassThrough روی ابر فیوژن‌شده — یک فیلتر با فیلد و بازهٔ داده‌شده
    pcl::PointCloud<PointT>::Ptr applyPassThrough(
        const pcl::PointCloud<PointT>::Ptr& cloud,
        const std::string& field,
        double min_val,
        double max_val);

    // ── تأیید obstacle دوربین با شواهد لیدار (پورت از نسخهٔ استاتیک) ──────
    // در معماری raw-fusion این نسخه، منشأ سنسور نقاط obstacle بعد از
    // segmentation مشخص نیست؛ این تابع با تطابق شعاعی هر نقطهٔ obstacle را
    // به depth_ds یا ابرهای لیدار نسبت می‌دهد (اولویت با لیدار — نقاطی که
    // در هم‌پوشانی هر دو سنسورند نیازی به تأیید ندارند).
    void splitObstaclePointsBySource(
        const pcl::PointCloud<PointT>::Ptr& obstacle,
        const pcl::PointCloud<PointT>::Ptr& depth_cloud,
        const pcl::PointCloud<PointT>::Ptr& lidar1_cloud,
        const pcl::PointCloud<PointT>::Ptr& lidar2_cloud,
        pcl::PointCloud<PointT>::Ptr& depth_obstacle,
        pcl::PointCloud<PointT>::Ptr& lidar_obstacle);

    // خوشه‌های obstacle با منشأ دوربین فقط وقتی قبول می‌شوند که حداقل
    // depth_confirm_min_lidar_points_ نقطهٔ obstacle لیدار در شعاع
    // depth_confirm_radius_xy_ (و محدودهٔ depth_confirm_max_dz_) مرکز
    // خوشه وجود داشته باشد. مانع LiDAR-only همیشه معتبر می‌ماند.
    pcl::PointCloud<PointT>::Ptr filterDepthObstaclesByLidar(
        const pcl::PointCloud<PointT>::Ptr& depth_obstacles,
        const pcl::PointCloud<PointT>::Ptr& lidar_obstacles);

    void publishCloud(
        const std_msgs::msg::Header& header,
        const pcl::PointCloud<PointT>::Ptr& cloud,
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub);

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar1_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar2_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr depth_sub_;

    std::unique_ptr<FusionAlgorithmPlugin> algorithm_;
    std::string algorithm_name_;

    // ── Publishers ───────────────────────────────────────────────────────
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fused_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr algo_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr algo_obstacle_pub_;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obstacle_markers_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr obstacle_poses_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr board_poses_pub_;   // فقط صفحه‌ها
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr box_poses_pub_;     // فقط جعبه‌ها
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr seg_runtime_pub_;  // runtime سگمنتاسیون [ms]
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pipeline_runtime_pub_;  // کل زمان یک چرخه: شروع پردازش → انتشار مارکرها [ms]

    // ── Parameters ───────────────────────────────────────────────────────
    std::string lidar1_topic_;     // پیش‌فرض: /airy1/points  (frame: airy1_link)
    std::string lidar2_topic_;     // پیش‌فرض: /airy2/points  (frame: airy2_link)
    std::string depth_topic_;      // پیش‌فرض: /camera/camera/depth/color/points
    // ── فعال/غیرفعال کردن هر سنسور (false = عدم subscribe و عدم انتظار در sync) ──
    bool   enable_lidar1_ = true;
    bool   enable_lidar2_ = true;
    bool   enable_depth_  = true;
    std::string target_frame_;     // پیش‌فرض: base_link (باید با فریم فایل‌های GT یکی باشد)
    double lidar_voxel_leaf_;
    double depth_voxel_leaf_;
    double max_range_;             // [m] حذف نقاط دورتر از این (ROI)
    double z_min_crop_;            // [m] حذف نقاط پایین‌تر از این (−1000 = غیرفعال)
    bool   use_passthrough_;       // فیلتر ۱ (فعال/غیرفعال)
    std::string passthrough_field_;// نام فیلد ۱ ("x" | "y" | "z")
    double passthrough_min_;       // حد پایین بازهٔ ۱
    double passthrough_max_;       // حد بالای بازهٔ ۱
    bool   use_passthrough2_;      // فیلتر ۲
    std::string passthrough2_field_;
    double passthrough2_min_;
    double passthrough2_max_;
    // ── پاس‌تروی داینامیک x (پنجرهٔ ثابت در فریم world) ──────────────
    bool   passthrough2_dynamic_ = false;  // مرز دورِ x با سرعت ربات حرکت کند
    double passthrough2_dyn_speed_ = 0.5;  // [m/s] سرعت ربات
    double passthrough2_dyn_t0_ = -1.0;    // [s] زمان شروع حرکت (دامنهٔ ref-stamp؛ <0 = اولین فریم)
    double passthrough2_dyn_d0_ = 2.9;     // [m] فاصلهٔ اولیهٔ مانع از ربات
    double passthrough2_dyn_stop_ = 0.9;   // [m] فاصلهٔ توقف ربات از مانع (کف bound)
    double passthrough2_dyn_margin_ = 0.3; // [m] حاشیهٔ اطمینان پشت مانع
    double first_ref_sec_ = -1.0;          // stamp اولین فریم پردازش‌شده (حالت t0 خودکار)
    bool   use_passthrough3_;      // فیلتر ۳
    std::string passthrough3_field_;
    double passthrough3_min_;
    double passthrough3_max_;
    double min_process_interval_;  // [s] حداقل فاصله بین دو پردازش (throttle)

    // ── تأیید obstacle دوربین با لیدار (پورت از نسخهٔ استاتیک) ───────────
    bool   confirm_depth_with_lidar_   = true;
    double depth_match_radius_         = 0.05;  // [m] شعاع نسبت‌دادن نقطهٔ obstacle به منشأ سنسور
    double depth_cluster_tolerance_    = 0.25;  // [m] تلرانس خوشه‌بندی نقاط obstacle دوربین
    int    depth_min_cluster_points_   = 3;     // حداقل نقاط یک خوشهٔ معتبر دوربین
    double depth_confirm_radius_xy_    = 0.45;  // [m] شعاع تطابق XY (در حرکت بزرگ‌تر از استاتیک: 0.35)
    double depth_confirm_max_dz_       = 0.30;  // [m] حداکثر اختلاف ارتفاع با شواهد لیدار
    int    depth_confirm_min_lidar_points_ = 2; // حداقل نقاط لیدار برای تأیید یک خوشهٔ دوربین

    // ── Obstacle Detection ───────────────────────────────────────────────
    ObstacleDetector obstacle_detector_;
    rclcpp::Time last_obstacle_stamp_{0, 0, RCL_ROS_TIME};
    bool has_last_stamp_ = false;

    rclcpp::Time last_process_time_{0, 0, RCL_ROS_TIME};   // برای throttle
    bool has_last_process_ = false;

    // آخرین پیام هر سنسور + آخرین استamp پردازش‌شدهٔ آن سنسور
    // (تا پیام‌های تکراری/قدیمی یک سنسور باعث پردازش مجدد همان داده نشوند؛
    //  در صورت برگشت استamp (پخش مجدد bag) در acceptMessage ریست می‌شود)
    // بافر کوچک per-sensor (به‌جای نگه‌داشتن فقط آخرین پیام)
    static constexpr size_t kSensorBufSize = 10;
    std::deque<sensor_msgs::msg::PointCloud2::SharedPtr> lidar1_buf_;
    std::deque<sensor_msgs::msg::PointCloud2::SharedPtr> lidar2_buf_;
    std::deque<sensor_msgs::msg::PointCloud2::SharedPtr> depth_buf_;

    // stamp مرجع آخرین فریم پردازش‌شده (جلوگیری از پردازش دوبارهٔ همان فریم)
    rclcpp::Time last_ref_stamp_{0, 0, RCL_ROS_TIME};
    bool has_last_ref_ = false;

    // جبران آفست ساعت دوربین [ms] (اگر stamp_doctor استفاده می‌شود: 0)
    double depth_stamp_shift_ms_ = 0.0;

    // جبران آفست ساعت لیدارها [ms] — مثل دوربین؛ مقدار = میزان عقب‌افتادگی
    // ساعت آن سنسور نسبت به مرجع (با stamp_sync_check.py اندازه شود)
    double lidar1_stamp_shift_ms_ = 0.0;
    double lidar2_stamp_shift_ms_ = 0.0;

    // جبران حرکت ربات با TF پیشرفته از طریق فریم ثابت
    bool        use_motion_comp_ = false;
    std::string fixed_frame_     = "odom";

    // ── سنسور اصلی + کنترل هم‌زمانی ──────────────────────────────────────
    // فقط callback سنسور اصلی (اولین سنسور فعال) پردازش را شروع می‌کند؛ پس هر فریم
    // لیدار دقیقاً یک‌بار پردازش می‌شود و stamp خروجی = stamp سنسور اصلی است.
    SensorId primarySensor() const {
        return enable_lidar1_ ? SensorId::LIDAR1
             : enable_lidar2_ ? SensorId::LIDAR2 : SensorId::DEPTH;
    }
    bool   require_all_sensors_ = true;
    double max_sync_diff_      = 0.0;    // [s] ≤0 = خاموش
    long   sync_skip_count_    = 0;
    long   sync_ok_count_      = 0;
    double sync_diff_sum_ms_   = 0.0;
    double sync_diff_max_ms_   = 0.0;

    long tf_drop_count_ = 0;             // فریم‌های قطره‌شده به علت TF
    long motion_comp_fallback_count_ = 0; // دفعاتی که جبران حرکت در دسترس نبود
    rclcpp::Time last_fused_stamp_[static_cast<int>(SensorId::COUNT)] = {
        rclcpp::Time(0, 0, RCL_ROS_TIME),
        rclcpp::Time(0, 0, RCL_ROS_TIME),
        rclcpp::Time(0, 0, RCL_ROS_TIME)};
    std::mutex buffer_mutex_;
};

#endif // GROUND_SEGMENTATION_FUSION_ROS_HPP_
