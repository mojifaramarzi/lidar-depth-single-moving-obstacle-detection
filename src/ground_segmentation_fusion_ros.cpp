#include "ground_segmentation_fusion_ros.hpp"

#include <algorithm>
#include <cmath>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer_interface.h>

// ╔══════════════════════════════════════════════════════════════╗
// ║  Plugin Implementations (CSF / GEM / GPF)                  ║
// ╚══════════════════════════════════════════════════════════════╝

void CSFFusionPlugin::declareParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->declare_parameter("csf.invert_z",           p.invert_z);
    node->declare_parameter("csf.enable_csf",         p.enable_csf);
    node->declare_parameter("csf.enable_voxel",       p.enable_voxel);
    node->declare_parameter("csf.enable_passthrough", p.enable_passthrough);
    node->declare_parameter("csf.enable_outlier",     p.enable_outlier);
    node->declare_parameter("csf.enable_ransac1",     p.enable_ransac1);
    node->declare_parameter("csf.enable_ransac2",     p.enable_ransac2);
    node->declare_parameter("csf.cloth_resolution",    p.cloth_resolution);
    node->declare_parameter("csf.rigidness",           p.rigidness);
    node->declare_parameter("csf.time_step",           p.time_step);
    node->declare_parameter("csf.class_threshold",     p.class_threshold);
    node->declare_parameter("csf.low_band_min", p.low_band_min);
    node->declare_parameter("csf.iterations",          p.iterations);
    node->declare_parameter("csf.normal_k_search",     p.normal_k_search);
    node->declare_parameter("csf.normal_z_threshold",  p.normal_z_threshold);
    node->declare_parameter("csf.voxel_leaf_x",        p.voxel_leaf_x);
    node->declare_parameter("csf.voxel_leaf_y",        p.voxel_leaf_y);
    node->declare_parameter("csf.voxel_leaf_z",        p.voxel_leaf_z);
    node->declare_parameter("csf.passthrough_min_z",   p.passthrough_min_z);
    node->declare_parameter("csf.passthrough_max_z",   p.passthrough_max_z);
    node->declare_parameter("csf.radius_search",       p.radius_search);
    node->declare_parameter("csf.min_neighbors",       p.min_neighbors);
    node->declare_parameter("csf.ransac_max_iterations",     p.ransac_max_iterations);
    node->declare_parameter("csf.ransac_distance_threshold", p.ransac_distance_threshold);
    node->declare_parameter("csf.ransac_eps_angle_deg",      p.ransac_eps_angle_deg);
    node->declare_parameter("csf.ransac_inlier_threshold",   p.ransac_inlier_threshold);
}

void CSFFusionPlugin::fetchParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->get_parameter("csf.invert_z",           p.invert_z);
    node->get_parameter("csf.enable_csf",         p.enable_csf);
    node->get_parameter("csf.enable_voxel",       p.enable_voxel);
    node->get_parameter("csf.enable_passthrough", p.enable_passthrough);
    node->get_parameter("csf.enable_outlier",     p.enable_outlier);
    node->get_parameter("csf.enable_ransac1",     p.enable_ransac1);
    node->get_parameter("csf.enable_ransac2",     p.enable_ransac2);
    node->get_parameter("csf.cloth_resolution",    p.cloth_resolution);
    node->get_parameter("csf.rigidness",           p.rigidness);
    node->get_parameter("csf.time_step",           p.time_step);
    node->get_parameter("csf.class_threshold",     p.class_threshold);
    node->get_parameter("csf.low_band_min", p.low_band_min);
    node->get_parameter("csf.iterations",          p.iterations);
    node->get_parameter("csf.normal_k_search",     p.normal_k_search);
    node->get_parameter("csf.normal_z_threshold",  p.normal_z_threshold);
    node->get_parameter("csf.voxel_leaf_x",        p.voxel_leaf_x);
    node->get_parameter("csf.voxel_leaf_y",        p.voxel_leaf_y);
    node->get_parameter("csf.voxel_leaf_z",        p.voxel_leaf_z);
    node->get_parameter("csf.passthrough_min_z",   p.passthrough_min_z);
    node->get_parameter("csf.passthrough_max_z",   p.passthrough_max_z);
    node->get_parameter("csf.radius_search",       p.radius_search);
    node->get_parameter("csf.min_neighbors",       p.min_neighbors);
    node->get_parameter("csf.ransac_max_iterations",     p.ransac_max_iterations);
    node->get_parameter("csf.ransac_distance_threshold", p.ransac_distance_threshold);
    node->get_parameter("csf.ransac_eps_angle_deg",      p.ransac_eps_angle_deg);
    node->get_parameter("csf.ransac_inlier_threshold",   p.ransac_inlier_threshold);
}

void CSFFusionPlugin::process(const pcl::PointCloud<PointT>::Ptr& input,
                              FusionSegmentationOutput& output)
{
    SegmentationOutput csf_out, ransac1_out, ransac2_out, final_out;
    seg_.process(input, csf_out, ransac1_out, ransac2_out, final_out);
    *output.ground   = *final_out.ground;
    *output.obstacle = *final_out.obstacle;
}

void GEMFusionPlugin::declareParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->declare_parameter("gem.invert_z",           p.invert_z);
    node->declare_parameter("gem.lidar_height",       p.lidar_height);
    node->declare_parameter("gem.cell_size",          p.cell_size);
    node->declare_parameter("gem.th_ground",          p.th_ground);
    node->declare_parameter("gem.low_band_min",       p.low_band_min);
    node->declare_parameter("gem.th_height_diff",     p.th_height_diff);
    node->declare_parameter("gem.min_cell_points",    p.min_cell_points);
    node->declare_parameter("gem.smooth_radius",      p.smooth_radius);
    node->declare_parameter("gem.normal_k_search",    p.normal_k_search);
    node->declare_parameter("gem.normal_z_threshold", p.normal_z_threshold);
    node->declare_parameter("gem.voxel_leaf_x",       p.voxel_leaf_x);
    node->declare_parameter("gem.voxel_leaf_y",       p.voxel_leaf_y);
    node->declare_parameter("gem.voxel_leaf_z",       p.voxel_leaf_z);
    node->declare_parameter("gem.passthrough_min_z",  p.passthrough_min_z);
    node->declare_parameter("gem.passthrough_max_z",  p.passthrough_max_z);
    node->declare_parameter("gem.radius_search",      p.radius_search);
    node->declare_parameter("gem.min_neighbors",      p.min_neighbors);
}

void GEMFusionPlugin::fetchParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->get_parameter("gem.invert_z",           p.invert_z);
    node->get_parameter("gem.lidar_height",       p.lidar_height);
    node->get_parameter("gem.cell_size",          p.cell_size);
    node->get_parameter("gem.th_ground",          p.th_ground);
    node->get_parameter("gem.low_band_min",       p.low_band_min);
    node->get_parameter("gem.th_height_diff",     p.th_height_diff);
    node->get_parameter("gem.min_cell_points",    p.min_cell_points);
    node->get_parameter("gem.smooth_radius",      p.smooth_radius);
    node->get_parameter("gem.normal_k_search",    p.normal_k_search);
    node->get_parameter("gem.normal_z_threshold", p.normal_z_threshold);
    node->get_parameter("gem.voxel_leaf_x",       p.voxel_leaf_x);
    node->get_parameter("gem.voxel_leaf_y",       p.voxel_leaf_y);
    node->get_parameter("gem.voxel_leaf_z",       p.voxel_leaf_z);
    node->get_parameter("gem.passthrough_min_z",  p.passthrough_min_z);
    node->get_parameter("gem.passthrough_max_z",  p.passthrough_max_z);
    node->get_parameter("gem.radius_search",      p.radius_search);
    node->get_parameter("gem.min_neighbors",      p.min_neighbors);
}

void GEMFusionPlugin::process(const pcl::PointCloud<PointT>::Ptr& input,
                              FusionSegmentationOutput& output)
{
    SegmentationOutput gem_out, final_out;
    seg_.process(input, gem_out, final_out);
    *output.ground   = *final_out.ground;
    *output.obstacle = *final_out.obstacle;
}

void GPFFusionPlugin::declareParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->declare_parameter("gpf.invert_z",           p.invert_z);
    node->declare_parameter("gpf.ground_z_hint",      p.ground_z_hint);
    node->declare_parameter("gpf.num_iter",           p.num_iter);
    node->declare_parameter("gpf.num_lpr",            p.num_lpr);
    node->declare_parameter("gpf.th_seeds",           p.th_seeds);
    node->declare_parameter("gpf.th_dist",            p.th_dist);
    node->declare_parameter("gpf.low_band_min",       p.low_band_min);
    node->declare_parameter("gpf.normal_k_search",    p.normal_k_search);
    node->declare_parameter("gpf.normal_z_threshold", p.normal_z_threshold);
    node->declare_parameter("gpf.voxel_leaf_x",       p.voxel_leaf_x);
    node->declare_parameter("gpf.voxel_leaf_y",       p.voxel_leaf_y);
    node->declare_parameter("gpf.voxel_leaf_z",       p.voxel_leaf_z);
    node->declare_parameter("gpf.passthrough_min_z",  p.passthrough_min_z);
    node->declare_parameter("gpf.passthrough_max_z",  p.passthrough_max_z);
    node->declare_parameter("gpf.radius_search",      p.radius_search);
    node->declare_parameter("gpf.min_neighbors",      p.min_neighbors);
}

void GPFFusionPlugin::fetchParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->get_parameter("gpf.invert_z",           p.invert_z);
    node->get_parameter("gpf.ground_z_hint",      p.ground_z_hint);
    node->get_parameter("gpf.num_iter",           p.num_iter);
    node->get_parameter("gpf.num_lpr",            p.num_lpr);
    node->get_parameter("gpf.th_seeds",           p.th_seeds);
    node->get_parameter("gpf.th_dist",            p.th_dist);
    node->get_parameter("gpf.low_band_min",       p.low_band_min);
    node->get_parameter("gpf.normal_k_search",    p.normal_k_search);
    node->get_parameter("gpf.normal_z_threshold", p.normal_z_threshold);
    node->get_parameter("gpf.voxel_leaf_x",       p.voxel_leaf_x);
    node->get_parameter("gpf.voxel_leaf_y",       p.voxel_leaf_y);
    node->get_parameter("gpf.voxel_leaf_z",       p.voxel_leaf_z);
    node->get_parameter("gpf.passthrough_min_z",  p.passthrough_min_z);
    node->get_parameter("gpf.passthrough_max_z",  p.passthrough_max_z);
    node->get_parameter("gpf.radius_search",      p.radius_search);
    node->get_parameter("gpf.min_neighbors",      p.min_neighbors);
}

void GPFFusionPlugin::process(const pcl::PointCloud<PointT>::Ptr& input,
                              FusionSegmentationOutput& output)
{
    SegmentationOutput gpf_out, final_out;
    seg_.process(input, gpf_out, final_out);
    *output.ground   = *final_out.ground;
    *output.obstacle = *final_out.obstacle;
}


// ╔══════════════════════════════════════════════════════════════╗
// ║  GroundSegmentationFusionNode + Obstacle Detection          ║
// ║  نسخهٔ ۲ لیدار + ۱ دوربین عمق                               ║
// ╚══════════════════════════════════════════════════════════════╝

GroundSegmentationFusionNode::GroundSegmentationFusionNode()
    : Node("ground_segmentation_fusion_node")
{
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ── سنسورها — نام topicها باید با driverهای واقعی هم‌خوانی داشته باشد.
    //    frame_id هر ابر از هدر پیام خوانده می‌شود و با TF لانچ‌فایل
    //    (airy1_link / airy2_link / camera_depth_optical_frame) به base_link
    //    تبدیل می‌شود؛ پس نام‌گذاری frame در درایورها باید مطابق لانچ باشد.
    declare_parameter("algorithm",       std::string("csf"));
    declare_parameter("lidar1_topic",    std::string("/airy1/points"));
    declare_parameter("fusion.enable_lidar1", true);
    declare_parameter("fusion.enable_lidar2", true);
    declare_parameter("fusion.enable_depth",  true);
    declare_parameter("lidar2_topic",    std::string("/airy2/points"));
    declare_parameter("depth_topic",     std::string("/camera/camera/depth/color/points"));
    declare_parameter("target_frame",    std::string("base_link"));
    declare_parameter("lidar_voxel_leaf", 0.05);
    declare_parameter("depth_voxel_leaf", 0.05);
    declare_parameter("max_range",            12.0);   // [m] ROI crop
    declare_parameter("z_min_crop",           -1000.0); // [m] حذف نقاط پایین‌تر از این (−1000 = off)
    declare_parameter("min_process_interval", 0.10);   // [s] throttle (0 = خاموش)
    // اختلاف stamp مجاز بین سنسورهای فعال در یک فریم [s]؛ فریم‌های ناهم‌زمان رد و
    // شمرده می‌شوند. ≤0 = کنترل خاموش.
    declare_parameter("max_sync_diff", 0.0);
    // true = تا وقتی همهٔ سنسورهای فعال حداقل یک پیام نداشته‌اند پردازش نکن
    // (فریم‌های ابتدایی با یک لیدار، بدنهٔ ربات را مانع نشان می‌دادند و آمار را خراب می‌کردند)
    declare_parameter("require_all_sensors", true);
    declare_parameter("depth_stamp_shift_ms", 0.0);
    declare_parameter("lidar1_stamp_shift_ms", 0.0);  // جبران آفست ساعت لیدار 1
    declare_parameter("lidar2_stamp_shift_ms", 0.0);  // جبران آفست ساعت لیدار 2
    // (جبران آفست دوربین با depth_stamp_shift_ms بالا)
    declare_parameter("motion_compensation", false);  // جبران حرکت با TF از طریق fixed_frame
    declare_parameter("fixed_frame", std::string("odom"));
    declare_parameter("fusion.use_passthrough", false);  // PassThrough روی ابر فیوژن
    declare_parameter("fusion.passthrough_field", std::string("z"));
    declare_parameter("fusion.passthrough_min", -1000.0);
    declare_parameter("fusion.passthrough_max",  1000.0);
    declare_parameter("fusion.use_passthrough2", false);
    declare_parameter("fusion.passthrough2_field", std::string("x"));
    declare_parameter("fusion.passthrough2_min", -1000.0);
    declare_parameter("fusion.passthrough2_max",  1000.0);
    declare_parameter("fusion.passthrough2_dynamic", false);
    declare_parameter("fusion.passthrough2_dyn_speed", 0.5);
    declare_parameter("fusion.passthrough2_dyn_t0", -1.0);
    declare_parameter("fusion.passthrough2_dyn_d0", 2.9);
    declare_parameter("fusion.passthrough2_dyn_stop", 0.9);
    declare_parameter("fusion.passthrough2_dyn_margin", 0.3);
    declare_parameter("fusion.use_passthrough3", false);
    declare_parameter("fusion.passthrough3_field", std::string("y"));
    declare_parameter("fusion.passthrough3_min", -1000.0);
    declare_parameter("fusion.passthrough3_max",  1000.0);

    // تأیید obstacle دوربین با obstacle لیدار (پورت از نسخهٔ استاتیک):
    // مانع LiDAR-only همیشه معتبر می‌ماند، اما خوشه‌های Camera-only فقط
    // در صورت تطابق مکانی با شواهد لیدار قبول می‌شوند. چون در این نسخه
    // segmentation روی ابر ادغامی انجام می‌شود، منشأ هر نقطهٔ obstacle با
    // تطابق شعاعی (fusion.depth_match_radius) با ابرهای هر سنسور بازسازی
    // می‌شود و سپس همان منطق خوشه‌ای نسخهٔ استاتیک اعمال می‌گردد.
    declare_parameter("fusion.confirm_depth_with_lidar", true);
    declare_parameter("fusion.depth_match_radius",             0.05); // [m]
    declare_parameter("fusion.depth_cluster_tolerance",        0.25); // [m]
    declare_parameter("fusion.depth_min_cluster_points",       3);
    declare_parameter("fusion.depth_confirm_radius_xy",        0.45); // [m] (استاتیک: 0.35 — در حرکت عدم‌هم‌زمانی سنسورها بیشتر است)
    declare_parameter("fusion.depth_confirm_max_dz",           0.30); // [m]
    declare_parameter("fusion.depth_confirm_min_lidar_points", 2);

    get_parameter("algorithm",       algorithm_name_);
    get_parameter("lidar1_topic",    lidar1_topic_);
    get_parameter("fusion.enable_lidar1", enable_lidar1_);
    get_parameter("fusion.enable_lidar2", enable_lidar2_);
    get_parameter("fusion.enable_depth",  enable_depth_);
    get_parameter("lidar2_topic",    lidar2_topic_);
    get_parameter("depth_topic",     depth_topic_);
    get_parameter("target_frame",    target_frame_);
    get_parameter("lidar_voxel_leaf", lidar_voxel_leaf_);
    get_parameter("depth_voxel_leaf", depth_voxel_leaf_);
    get_parameter("max_range",            max_range_);
    get_parameter("z_min_crop",           z_min_crop_);
    get_parameter("min_process_interval", min_process_interval_);
    get_parameter("max_sync_diff", max_sync_diff_);
    get_parameter("require_all_sensors", require_all_sensors_);
    get_parameter("depth_stamp_shift_ms", depth_stamp_shift_ms_);
    get_parameter("lidar1_stamp_shift_ms", lidar1_stamp_shift_ms_);
    get_parameter("lidar2_stamp_shift_ms", lidar2_stamp_shift_ms_);
    get_parameter("motion_compensation", use_motion_comp_);
    get_parameter("fixed_frame", fixed_frame_);
    get_parameter("fusion.use_passthrough", use_passthrough_);
    get_parameter("fusion.passthrough_field", passthrough_field_);
    get_parameter("fusion.passthrough_min", passthrough_min_);
    get_parameter("fusion.passthrough_max", passthrough_max_);
    get_parameter("fusion.use_passthrough2", use_passthrough2_);
    get_parameter("fusion.passthrough2_field", passthrough2_field_);
    get_parameter("fusion.passthrough2_min", passthrough2_min_);
    get_parameter("fusion.passthrough2_max", passthrough2_max_);
    get_parameter("fusion.passthrough2_dynamic", passthrough2_dynamic_);
    get_parameter("fusion.passthrough2_dyn_speed", passthrough2_dyn_speed_);
    get_parameter("fusion.passthrough2_dyn_t0", passthrough2_dyn_t0_);
    get_parameter("fusion.passthrough2_dyn_d0", passthrough2_dyn_d0_);
    get_parameter("fusion.passthrough2_dyn_stop", passthrough2_dyn_stop_);
    get_parameter("fusion.passthrough2_dyn_margin", passthrough2_dyn_margin_);
    get_parameter("fusion.use_passthrough3", use_passthrough3_);
    get_parameter("fusion.passthrough3_field", passthrough3_field_);
    get_parameter("fusion.passthrough3_min", passthrough3_min_);
    get_parameter("fusion.passthrough3_max", passthrough3_max_);
    get_parameter("fusion.confirm_depth_with_lidar", confirm_depth_with_lidar_);
    get_parameter("fusion.depth_match_radius",             depth_match_radius_);
    get_parameter("fusion.depth_cluster_tolerance",        depth_cluster_tolerance_);
    get_parameter("fusion.depth_min_cluster_points",       depth_min_cluster_points_);
    get_parameter("fusion.depth_confirm_radius_xy",        depth_confirm_radius_xy_);
    get_parameter("fusion.depth_confirm_max_dz",           depth_confirm_max_dz_);
    get_parameter("fusion.depth_confirm_min_lidar_points", depth_confirm_min_lidar_points_);

    // مقادیر نامعتبر پارامترها را به بازهٔ امن برگردان
    if (depth_match_radius_       <= 0.0) depth_match_radius_       = 0.05;
    if (depth_cluster_tolerance_  <= 0.0) depth_cluster_tolerance_  = 0.25;
    if (depth_confirm_radius_xy_  <= 0.0) depth_confirm_radius_xy_  = 0.45;
    if (depth_confirm_max_dz_     <= 0.0) depth_confirm_max_dz_     = 0.30;
    depth_min_cluster_points_       = std::max(1, depth_min_cluster_points_);
    depth_confirm_min_lidar_points_ = std::max(1, depth_confirm_min_lidar_points_);

    algorithm_ = createPlugin(algorithm_name_);
    if (!algorithm_) {
        RCLCPP_ERROR(get_logger(),
            "Algorithm '%s' invalid, falling back to csf.",
            algorithm_name_.c_str());
        algorithm_ = std::make_unique<CSFFusionPlugin>();
        algorithm_name_ = "csf";
    }
    algorithm_->declareParameters(this);
    algorithm_->fetchParameters(this);

    // ── پارامترهای Obstacle Detection ────────────────────────────────────
    declareObstacleParameters();
    fetchObstacleParameters();

    // ── Publishers ───────────────────────────────────────────────────────
    fused_pub_         = create_publisher<sensor_msgs::msg::PointCloud2>("/fused_cloud",        10);
    ground_pub_        = create_publisher<sensor_msgs::msg::PointCloud2>("/ground_cloud",       10);
    obstacle_pub_      = create_publisher<sensor_msgs::msg::PointCloud2>("/obstacle_cloud",     10);
    algo_ground_pub_   = create_publisher<sensor_msgs::msg::PointCloud2>("/algo/ground",        10);
    algo_obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/algo/obstacle",      10);

    obstacle_markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/obstacle_markers", 10);
    obstacle_poses_pub_   = create_publisher<geometry_msgs::msg::PoseArray>("/obstacle_poses", 10);
    board_poses_pub_      = create_publisher<geometry_msgs::msg::PoseArray>("/board_poses", 10);
    box_poses_pub_        = create_publisher<geometry_msgs::msg::PoseArray>("/box_poses", 10);
    seg_runtime_pub_      = create_publisher<std_msgs::msg::Float64>("/seg_runtime_ms", 100);
    pipeline_runtime_pub_ = create_publisher<std_msgs::msg::Float64>("/pipeline_runtime_ms", 100);

    // ── Subscribers ──────────────────────────────────────────────────────
    // subscribe فقط برای سنسورهای فعال (غیرفعال = هیچ پیامی مصرف نمی‌شود)
    if (enable_lidar1_)
        lidar1_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            lidar1_topic_, rclcpp::QoS(10).reliable(),
            std::bind(&GroundSegmentationFusionNode::lidar1Callback, this, std::placeholders::_1));

    if (enable_lidar2_)
        lidar2_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            lidar2_topic_, rclcpp::QoS(10).reliable(),
            std::bind(&GroundSegmentationFusionNode::lidar2Callback, this, std::placeholders::_1));

    if (enable_depth_)
        depth_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            depth_topic_, rclcpp::QoS(10).reliable(),
            std::bind(&GroundSegmentationFusionNode::depthCallback, this, std::placeholders::_1));

    auto& op = obstacle_detector_.params;
    RCLCPP_INFO(get_logger(), "================================================");
    RCLCPP_INFO(get_logger(), "  Ground Segmentation + Obstacle Detection");
    RCLCPP_INFO(get_logger(), "  (2x LiDAR + 1x Depth Camera fusion)");
    RCLCPP_INFO(get_logger(), "  Algorithm     : %s", algorithm_name_.c_str());
    RCLCPP_INFO(get_logger(), "  LiDAR 1 topic : %s", lidar1_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  LiDAR 2 topic : %s", lidar2_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  Depth topic   : %s", depth_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  Target frame  : %s", target_frame_.c_str());
    RCLCPP_INFO(get_logger(), "  [Sensors] L1: %s | L2: %s | Depth: %s",
        enable_lidar1_ ? "ON" : "OFF", enable_lidar2_ ? "ON" : "OFF",
        enable_depth_  ? "ON" : "OFF");
    RCLCPP_INFO(get_logger(), "  Max range     : %.1f m (ROI crop)", max_range_);
    RCLCPP_INFO(get_logger(), "  Z min crop    : %.2f m (sub-floor removal%s)",
        z_min_crop_, z_min_crop_ > -999.0 ? "" : " [OFF]");
    RCLCPP_INFO(get_logger(), "  Min interval  : %.2f s (throttle)", min_process_interval_);
    RCLCPP_INFO(get_logger(), "  Motion comp   : %s (fixed_frame=%s) | stamp shifts: L1=%.1f L2=%.1f D=%.1f ms",
        use_motion_comp_ ? "ON" : "OFF", fixed_frame_.c_str(),
        lidar1_stamp_shift_ms_, lidar2_stamp_shift_ms_, depth_stamp_shift_ms_);
    RCLCPP_INFO(get_logger(), "  [PassThrough 1] %s (%s in [%.2f, %.2f])",
        use_passthrough_ ? "ON" : "OFF",
        passthrough_field_.c_str(), passthrough_min_, passthrough_max_);
    RCLCPP_INFO(get_logger(), "  [PassThrough 2] %s (%s in [%.2f, %.2f])",
        use_passthrough2_ ? "ON" : "OFF",
        passthrough2_field_.c_str(), passthrough2_min_, passthrough2_max_);
    RCLCPP_INFO(get_logger(), "  [PassThrough 3] %s (%s in [%.2f, %.2f])",
        use_passthrough3_ ? "ON" : "OFF",
        passthrough3_field_.c_str(), passthrough3_min_, passthrough3_max_);
    RCLCPP_INFO(get_logger(), "  [DepthConfirm] %s (match_r=%.2f m, cl_tol=%.2f, min_cl=%d, r_xy=%.2f, dz=%.2f, min_lidar=%d)",
        confirm_depth_with_lidar_ ? "ON" : "OFF",
        depth_match_radius_, depth_cluster_tolerance_, depth_min_cluster_points_,
        depth_confirm_radius_xy_, depth_confirm_max_dz_, depth_confirm_min_lidar_points_);
    RCLCPP_INFO(get_logger(), "  [PolarFilter] %s (r_bin=%.2f m, theta_bin=%.1f deg, min_pts=%d)",
        op.use_polar_filter ? "ON" : "OFF",
        op.polar_radial_bin, op.polar_angular_bin, op.polar_min_points);
    RCLCPP_INFO(get_logger(), "  [Clustering]  %s (eps=%.2f+%.3f*r, max=%.2f)",
        op.adaptive_clustering ? "ADAPTIVE" : "FIXED",
        op.cluster_eps_near, op.cluster_eps_slope, op.cluster_eps_max);
    RCLCPP_INFO(get_logger(), "  [Size]        min=%d pts, far_min=%d @ >%.1f m",
        op.min_cluster_size, op.far_min_cluster_size, op.far_range);
    RCLCPP_INFO(get_logger(), "  [Dims]        h=[%.2f, %.2f] m, max_w=%.2f m, max_vol=%.1f m3",
        op.min_obstacle_height, op.max_obstacle_height,
        op.max_obstacle_width, op.max_obstacle_volume);
    RCLCPP_INFO(get_logger(), "  [Tracking]    %s (gate=%.2f m, max_age=%d)",
        op.enable_tracking ? "ON" : "OFF", op.tracking_gate, op.track_max_age);
    RCLCPP_INFO(get_logger(), "  [Shapes]      %s (board: thr<=%.2f m, P>=%.2f | box: %.2f-%.2f m)%s%s",
        op.enable_shape_classification ? "ON" : "OFF",
        op.board_thickness_max, op.board_planarity_min,
        op.box_min_dim, op.box_max_dim,
        op.keep_boards_only ? " | BOARDS-ONLY" : "",
        op.keep_boxes_only  ? " | BOXES-ONLY"  : "");
    RCLCPP_INFO(get_logger(), "================================================");
}

std::unique_ptr<FusionAlgorithmPlugin> GroundSegmentationFusionNode::createPlugin(const std::string& name)
{
    if (name == "csf") return std::make_unique<CSFFusionPlugin>();
    if (name == "gem") return std::make_unique<GEMFusionPlugin>();
    if (name == "gpf") return std::make_unique<GPFFusionPlugin>();
    return nullptr;
}

void GroundSegmentationFusionNode::declareObstacleParameters()
{
    auto& p = obstacle_detector_.params;
    declare_parameter("obs.use_polar_filter",   p.use_polar_filter);
    declare_parameter("obs.polar_radial_bin",   p.polar_radial_bin);
    declare_parameter("obs.polar_angular_bin",  p.polar_angular_bin);
    declare_parameter("obs.polar_min_points",   p.polar_min_points);
    declare_parameter("obs.polar_far_range",      p.polar_far_range);
    declare_parameter("obs.polar_min_points_far", p.polar_min_points_far);
    declare_parameter("obs.adaptive_clustering",p.adaptive_clustering);
    declare_parameter("obs.cluster_eps_near",   p.cluster_eps_near);
    declare_parameter("obs.cluster_eps_slope",  p.cluster_eps_slope);
    declare_parameter("obs.cluster_eps_max",    p.cluster_eps_max);
    declare_parameter("obs.cluster_eps_fixed",  p.cluster_eps_fixed);
    declare_parameter("obs.min_cluster_size",     p.min_cluster_size);
    declare_parameter("obs.far_min_cluster_size", p.far_min_cluster_size);
    declare_parameter("obs.far_range",            p.far_range);
    declare_parameter("obs.max_cluster_size",     p.max_cluster_size);
    declare_parameter("obs.min_obstacle_height",  p.min_obstacle_height);
    declare_parameter("obs.min_obstacle_height_far", p.min_obstacle_height_far);
    declare_parameter("obs.height_far_range",     p.height_far_range);
    declare_parameter("obs.use_floor_height_gate", p.use_floor_height_gate);
    declare_parameter("obs.floor_z",               p.floor_z);
    declare_parameter("obs.max_obstacle_height",  p.max_obstacle_height);
    declare_parameter("obs.max_obstacle_width",   p.max_obstacle_width);
    declare_parameter("obs.max_obstacle_volume",  p.max_obstacle_volume);
    declare_parameter("obs.wall_aspect_ratio",    p.wall_aspect_ratio);
    declare_parameter("obs.wall_min_width",       p.wall_min_width);
    // ── self-filter مکانی ──
    declare_parameter("obs.self_filter_enable",   p.self_filter_enable);
    declare_parameter("obs.self_filter_range",    p.self_filter_range);
    declare_parameter("obs.self_filter_height",   p.self_filter_height);
    // ── wall-flat ──
    declare_parameter("obs.wall_flat_enable",      p.wall_flat_enable);
    declare_parameter("obs.wall_flat_h",           p.wall_flat_h);
    declare_parameter("obs.wall_flat_area",        p.wall_flat_area);
    declare_parameter("obs.wall_flat_thick",       p.wall_flat_thick);
    declare_parameter("obs.wall_flat_skip_boards", p.wall_flat_skip_boards);
    // ── جراحی خوشه ──
    declare_parameter("obs.surgery_enable",        p.surgery_enable);
    declare_parameter("obs.surgery_min_range",     p.surgery_min_range);
    declare_parameter("obs.surgery_h",             p.surgery_h);
    declare_parameter("obs.surgery_vol",           p.surgery_vol);
    declare_parameter("obs.surgery_fine_eps",      p.surgery_fine_eps);
    declare_parameter("obs.surgery_fine_eps2",     p.surgery_fine_eps2);
    declare_parameter("obs.surgery_adaptive_eps",  p.surgery_adaptive_eps);
    declare_parameter("obs.surgery_z_floor",       p.surgery_z_floor);
    declare_parameter("obs.surgery_z_split",       p.surgery_z_split);
    declare_parameter("obs.surgery_plane_tol2",    p.surgery_plane_tol2);
    declare_parameter("obs.surgery_max_vol",       p.surgery_max_vol);
    declare_parameter("obs.surgery_min_remain",    p.surgery_min_remain);
    declare_parameter("obs.surgery_fallback_keep", p.surgery_fallback_keep);
    // ── لایه‌برداری صفحهٔ عمودی غالب (دیوار) ──
    declare_parameter("obs.wall_remove_enable",       p.wall_remove_enable);
    declare_parameter("obs.wall_remove_tol",          p.wall_remove_tol);
    declare_parameter("obs.wall_remove_min_inliers",  p.wall_remove_min_inliers);
    declare_parameter("obs.wall_remove_min_ratio",    p.wall_remove_min_ratio);
    declare_parameter("obs.wall_remove_min_width",    p.wall_remove_min_width);
    declare_parameter("obs.wall_remove_min_height",   p.wall_remove_min_height);
    declare_parameter("obs.wall_remove_max_planes",   p.wall_remove_max_planes);
    declare_parameter("obs.wall_remove_max_tilt_deg", p.wall_remove_max_tilt_deg);
    declare_parameter("obs.slab_peel_enable",      p.slab_peel_enable);
    declare_parameter("obs.slab_peel_tol",         p.slab_peel_tol);
    declare_parameter("obs.slab_peel_min_nz",      p.slab_peel_min_nz);
    declare_parameter("obs.slab_peel_min_inliers", p.slab_peel_min_inliers);
    declare_parameter("obs.slab_peel_min_extent",  p.slab_peel_min_extent);
    declare_parameter("obs.slab_peel_max_planes",  p.slab_peel_max_planes);
    declare_parameter("obs.wall_rescue_min_remain", p.wall_rescue_min_remain);
    // ── ردیابی + فیلتر حرکتی ──
    declare_parameter("obs.enable_tracking",      p.enable_tracking);
    declare_parameter("obs.tracking_gate",        p.tracking_gate);
    declare_parameter("obs.track_max_age",        p.track_max_age);
    declare_parameter("obs.min_track_hits",       p.min_track_hits);
    declare_parameter("obs.motion_filter_enable", p.motion_filter_enable);
    declare_parameter("obs.mot_scene_vmin_on",    p.mot_scene_vmin_on);
    declare_parameter("obs.mot_scene_vmin_off",   p.mot_scene_vmin_off);
    declare_parameter("obs.mot_self_vmax",        p.mot_self_vmax);
    declare_parameter("obs.mot_rear_rvmin",       p.mot_rear_rvmin);
    declare_parameter("obs.mot_rear_x_max",       p.mot_rear_x_max);
    declare_parameter("obs.mot_min_age",          p.mot_min_age);
    // ── سایر ──
    declare_parameter("obs.min_range",            p.min_range);
    declare_parameter("obs.enable_shape_classification", p.enable_shape_classification);
    declare_parameter("obs.board_thickness_max",  p.board_thickness_max);
    declare_parameter("obs.board_planarity_min",  p.board_planarity_min);
    declare_parameter("obs.board_min_area",       p.board_min_area);
    declare_parameter("obs.box_min_dim",          p.box_min_dim);
    declare_parameter("obs.box_max_dim",          p.box_max_dim);
    declare_parameter("obs.keep_boards_only",     p.keep_boards_only);
    declare_parameter("obs.keep_boxes_only",      p.keep_boxes_only);
    declare_parameter("obs.obb_yaw_from_2d",      p.obb_yaw_from_2d);
}

void GroundSegmentationFusionNode::fetchObstacleParameters()
{
    auto& p = obstacle_detector_.params;
    get_parameter("obs.use_polar_filter",   p.use_polar_filter);
    get_parameter("obs.polar_radial_bin",   p.polar_radial_bin);
    get_parameter("obs.polar_angular_bin",  p.polar_angular_bin);
    get_parameter("obs.polar_min_points",   p.polar_min_points);
    get_parameter("obs.polar_far_range",      p.polar_far_range);
    get_parameter("obs.polar_min_points_far", p.polar_min_points_far);
    get_parameter("obs.adaptive_clustering",p.adaptive_clustering);
    get_parameter("obs.cluster_eps_near",   p.cluster_eps_near);
    get_parameter("obs.cluster_eps_slope",  p.cluster_eps_slope);
    get_parameter("obs.cluster_eps_max",    p.cluster_eps_max);
    get_parameter("obs.cluster_eps_fixed",  p.cluster_eps_fixed);
    get_parameter("obs.min_cluster_size",     p.min_cluster_size);
    get_parameter("obs.far_min_cluster_size", p.far_min_cluster_size);
    get_parameter("obs.far_range",            p.far_range);
    get_parameter("obs.max_cluster_size",     p.max_cluster_size);
    get_parameter("obs.min_obstacle_height",  p.min_obstacle_height);
    get_parameter("obs.min_obstacle_height_far", p.min_obstacle_height_far);
    get_parameter("obs.height_far_range",     p.height_far_range);
    get_parameter("obs.use_floor_height_gate", p.use_floor_height_gate);
    get_parameter("obs.floor_z",               p.floor_z);
    get_parameter("obs.max_obstacle_height",  p.max_obstacle_height);
    get_parameter("obs.max_obstacle_width",   p.max_obstacle_width);
    get_parameter("obs.max_obstacle_volume",  p.max_obstacle_volume);
    get_parameter("obs.wall_aspect_ratio",    p.wall_aspect_ratio);
    get_parameter("obs.wall_min_width",       p.wall_min_width);
    get_parameter("obs.self_filter_enable",   p.self_filter_enable);
    get_parameter("obs.self_filter_range",    p.self_filter_range);
    get_parameter("obs.self_filter_height",   p.self_filter_height);
    get_parameter("obs.wall_flat_enable",      p.wall_flat_enable);
    get_parameter("obs.wall_flat_h",           p.wall_flat_h);
    get_parameter("obs.wall_flat_area",        p.wall_flat_area);
    get_parameter("obs.wall_flat_thick",       p.wall_flat_thick);
    get_parameter("obs.wall_flat_skip_boards", p.wall_flat_skip_boards);
    get_parameter("obs.surgery_enable",        p.surgery_enable);
    get_parameter("obs.surgery_min_range",     p.surgery_min_range);
    get_parameter("obs.surgery_h",             p.surgery_h);
    get_parameter("obs.surgery_vol",           p.surgery_vol);
    get_parameter("obs.surgery_fine_eps",      p.surgery_fine_eps);
    get_parameter("obs.surgery_fine_eps2",     p.surgery_fine_eps2);
    get_parameter("obs.surgery_adaptive_eps",  p.surgery_adaptive_eps);
    get_parameter("obs.surgery_z_floor",       p.surgery_z_floor);
    get_parameter("obs.surgery_z_split",       p.surgery_z_split);
    get_parameter("obs.surgery_plane_tol2",    p.surgery_plane_tol2);
    get_parameter("obs.surgery_max_vol",       p.surgery_max_vol);
    get_parameter("obs.surgery_min_remain",    p.surgery_min_remain);
    get_parameter("obs.surgery_fallback_keep", p.surgery_fallback_keep);
    get_parameter("obs.wall_remove_enable",       p.wall_remove_enable);
    get_parameter("obs.wall_remove_tol",          p.wall_remove_tol);
    get_parameter("obs.wall_remove_min_inliers",  p.wall_remove_min_inliers);
    get_parameter("obs.wall_remove_min_ratio",    p.wall_remove_min_ratio);
    get_parameter("obs.wall_remove_min_width",    p.wall_remove_min_width);
    get_parameter("obs.wall_remove_min_height",   p.wall_remove_min_height);
    get_parameter("obs.wall_remove_max_planes",   p.wall_remove_max_planes);
    get_parameter("obs.wall_remove_max_tilt_deg", p.wall_remove_max_tilt_deg);
    get_parameter("obs.slab_peel_enable",      p.slab_peel_enable);
    get_parameter("obs.slab_peel_tol",         p.slab_peel_tol);
    get_parameter("obs.slab_peel_min_nz",      p.slab_peel_min_nz);
    get_parameter("obs.slab_peel_min_inliers", p.slab_peel_min_inliers);
    get_parameter("obs.slab_peel_min_extent",  p.slab_peel_min_extent);
    get_parameter("obs.slab_peel_max_planes",  p.slab_peel_max_planes);
    get_parameter("obs.wall_rescue_min_remain", p.wall_rescue_min_remain);
    get_parameter("obs.enable_tracking",      p.enable_tracking);
    get_parameter("obs.tracking_gate",        p.tracking_gate);
    get_parameter("obs.track_max_age",        p.track_max_age);
    get_parameter("obs.min_track_hits",       p.min_track_hits);
    get_parameter("obs.motion_filter_enable", p.motion_filter_enable);
    get_parameter("obs.mot_scene_vmin_on",    p.mot_scene_vmin_on);
    get_parameter("obs.mot_scene_vmin_off",   p.mot_scene_vmin_off);
    get_parameter("obs.mot_self_vmax",        p.mot_self_vmax);
    get_parameter("obs.mot_rear_rvmin",       p.mot_rear_rvmin);
    get_parameter("obs.mot_rear_x_max",       p.mot_rear_x_max);
    get_parameter("obs.mot_min_age",          p.mot_min_age);
    get_parameter("obs.min_range",            p.min_range);
    get_parameter("obs.enable_shape_classification", p.enable_shape_classification);
    get_parameter("obs.board_thickness_max",  p.board_thickness_max);
    get_parameter("obs.board_planarity_min",  p.board_planarity_min);
    get_parameter("obs.board_min_area",       p.board_min_area);
    get_parameter("obs.box_min_dim",          p.box_min_dim);
    get_parameter("obs.box_max_dim",          p.box_max_dim);
    get_parameter("obs.keep_boards_only",     p.keep_boards_only);
    get_parameter("obs.keep_boxes_only",      p.keep_boxes_only);
    get_parameter("obs.obb_yaw_from_2d",      p.obb_yaw_from_2d);
}

// ── callback ها — با محافظت در برابر پردازش مجدد استamp تکراری ──────────
// (در پخش bag ممکن است یک پیام چندبار برسد؛ برای هر سنسور فقط استampهای
//  جدیدتر از آخرین پردازش قبول می‌شوند. اگر استamp یک سنسور به‌شکل
//  محسوسی «عقب‌تر» برگشت، bag از ابتدا پخش شده (--loop / replay) و
//  وضعیت fusion ریست می‌شود تا پردازش ادامه پیدا کند)

bool GroundSegmentationFusionNode::acceptMessage(
    const rclcpp::Time& stamp,
    SensorId sensor,
    const std::string& frame_id)
{
    auto& last = last_fused_stamp_[static_cast<int>(sensor)];

    if (stamp > last)
        return true;

    // stamp به‌شکل محسوسی قدیمی‌تر = bag دوباره از ابتدا پخش شده (replay / --loop)
    if (last.nanoseconds() != 0 &&
        stamp < last - rclcpp::Duration::from_seconds(2.0))
    {
        RCLCPP_WARN(get_logger(),
            "[REPLAY] stamp reset on '%s' (%.2f -> %.2f) — fusion state reset",
            frame_id.c_str(), last.seconds(), stamp.seconds());

        for (auto& s : last_fused_stamp_)
            s = rclcpp::Time(0, 0, RCL_ROS_TIME);
        lidar1_buf_.clear();
        lidar2_buf_.clear();
        depth_buf_.clear();
        has_last_ref_ = false;
        obstacle_detector_.resetTracks();   // ID ترک‌ها هم تازه شود
        has_last_stamp_ = false;            // dt ردیابی از نو حساب شود
        return true;
    }

    return false;   // پیام تکراری/قدیمی — رد شود
}

void GroundSegmentationFusionNode::lidar1Callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(buffer_mutex_);

    // جبران آفست ثابت ساعت لیدار 1 (قبل از بافر و acceptMessage اعمال می‌شود)
    if (std::fabs(lidar1_stamp_shift_ms_) > 1e-6) {
        rclcpp::Time shifted(msg->header.stamp);
        shifted = shifted + rclcpp::Duration::from_seconds(lidar1_stamp_shift_ms_ / 1000.0);
        msg->header.stamp = shifted;   // تبدیل ضمنی rclcpp::Time → msg (سازگار با Humble)
    }

    if (!acceptMessage(rclcpp::Time(msg->header.stamp),
                       SensorId::LIDAR1, msg->header.frame_id))
        return;
    lidar1_buf_.push_back(msg);
    if (lidar1_buf_.size() > kSensorBufSize) lidar1_buf_.pop_front();
    if (primarySensor() == SensorId::LIDAR1) tryProcessFusion();
}

void GroundSegmentationFusionNode::lidar2Callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(buffer_mutex_);

    // جبران آفست ثابت ساعت لیدار 2 (قبل از بافر و acceptMessage اعمال می‌شود)
    if (std::fabs(lidar2_stamp_shift_ms_) > 1e-6) {
        rclcpp::Time shifted(msg->header.stamp);
        shifted = shifted + rclcpp::Duration::from_seconds(lidar2_stamp_shift_ms_ / 1000.0);
        msg->header.stamp = shifted;   // تبدیل ضمنی rclcpp::Time → msg (سازگار با Humble)
    }

    if (!acceptMessage(rclcpp::Time(msg->header.stamp),
                       SensorId::LIDAR2, msg->header.frame_id))
        return;
    lidar2_buf_.push_back(msg);
    if (lidar2_buf_.size() > kSensorBufSize) lidar2_buf_.pop_front();
    if (primarySensor() == SensorId::LIDAR2) tryProcessFusion();
}

void GroundSegmentationFusionNode::depthCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(buffer_mutex_);

    // جبران آفست ثابت ساعت دوربین (با stamp_sync_check.py اندازه‌گیری شود).
    // اگر stamp_doctor روی topicها اعمال شده، این مقدار باید 0 بماند.
    if (std::fabs(depth_stamp_shift_ms_) > 1e-6) {
        rclcpp::Time shifted(msg->header.stamp);
        shifted = shifted + rclcpp::Duration::from_seconds(depth_stamp_shift_ms_ / 1000.0);
        msg->header.stamp = shifted;
    }

    if (!acceptMessage(rclcpp::Time(msg->header.stamp),
                       SensorId::DEPTH, msg->header.frame_id))
        return;
    depth_buf_.push_back(msg);
    if (depth_buf_.size() > kSensorBufSize) depth_buf_.pop_front();
    if (primarySensor() == SensorId::DEPTH) tryProcessFusion();
}

sensor_msgs::msg::PointCloud2::SharedPtr GroundSegmentationFusionNode::nearestMsg(
    const std::deque<sensor_msgs::msg::PointCloud2::SharedPtr>& buf,
    const rclcpp::Time& ref) const
{
    if (buf.empty()) return nullptr;
    auto best = buf.front();
    double best_dt = std::fabs((rclcpp::Time(best->header.stamp) - ref).seconds());
    for (const auto& m : buf) {
        const double d = std::fabs((rclcpp::Time(m->header.stamp) - ref).seconds());
        if (d < best_dt) { best_dt = d; best = m; }
    }
    return best;
}

void GroundSegmentationFusionNode::tryProcessFusion()
{
    // فقط از callback سنسور اصلی صدا زده می‌شود (هر فریم دقیقاً یک‌بار).
    // سنسور اصلی الزامی است؛ سنسورهای دیگر هر زمان داده دادند وارد می‌شوند
    // (قبلاً تا رسیدن اولین پیام همهٔ سنسورها فریم‌های ابتدای bag دور ریخته می‌شد).
    const auto& primary_buf =
        primarySensor() == SensorId::LIDAR1 ? lidar1_buf_ :
        primarySensor() == SensorId::LIDAR2 ? lidar2_buf_ : depth_buf_;
    if (primary_buf.empty()) return;

    // stamp مرجع = stamp سنسور اصلی؛ همهٔ خروجی‌ها همین stamp را دارند
    const rclcpp::Time ref_stamp(primary_buf.back()->header.stamp);

    // فریم جدیدتری نسبت به آخرین پردازش نیامده
    // فریم تکراری (stamp تقریباً برابر، مثلاً انتشار دوباره‌ی همان ابر) پردازش نشود
    if (has_last_ref_ && (ref_stamp - last_ref_stamp_).seconds() < 0.02) return;

    // ── Throttle (min_process_interval=0 → خاموش) ────────────────────────
    const auto now = get_clock()->now();
    if (min_process_interval_ > 0.0 && has_last_process_ &&
        (now - last_process_time_).seconds() < min_process_interval_)
        return;

    // ── انتخاب نزدیک‌ترین پیام هر سنسورِ فعال به stamp مرجع ──────────────
    // بافر خالی (سنسور هنوز شروع نشده) = آن سنسور در این فریم استفاده نمی‌شود.
    sensor_msgs::msg::PointCloud2::SharedPtr lidar1_msg, lidar2_msg, depth_msg;
    if (enable_lidar1_) lidar1_msg = nearestMsg(lidar1_buf_, ref_stamp);
    if (enable_lidar2_) lidar2_msg = nearestMsg(lidar2_buf_, ref_stamp);
    if (enable_depth_)  depth_msg  = nearestMsg(depth_buf_,  ref_stamp);

    if (require_all_sensors_ &&
        ((enable_lidar1_ && !lidar1_msg) || (enable_lidar2_ && !lidar2_msg) ||
         (enable_depth_ && !depth_msg))) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "[FUSION] waiting for sensors (require_all_sensors=true), missing:%s%s%s",
            (enable_lidar1_ && !lidar1_msg) ? " L1" : "",
            (enable_lidar2_ && !lidar2_msg) ? " L2" : "",
            (enable_depth_ && !depth_msg) ? " Depth" : "");
        return;
    }

    // ── کنترل هم‌زمانی: بیشترین اختلاف stamp نسبت به مرجع ────────────────
    auto dtMs = [&](const sensor_msgs::msg::PointCloud2::SharedPtr& m) {
        return m ? std::fabs((rclcpp::Time(m->header.stamp) - ref_stamp).seconds()) * 1000.0 : 0.0;
    };
    const double sync_diff_ms = std::max({dtMs(lidar1_msg), dtMs(lidar2_msg), dtMs(depth_msg)});
    if (max_sync_diff_ > 0.0 && sync_diff_ms > max_sync_diff_ * 1e3) {
        sync_skip_count_++;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "[SYNC] stamp spread %.0f ms > %.0f ms — frame skipped (total skipped: %ld)",
            sync_diff_ms, max_sync_diff_ * 1e3, sync_skip_count_);
        return;
    }
    sync_ok_count_++;
    sync_diff_sum_ms_ += sync_diff_ms;
    sync_diff_max_ms_  = std::max(sync_diff_max_ms_, sync_diff_ms);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
        "[SYNC] spread now %.1f ms | mean %.1f ms | max %.1f ms | skipped %ld / %ld",
        sync_diff_ms, sync_diff_sum_ms_ / sync_ok_count_, sync_diff_max_ms_,
        sync_skip_count_, sync_ok_count_ + sync_skip_count_);

    last_process_time_ = now;
    has_last_process_  = true;
    last_ref_stamp_    = ref_stamp;
    has_last_ref_      = true;
    const auto t_cycle0 = std::chrono::steady_clock::now();   // کل زمان چرخه (latency)

    RCLCPP_INFO(get_logger(), "[FUSION] ref=%.3f | dL1=%.0f dL2=%.0f dD=%.0f ms%s",
        ref_stamp.seconds(), dtMs(lidar1_msg), dtMs(lidar2_msg), dtMs(depth_msg),
        ((enable_lidar1_ && !lidar1_msg) || (enable_lidar2_ && !lidar2_msg) ||
         (enable_depth_ && !depth_msg)) ? " (some sensors not started yet)" : "");

    // ── تبدیل ابرِ هر سنسورِ موجود به target_frame در زمان مرجع ───────────
    pcl::PointCloud<PointT>::Ptr lidar1_cloud, lidar2_cloud, depth_cloud;
    if (lidar1_msg)
        lidar1_cloud = transformCloud(*lidar1_msg,
            lidar1_msg->header.frame_id, target_frame_, ref_stamp);
    if (lidar2_msg)
        lidar2_cloud = transformCloud(*lidar2_msg,
            lidar2_msg->header.frame_id, target_frame_, ref_stamp);
    if (depth_msg)
        depth_cloud = transformCloud(*depth_msg,
            depth_msg->header.frame_id, target_frame_, ref_stamp);
    const auto t_tf = std::chrono::steady_clock::now();       // پایان transform
    if ((lidar1_msg && !lidar1_cloud) ||
        (lidar2_msg && !lidar2_cloud) ||
        (depth_msg  && !depth_cloud)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "[FUSION] frame dropped (TF unavailable) — total drops: %ld", tf_drop_count_);
        return;
    }

    // ── داون‌سیمپل جداگانه (لیدارها دقیق‌تر از دوربین عمق) ───────────────
    // ⚠ متغیرها پایین‌تر در depth-confirm استفاده می‌شوند؛ برای سنسورِ
    // غیرفعال ابرِ خالی می‌مانند.
    auto lidar1_ds = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    auto lidar2_ds = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    auto depth_ds  = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    if (lidar1_cloud) lidar1_ds = voxelDownsample(lidar1_cloud, lidar_voxel_leaf_);
    if (lidar2_cloud) lidar2_ds = voxelDownsample(lidar2_cloud, lidar_voxel_leaf_);
    if (depth_cloud)  depth_ds  = voxelDownsample(depth_cloud,  depth_voxel_leaf_);

    pcl::PointCloud<PointT>::Ptr fused(new pcl::PointCloud<PointT>);
    *fused += *lidar1_ds;
    *fused += *lidar2_ds;
    *fused += *depth_ds;

    // ── ROI crop ─────────────────────────────────────────────────────────
    auto fused_cropped = cropByRange(fused, max_range_);
    if (z_min_crop_ > -999.0)
        fused_cropped = cropByZMin(fused_cropped, z_min_crop_);

    // ── PassThrough (حداکثر ۳ فیلتر پیاپی) ───────────────────────────────
    if (use_passthrough_)
        fused_cropped = applyPassThrough(fused_cropped,
            passthrough_field_, passthrough_min_, passthrough_max_);
    if (use_passthrough2_) {
        // ── پاس‌تروی داینامیک x: مرز دور دنبال‌کنندهٔ سرعت ربات ─────────
        // در فریم world این پنجره ثابت می‌ماند: تودهٔ پشت مانع از فریم ۱
        // حذف می‌شود (sign و دیوار/رمپ در world ثابت‌اند ولی در base_link
        // با هم حرکت می‌کنند).
        double p2_min_dyn = passthrough2_min_;
        if (passthrough2_dynamic_) {
            const double t_now = ref_stamp.seconds();
            if (first_ref_sec_ < 0.0) first_ref_sec_ = t_now;
            const double t0 = (passthrough2_dyn_t0_ >= 0.0)
                                  ? passthrough2_dyn_t0_ : first_ref_sec_;
            const double elapsed = std::max(0.0, t_now - t0);
            const double d = std::max(passthrough2_dyn_stop_,
                passthrough2_dyn_d0_ - passthrough2_dyn_speed_ * elapsed);
            p2_min_dyn = -(d + passthrough2_dyn_margin_);
            if (p2_min_dyn > passthrough2_max_) p2_min_dyn = passthrough2_max_;
            RCLCPP_INFO(get_logger(),
                "[FUSION] PassThrough x dynamic: [%.2f, %.2f] (d=%.2f)",
                p2_min_dyn, passthrough2_max_, d);
        }
        fused_cropped = applyPassThrough(fused_cropped,
            passthrough2_field_, p2_min_dyn, passthrough2_max_);
    }
    if (use_passthrough3_)
        fused_cropped = applyPassThrough(fused_cropped,
            passthrough3_field_, passthrough3_min_, passthrough3_max_);

    RCLCPP_INFO(get_logger(), "[FUSION] L1: %zu | L2: %zu | Depth: %zu | Fused: %zu | ROI: %zu",
        lidar1_ds->size(), lidar2_ds->size(), depth_ds->size(),
        fused->size(), fused_cropped->size());

    // ── هدر خروجی: stamp مرجع (همهٔ خروجی‌ها یک زمان دارند) ─────────────
    // (frame_id از تاپیک‌ها گرفته نمی‌شود تا با lidar1 غیرفعال هم کار کند)
    std_msgs::msg::Header ref_header;
    ref_header.frame_id = target_frame_;
    ref_header.stamp = ref_stamp;

    publishCloud(ref_header, fused_cropped, fused_pub_);

    FusionSegmentationOutput result;
    const auto t0 = std::chrono::steady_clock::now();         // شروع segmentation (پایان voxel/crop/publish)
    try {
        algorithm_->process(fused_cropped, result);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "[FUSION] segmentation failed: %s", e.what());
        return;
    }
    const auto t1 = std::chrono::steady_clock::now();
    std_msgs::msg::Float64 rt_msg;
    rt_msg.data = std::chrono::duration<double, std::milli>(t1 - t0).count();
    seg_runtime_pub_->publish(rt_msg);

    RCLCPP_INFO(get_logger(), "[FUSION] Ground: %zu | Obstacle: %zu",
        result.ground->size(), result.obstacle->size());

    // ── تأیید obstacle دوربین با شواهد لیدار ─────────────────────────────
    // خوشه‌های Camera-only بدون پشتیبانی لیدار حذف می‌شوند؛ نقاط LiDAR-only
    // و نقاط ناحیهٔ هم‌پوشان دست‌نخورده می‌مانند (پورت از نسخهٔ استاتیک).
    if (confirm_depth_with_lidar_ && depth_msg) {
        pcl::PointCloud<PointT>::Ptr depth_obs(new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr lidar_obs(new pcl::PointCloud<PointT>);
        splitObstaclePointsBySource(result.obstacle,
            depth_ds, lidar1_ds, lidar2_ds, depth_obs, lidar_obs);
        auto confirmed_depth = filterDepthObstaclesByLidar(depth_obs, lidar_obs);

        pcl::PointCloud<PointT>::Ptr merged(new pcl::PointCloud<PointT>);
        *merged += *lidar_obs;
        *merged += *confirmed_depth;
        result.obstacle = merged;

        RCLCPP_INFO(get_logger(),
            "[FUSION] Obstacle after depth confirmation: %zu (lidar: %zu, depth confirmed: %zu)",
            result.obstacle->size(), lidar_obs->size(), confirmed_depth->size());
    }

    publishCloud(ref_header, result.ground,   ground_pub_);
    publishCloud(ref_header, result.obstacle, obstacle_pub_);
    publishCloud(ref_header, result.ground,   algo_ground_pub_);
    publishCloud(ref_header, result.obstacle, algo_obstacle_pub_);

    // حتی اگر ابر مانع خالی باشد صدا زده می‌شود تا trackها coast کنند
    const auto t_det0 = std::chrono::steady_clock::now();
    detectObstacles(result.obstacle, ref_header);
    const auto t_det1 = std::chrono::steady_clock::now();

    // کل زمان این فریم: transform + voxel + crop + segmentation + تشخیص مانع تا انتشار مارکرها
    std_msgs::msg::Float64 total_msg;
    total_msg.data = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t_cycle0).count();
    pipeline_runtime_pub_->publish(total_msg);
    {   // تفکیک زمان مراحل [ms] برای پیدا کردن گلوگاه
        auto ms = [](auto a, auto b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
        RCLCPP_INFO(get_logger(),
            "[TIMING] tf=%.0f pre(voxel+crop)=%.0f seg=%.0f post(confirm+publish)=%.0f detect=%.0f total=%.0f ms",
            ms(t_cycle0, t_tf), ms(t_tf, t0), ms(t0, t1), ms(t1, t_det0),
            ms(t_det0, t_det1), total_msg.data);
    }

    // ── علامت‌گذاری stampهای پردازش‌شده برای هر سنسور ───────────────────
    if (lidar1_msg) last_fused_stamp_[static_cast<int>(SensorId::LIDAR1)] = rclcpp::Time(lidar1_msg->header.stamp);
    if (lidar2_msg) last_fused_stamp_[static_cast<int>(SensorId::LIDAR2)] = rclcpp::Time(lidar2_msg->header.stamp);
    if (depth_msg)  last_fused_stamp_[static_cast<int>(SensorId::DEPTH)]  = rclcpp::Time(depth_msg->header.stamp);
}


// ╔══════════════════════════════════════════════════════════════╗
// ║  Obstacle Detection — Polar Filter + Adaptive Clustering    ║
// ║  + OBB + Tracking (با coasted tracks)                       ║
// ╚══════════════════════════════════════════════════════════════╝

// ساخت ColorRGBA ساده
static std_msgs::msg::ColorRGBA makeColor(float r, float g, float b, float a)
{
    std_msgs::msg::ColorRGBA c;
    c.r = r; c.g = g; c.b = b; c.a = a;
    return c;
}

// پالت رنگ برای موانع نامشخص (بر اساس id)
static std_msgs::msg::ColorRGBA idColor(int id, float alpha)
{
    static const float palette[][3] = {
        {1.0f, 0.2f, 0.2f}, {0.2f, 1.0f, 0.2f}, {0.3f, 0.4f, 1.0f},
        {1.0f, 1.0f, 0.1f}, {1.0f, 0.2f, 1.0f}, {0.1f, 1.0f, 1.0f},
        {1.0f, 0.6f, 0.1f}, {0.7f, 0.3f, 1.0f}, {0.9f, 0.5f, 0.4f},
        {0.4f, 0.9f, 0.5f},
    };
    const auto& c = palette[id % 10];
    return makeColor(c[0], c[1], c[2], alpha);
}

// رنگ/namespace/برچسب بر اساس کلاس شکل
static void shapeStyle(const OrientedBox& b, int id,
                       std::string& ns, std_msgs::msg::ColorRGBA& color, std::string& tag)
{
    switch (b.shape_class)
    {
        case ShapeClass::BOARD:
            ns = "boards";   color = makeColor(1.0f, 0.55f, 0.0f, 0.6f); tag = "B"; break;
        case ShapeClass::BOX:
            ns = "boxes";    color = makeColor(0.2f, 0.9f, 0.3f, 0.6f);  tag = "X"; break;
        default:
            ns = "obstacles"; color = idColor(id, 0.5f);                tag = "";  break;
    }
}

void GroundSegmentationFusionNode::detectObstacles(
    const pcl::PointCloud<PointT>::Ptr& obstacle_cloud,
    const std_msgs::msg::Header& header)
{
    // آماده‌سازی خروجی‌ها
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker delete_all;
    delete_all.header = header;   // stamp معتبر → نود ارزیاب فریم‌های بدون مانع را هم sync می‌کند
    delete_all.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(delete_all);

    geometry_msgs::msg::PoseArray pose_array;
    pose_array.header = header;
    pose_array.header.frame_id = target_frame_;

    geometry_msgs::msg::PoseArray board_poses, box_poses;
    board_poses.header = pose_array.header;
    box_poses.header   = pose_array.header;

    // ── محاسبه dt از روی stamp هدر (همیشه، حتی برای ابر خالی) ───────────
    const rclcpp::Time now(header.stamp);
    double dt = 0.1;  // پیش‌فرض 10 Hz
    if (has_last_stamp_) {
        double d = (now - last_obstacle_stamp_).seconds();
        if (d > 1e-4 && d < 1.0) dt = d;
    }
    last_obstacle_stamp_ = now;
    has_last_stamp_ = true;

    // ── اجرای pipeline تشخیص ─────────────────────────────────────────────
    // ابر خالی reset نمی‌کند؛ trackها تا track_max_age فریم coast می‌کنند.
    std::vector<TrackedObstacle> tracks;
    try {
        pcl::PointCloud<PointT>::Ptr in = obstacle_cloud;
        if (!in) in.reset(new pcl::PointCloud<PointT>);
        tracks = obstacle_detector_.detect(in, dt);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "[OBSTACLE] detect() failed: %s", e.what());
        tracks.clear();
    }

    const auto& op = obstacle_detector_.params;
    const int max_coast = std::max(1, op.track_max_age);
    int id = 0;
    int n_boards = 0, n_boxes = 0, n_other = 0, n_coasted = 0;
    for (const auto& t : tracks)
    {
        if (t.missed > max_coast) continue;   // فقط ترک‌های واقعاً مرده حذف می‌شوند

        // ترک coasted: در این فریم دیده نشده → موقعیت را با سرعت پیش‌بینی کن
        OrientedBox b = t.box;
        const bool coasted = (t.missed > 0);
        if (coasted) {
            const double pred = t.missed * dt;
            b.center.x() += t.velocity.x() * static_cast<float>(pred);
            b.center.y() += t.velocity.y() * static_cast<float>(pred);
            n_coasted++;
        }

        Eigen::Quaternionf q(b.axes);

        std::string ns, tag;
        std_msgs::msg::ColorRGBA color;
        shapeStyle(b, t.id, ns, color, tag);
        if (coasted) { ns += "_coasted"; color.a *= 0.30f; }  // شفاف‌تر = تخمین

        if      (b.shape_class == ShapeClass::BOARD) n_boards++;
        else if (b.shape_class == ShapeClass::BOX)   n_boxes++;
        else                                         n_other++;

        // ── Marker: جعبه OBB ─────────────────────────────────────────────
        visualization_msgs::msg::Marker box_mk;
        box_mk.header = header;
        box_mk.header.frame_id = target_frame_;
        box_mk.ns = ns;
        box_mk.id = id++;
        box_mk.type = visualization_msgs::msg::Marker::CUBE;
        box_mk.action = visualization_msgs::msg::Marker::ADD;
        box_mk.pose.position.x = b.center.x();
        box_mk.pose.position.y = b.center.y();
        box_mk.pose.position.z = b.center.z();
        box_mk.pose.orientation.x = q.x();
        box_mk.pose.orientation.y = q.y();
        box_mk.pose.orientation.z = q.z();
        box_mk.pose.orientation.w = q.w();
        box_mk.scale.x = std::max(0.05, static_cast<double>(b.dimensions.x()));
        box_mk.scale.y = std::max(0.05, static_cast<double>(b.dimensions.y()));
        box_mk.scale.z = std::max(0.05, static_cast<double>(b.dimensions.z()));
        box_mk.color = color;
        box_mk.lifetime = rclcpp::Duration::from_seconds(0.5);
        marker_array.markers.push_back(box_mk);

        // ── Marker: شناسه track + کلاس شکل ──────────────────────────────
        visualization_msgs::msg::Marker text_mk;
        text_mk.header = box_mk.header;
        text_mk.ns = ns + "_ids";
        text_mk.id = 1000 + t.id;
        text_mk.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text_mk.action = visualization_msgs::msg::Marker::ADD;
        text_mk.pose.position.x = b.center.x();
        text_mk.pose.position.y = b.center.y();
        text_mk.pose.position.z = b.center.z() + b.dimensions.z() * 0.5f + 0.20;
        text_mk.pose.orientation.w = 1.0;
        text_mk.scale.z = 0.25;
        text_mk.color = color; text_mk.color.a = 1.0f;
        text_mk.text = tag + std::to_string(t.id);   // مثلاً "B3" یا "X7" یا "12"
        text_mk.lifetime = rclcpp::Duration::from_seconds(0.5);
        marker_array.markers.push_back(text_mk);

        // ── Marker: فلش سرعت (فقط ترک‌های دیده‌شده) ─────────────────────
        const double speed = t.velocity.norm();
        if (!coasted && speed > 0.1) {
            visualization_msgs::msg::Marker arrow_mk;
            arrow_mk.header = box_mk.header;
            arrow_mk.ns = "obstacle_velocity";
            arrow_mk.id = 2000 + t.id;
            arrow_mk.type = visualization_msgs::msg::Marker::ARROW;
            arrow_mk.action = visualization_msgs::msg::Marker::ADD;
            geometry_msgs::msg::Point p0, p1;
            p0.x = b.center.x(); p0.y = b.center.y();
            p0.z = b.center.z() + b.dimensions.z() * 0.5f;
            p1.x = p0.x + t.velocity.x();
            p1.y = p0.y + t.velocity.y();
            p1.z = p0.z;
            arrow_mk.points = {p0, p1};
            arrow_mk.scale.x = 0.03; arrow_mk.scale.y = 0.06;
            arrow_mk.color = color; arrow_mk.color.a = 1.0f;
            arrow_mk.lifetime = rclcpp::Duration::from_seconds(0.3);
            marker_array.markers.push_back(arrow_mk);
        }

        // ── PoseArrayها (شامل coasted — تخمین محافظه‌کارانه برای کنترل) ─
        geometry_msgs::msg::Pose pose;
        pose.position.x = b.center.x();
        pose.position.y = b.center.y();
        pose.position.z = b.center.z();
        pose.orientation.x = q.x();
        pose.orientation.y = q.y();
        pose.orientation.z = q.z();
        pose.orientation.w = q.w();
        pose_array.poses.push_back(pose);
        if (b.shape_class == ShapeClass::BOARD) board_poses.poses.push_back(pose);
        if (b.shape_class == ShapeClass::BOX)   box_poses.poses.push_back(pose);
    }

    obstacle_markers_pub_->publish(marker_array);
    obstacle_poses_pub_->publish(pose_array);
    board_poses_pub_->publish(board_poses);
    box_poses_pub_->publish(box_poses);

    RCLCPP_INFO(get_logger(),
        "[OBSTACLE] input: %zu pts | %d boards, %d boxes, %d other (%d coasted) (gate=%.2f m)",
        obstacle_cloud ? obstacle_cloud->size() : size_t(0),
        n_boards, n_boxes, n_other, n_coasted, op.tracking_gate);
}

// ╔══════════════════════════════════════════════════════════════╗
// ║  Helper Functions                                           ║
// ╚══════════════════════════════════════════════════════════════╝

pcl::PointCloud<PointT>::Ptr GroundSegmentationFusionNode::transformCloud(
    const sensor_msgs::msg::PointCloud2& msg,
    const std::string& source_frame,
    const std::string& target_frame,
    const rclcpp::Time& ref_stamp)
{
    geometry_msgs::msg::TransformStamped tf;
    int path = 0;
    const rclcpp::Time msg_stamp(msg.header.stamp);

    // مسیر ۱ — جبران حرکت: ابر در لحظهٔ ثبت (msg_stamp) در فریم سنسور است؛
    //   از طریق فریم ثابت (odom) به base_link در لحظهٔ مرجع (ref_stamp) برده می‌شود.
    //   (sensor→base_link ساکن است؛ بدون فریم ثابت هیچ جبران حرکتی انجام نمی‌شود.)
    if (use_motion_comp_ && !fixed_frame_.empty()) {
        try {
            tf = tf_buffer_->lookupTransform(
                target_frame,  tf2_ros::fromRclcpp(ref_stamp),
                source_frame,  tf2_ros::fromRclcpp(msg_stamp),
                fixed_frame_,  tf2::durationFromSec(0.0));
            path = 1;
        } catch (const tf2::TransformException& ex) {
            motion_comp_fallback_count_++;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "[TF] motion-comp unavailable via '%s' (%s -> %s, fallbacks=%ld): %s",
                fixed_frame_.c_str(), source_frame.c_str(), target_frame.c_str(),
                motion_comp_fallback_count_, ex.what());
        }
    }

    // مسیر ۲ — TF ساکن در زمان مرجع (بدون بلاک)
    if (path == 0) {
        try {
            tf = tf_buffer_->lookupTransform(target_frame, source_frame, ref_stamp);
            path = 2;
        } catch (const tf2::TransformException&) {}
    }

    // مسیر ۳ — آخرین TF موجود
    if (path == 0) {
        try {
            tf = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);
            path = 3;
        } catch (const tf2::TransformException& ex) {
            tf_drop_count_++;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "[TF] drop #%ld (%s -> %s): %s",
                tf_drop_count_, source_frame.c_str(), target_frame.c_str(), ex.what());
            return nullptr;
        }
    }

    if (path == 3) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "[TF] fallback to latest TF for %s -> %s (ref=%.3f)",
            source_frame.c_str(), target_frame.c_str(), ref_stamp.seconds());
    }

    sensor_msgs::msg::PointCloud2 transformed_msg;
    tf2::doTransform(msg, transformed_msg, tf);

    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
    pcl::fromROSMsg(transformed_msg, *cloud);
    return cloud;
}

pcl::PointCloud<PointT>::Ptr GroundSegmentationFusionNode::voxelDownsample(
    const pcl::PointCloud<PointT>::Ptr& cloud, double leaf_size)
{
    if (leaf_size <= 1e-6 || cloud->empty()) return cloud;
    pcl::PointCloud<PointT>::Ptr out(new pcl::PointCloud<PointT>);
    pcl::VoxelGrid<PointT> vg;
    vg.setInputCloud(cloud);
    vg.setLeafSize(leaf_size, leaf_size, leaf_size);
    vg.filter(*out);
    return out;
}

pcl::PointCloud<PointT>::Ptr GroundSegmentationFusionNode::cropByRange(
    const pcl::PointCloud<PointT>::Ptr& cloud, double max_range)
{
    if (max_range <= 0.0 || cloud->empty()) return cloud;
    auto out = std::make_shared<pcl::PointCloud<PointT>>();
    out->reserve(cloud->size());
    const double r2 = max_range * max_range;
    for (const auto& p : cloud->points)
    {
        const double d2 = static_cast<double>(p.x) * p.x +
                          static_cast<double>(p.y) * p.y;
        if (d2 <= r2) out->points.push_back(p);
    }
    out->width  = out->points.size();
    out->height = 1;
    return out;
}

pcl::PointCloud<PointT>::Ptr GroundSegmentationFusionNode::cropByZMin(
    const pcl::PointCloud<PointT>::Ptr& cloud, double z_min)
{
    if (z_min <= -999.0 || cloud->empty()) return cloud;
    auto out = std::make_shared<pcl::PointCloud<PointT>>();
    out->reserve(cloud->size());
    for (const auto& p : cloud->points)
        if (p.z >= z_min) out->points.push_back(p);
    out->width  = out->points.size();
    out->height = 1;
    return out;
}

void GroundSegmentationFusionNode::splitObstaclePointsBySource(
    const pcl::PointCloud<PointT>::Ptr& obstacle,
    const pcl::PointCloud<PointT>::Ptr& depth_cloud,
    const pcl::PointCloud<PointT>::Ptr& lidar1_cloud,
    const pcl::PointCloud<PointT>::Ptr& lidar2_cloud,
    pcl::PointCloud<PointT>::Ptr& depth_obstacle,
    pcl::PointCloud<PointT>::Ptr& lidar_obstacle)
{
    depth_obstacle->clear();
    lidar_obstacle->clear();
    if (!obstacle || obstacle->empty()) return;

    // ابر لیدار ترکیبی (هر دو لیدار «شواهد لیدار» محسوب می‌شوند)
    pcl::PointCloud<PointT>::Ptr lidar_all(new pcl::PointCloud<PointT>);
    if (lidar1_cloud) *lidar_all += *lidar1_cloud;
    if (lidar2_cloud) *lidar_all += *lidar2_cloud;

    pcl::search::KdTree<PointT>::Ptr lidar_tree;
    if (!lidar_all->empty()) {
        lidar_tree.reset(new pcl::search::KdTree<PointT>);
        lidar_tree->setInputCloud(lidar_all);
    }
    pcl::search::KdTree<PointT>::Ptr depth_tree;
    if (depth_cloud && !depth_cloud->empty()) {
        depth_tree.reset(new pcl::search::KdTree<PointT>);
        depth_tree->setInputCloud(depth_cloud);
    }

    const double r = depth_match_radius_;
    size_t unmatched = 0;

    for (const auto& p : obstacle->points) {
        std::vector<int> nn_idx;
        std::vector<float> nn_dist;

        // اولویت با لیدار: نقاط ناحیهٔ هم‌پوشان (هم لیدار هم دوربین) نیازی
        // به تأیید ندارند و مستقیم معتبرند.
        if (lidar_tree &&
            lidar_tree->radiusSearch(p, r, nn_idx, nn_dist, 1) > 0) {
            lidar_obstacle->points.push_back(p);
            continue;
        }
        if (depth_tree &&
            depth_tree->radiusSearch(p, r, nn_idx, nn_dist, 1) > 0) {
            depth_obstacle->points.push_back(p);
            continue;
        }
        // نقطه به هیچ ابر سنسوری نزدیک نیست (محاسباتی/عددی) — محافظه‌کارانه
        // نگه داشته می‌شود تا مانع واقعی بی‌جهت حذف نشود.
        ++unmatched;
        lidar_obstacle->points.push_back(p);
    }

    depth_obstacle->width  = depth_obstacle->points.size();
    depth_obstacle->height = 1;
    lidar_obstacle->width  = lidar_obstacle->points.size();
    lidar_obstacle->height = 1;

    if (unmatched > 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "[FUSION] Depth confirmation: %zu obstacle pts matched no sensor cloud (kept)",
            unmatched);
    }
}

pcl::PointCloud<PointT>::Ptr GroundSegmentationFusionNode::filterDepthObstaclesByLidar(
    const pcl::PointCloud<PointT>::Ptr& depth_obstacles,
    const pcl::PointCloud<PointT>::Ptr& lidar_obstacles)
{
    pcl::PointCloud<PointT>::Ptr confirmed(new pcl::PointCloud<PointT>);

    if (!depth_obstacles || depth_obstacles->empty())
        return confirmed;

    // بدون شواهد obstacle لیدار، مانع Camera-only وارد خروجی نهایی نمی‌شود.
    if (!lidar_obstacles || lidar_obstacles->empty()) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "[FUSION] Depth confirmation: %zu depth pts rejected — no LiDAR obstacle evidence",
            depth_obstacles->size());
        return confirmed;
    }

    // ابتدا نقاط obstacle دوربین خوشه‌بندی می‌شوند تا «تأیید» در سطح خوشه/جسم
    // انجام شود، نه فقط در سطح چند نقطهٔ پراکنده.
    pcl::search::KdTree<PointT>::Ptr depth_tree(new pcl::search::KdTree<PointT>);
    depth_tree->setInputCloud(depth_obstacles);

    std::vector<char> visited(depth_obstacles->size(), 0);
    const double r2_xy = depth_confirm_radius_xy_ * depth_confirm_radius_xy_;
    size_t total_clusters = 0;
    size_t confirmed_clusters = 0;

    for (size_t seed = 0; seed < depth_obstacles->size(); ++seed) {
        if (visited[seed]) continue;

        std::vector<int> cluster;
        std::vector<int> stack(1, static_cast<int>(seed));
        visited[seed] = 1;

        while (!stack.empty()) {
            const int idx = stack.back();
            stack.pop_back();
            cluster.push_back(idx);

            std::vector<int> nn_indices;
            std::vector<float> nn_distances;
            depth_tree->radiusSearch(
                depth_obstacles->points[idx], depth_cluster_tolerance_,
                nn_indices, nn_distances);

            for (const int j : nn_indices) {
                if (visited[static_cast<size_t>(j)]) continue;
                visited[static_cast<size_t>(j)] = 1;
                stack.push_back(j);
            }
        }

        if (cluster.size() < static_cast<size_t>(depth_min_cluster_points_))
            continue;
        total_clusters++;

        // مرکز خوشهٔ دوربین
        double cx = 0.0, cy = 0.0, cz = 0.0;
        for (const int idx : cluster) {
            const auto& p = depth_obstacles->points[idx];
            cx += p.x; cy += p.y; cz += p.z;
        }
        cx /= cluster.size(); cy /= cluster.size(); cz /= cluster.size();

        // وجود حداقل depth_confirm_min_lidar_points نقطه obstacle لیدار در
        // همان ناحیه، نشانهٔ این است که دوربین یک false positive مستقل نساخته است.
        int lidar_support = 0;
        for (const auto& lp : lidar_obstacles->points) {
            const double dx = static_cast<double>(lp.x) - cx;
            const double dy = static_cast<double>(lp.y) - cy;
            const double dz = static_cast<double>(lp.z) - cz;
            if (dx * dx + dy * dy <= r2_xy &&
                std::fabs(dz) <= depth_confirm_max_dz_)
                ++lidar_support;
        }

        if (lidar_support >= depth_confirm_min_lidar_points_) {
            confirmed_clusters++;
            confirmed->points.reserve(confirmed->points.size() + cluster.size());
            for (const int idx : cluster)
                confirmed->points.push_back(depth_obstacles->points[idx]);
        }
    }

    confirmed->width  = confirmed->points.size();
    confirmed->height = 1;

    RCLCPP_INFO(get_logger(),
        "[FUSION] Depth confirmation: %zu/%zu clusters confirmed | %zu → %zu pts",
        confirmed_clusters, total_clusters, depth_obstacles->size(), confirmed->size());

    return confirmed;
}

pcl::PointCloud<PointT>::Ptr GroundSegmentationFusionNode::applyPassThrough(
    const pcl::PointCloud<PointT>::Ptr& cloud,
    const std::string& field,
    double min_val,
    double max_val)
{
    if (cloud->empty()) return cloud;
    auto before = cloud->size();
    pcl::PointCloud<PointT>::Ptr out(new pcl::PointCloud<PointT>);
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName(field);
    pass.setFilterLimits(min_val, max_val);
    pass.filter(*out);
    RCLCPP_INFO(get_logger(), "[FUSION] PassThrough %s [%.2f, %.2f]: %zu → %zu",
        field.c_str(), min_val, max_val, before, out->size());
    return out;
}

void GroundSegmentationFusionNode::publishCloud(
    const std_msgs::msg::Header& header,
    const pcl::PointCloud<PointT>::Ptr& cloud,
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub)
{
    if (cloud->empty()) return;
    cloud->width    = cloud->points.size();
    cloud->height   = 1;
    cloud->is_dense = true;

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*cloud, msg);
    msg.header.stamp = header.stamp;
    msg.header.frame_id = target_frame_;
    pub->publish(msg);
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GroundSegmentationFusionNode>());
    rclcpp::shutdown();
    return 0;
}
