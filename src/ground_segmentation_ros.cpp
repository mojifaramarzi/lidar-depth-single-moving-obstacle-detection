/******************************************************************************
 * Ground Segmentation ROS2 Node
 *
 * این فایل تنها لایه ROS2 است و هیچ منطق پردازشی ندارد.
 *
 * ── انتخاب الگوریتم ────────────────────────────────────────────────────────
 *   algorithm: "csf"  ← CSF + RANSAC  (پیش‌فرض)
 *   algorithm: "gem"  ← Grid Elevation Map
 *   algorithm: "gpf"  ← Ground Plane Fitting
 *
 * ── نحوه اجرا ──────────────────────────────────────────────────────────────
 *   ros2 run CSF_RANSAC ground_segmentation_node --ros-args -p algorithm:=csf
 *   ros2 run CSF_RANSAC ground_segmentation_node --ros-args -p algorithm:=gem
 *   ros2 run CSF_RANSAC ground_segmentation_node --ros-args -p algorithm:=gpf
 *
 * ── Topics خروجی مشترک ─────────────────────────────────────────────────────
 *   /ground_cloud     ← زمین نهایی
 *   /obstacle_cloud   ← موانع نهایی
 *
 * ── Topics میانی CSF ───────────────────────────────────────────────────────
 *   /csf/ground  /csf/obstacle
 *   /ransac1/ground  /ransac1/obstacle
 *   /ransac2/ground  /ransac2/obstacle
 *
 * ── Topics میانی GEM ───────────────────────────────────────────────────────
 *   /gem/ground  /gem/obstacle
 *
 * ── Topics میانی GPF ───────────────────────────────────────────────────────
 *   /gpf/ground  /gpf/obstacle
 ******************************************************************************/

#include "ground_segmentation_ros.hpp"

// ============================================================
//  Constructor
// ============================================================
GroundSegmentationROSNode::GroundSegmentationROSNode()
    : Node("ground_segmentation_node")
{
    // ─── انتخاب الگوریتم ───────────────────────────────────────────────────
    declare_parameter("algorithm", std::string("csf"));
    get_parameter("algorithm", algorithm_);

    if (algorithm_ != "csf" && algorithm_ != "gem" && algorithm_ != "gpf") {
        RCLCPP_WARN(get_logger(),
            "algorithm '%s' نامعتبر است. از 'csf' استفاده می‌شود.", algorithm_.c_str());
        algorithm_ = "csf";
    }

    // ─── topic ورودی ───────────────────────────────────────────────────────
    std::string input_topic = "/rslidar_points";
    declare_parameter("input_topic", input_topic);
    get_parameter("input_topic", input_topic);

    // ═══════════════════════════════════════════════════════════════════════
    //  پارامترهای الگوریتم CSF
    // ═══════════════════════════════════════════════════════════════════════
    declare_parameter("csf.invert_z",           csf_segmentation_.params.invert_z);
    declare_parameter("csf.enable_csf",         csf_segmentation_.params.enable_csf);
    declare_parameter("csf.enable_voxel",        csf_segmentation_.params.enable_voxel);
    declare_parameter("csf.enable_passthrough",  csf_segmentation_.params.enable_passthrough);
    declare_parameter("csf.enable_outlier",      csf_segmentation_.params.enable_outlier);
    declare_parameter("csf.enable_ransac1",      csf_segmentation_.params.enable_ransac1);
    declare_parameter("csf.enable_ransac2",      csf_segmentation_.params.enable_ransac2);

    declare_parameter("csf.cloth_resolution",    csf_segmentation_.params.cloth_resolution);
    declare_parameter("csf.rigidness",           csf_segmentation_.params.rigidness);
    declare_parameter("csf.time_step",           csf_segmentation_.params.time_step);
    declare_parameter("csf.class_threshold",     csf_segmentation_.params.class_threshold);
    declare_parameter("csf.iterations",          csf_segmentation_.params.iterations);

    declare_parameter("csf.normal_k_search",     csf_segmentation_.params.normal_k_search);
    declare_parameter("csf.normal_z_threshold",  csf_segmentation_.params.normal_z_threshold);

    declare_parameter("csf.voxel_leaf_x",        csf_segmentation_.params.voxel_leaf_x);
    declare_parameter("csf.voxel_leaf_y",        csf_segmentation_.params.voxel_leaf_y);
    declare_parameter("csf.voxel_leaf_z",        csf_segmentation_.params.voxel_leaf_z);

    declare_parameter("csf.passthrough_min_z",   csf_segmentation_.params.passthrough_min_z);
    declare_parameter("csf.passthrough_max_z",   csf_segmentation_.params.passthrough_max_z);

    declare_parameter("csf.radius_search",       csf_segmentation_.params.radius_search);
    declare_parameter("csf.min_neighbors",       csf_segmentation_.params.min_neighbors);

    declare_parameter("csf.ransac_max_iterations",     csf_segmentation_.params.ransac_max_iterations);
    declare_parameter("csf.ransac_distance_threshold", csf_segmentation_.params.ransac_distance_threshold);
    declare_parameter("csf.ransac_eps_angle_deg",      csf_segmentation_.params.ransac_eps_angle_deg);
    declare_parameter("csf.ransac_inlier_threshold",   csf_segmentation_.params.ransac_inlier_threshold);

    get_parameter("csf.invert_z",           csf_segmentation_.params.invert_z);
    get_parameter("csf.enable_csf",         csf_segmentation_.params.enable_csf);
    get_parameter("csf.enable_voxel",        csf_segmentation_.params.enable_voxel);
    get_parameter("csf.enable_passthrough",  csf_segmentation_.params.enable_passthrough);
    get_parameter("csf.enable_outlier",      csf_segmentation_.params.enable_outlier);
    get_parameter("csf.enable_ransac1",      csf_segmentation_.params.enable_ransac1);
    get_parameter("csf.enable_ransac2",      csf_segmentation_.params.enable_ransac2);
    get_parameter("csf.cloth_resolution",    csf_segmentation_.params.cloth_resolution);
    get_parameter("csf.rigidness",           csf_segmentation_.params.rigidness);
    get_parameter("csf.time_step",           csf_segmentation_.params.time_step);
    get_parameter("csf.class_threshold",     csf_segmentation_.params.class_threshold);
    get_parameter("csf.iterations",          csf_segmentation_.params.iterations);
    get_parameter("csf.normal_k_search",     csf_segmentation_.params.normal_k_search);
    get_parameter("csf.normal_z_threshold",  csf_segmentation_.params.normal_z_threshold);
    get_parameter("csf.voxel_leaf_x",        csf_segmentation_.params.voxel_leaf_x);
    get_parameter("csf.voxel_leaf_y",        csf_segmentation_.params.voxel_leaf_y);
    get_parameter("csf.voxel_leaf_z",        csf_segmentation_.params.voxel_leaf_z);
    get_parameter("csf.passthrough_min_z",   csf_segmentation_.params.passthrough_min_z);
    get_parameter("csf.passthrough_max_z",   csf_segmentation_.params.passthrough_max_z);
    get_parameter("csf.radius_search",       csf_segmentation_.params.radius_search);
    get_parameter("csf.min_neighbors",       csf_segmentation_.params.min_neighbors);
    get_parameter("csf.ransac_max_iterations",     csf_segmentation_.params.ransac_max_iterations);
    get_parameter("csf.ransac_distance_threshold", csf_segmentation_.params.ransac_distance_threshold);
    get_parameter("csf.ransac_eps_angle_deg",      csf_segmentation_.params.ransac_eps_angle_deg);
    get_parameter("csf.ransac_inlier_threshold",   csf_segmentation_.params.ransac_inlier_threshold);

    // ═══════════════════════════════════════════════════════════════════════
    //  پارامترهای الگوریتم GEM
    // ═══════════════════════════════════════════════════════════════════════
    declare_parameter("gem.invert_z",           gem_segmentation_.params.invert_z);
    declare_parameter("gem.lidar_height",       gem_segmentation_.params.lidar_height);
    declare_parameter("gem.cell_size",          gem_segmentation_.params.cell_size);
    declare_parameter("gem.th_ground",          gem_segmentation_.params.th_ground);
    declare_parameter("gem.th_height_diff",     gem_segmentation_.params.th_height_diff);
    declare_parameter("gem.min_cell_points",    gem_segmentation_.params.min_cell_points);
    declare_parameter("gem.smooth_radius",      gem_segmentation_.params.smooth_radius);
    declare_parameter("gem.normal_k_search",    gem_segmentation_.params.normal_k_search);
    declare_parameter("gem.normal_z_threshold", gem_segmentation_.params.normal_z_threshold);
    declare_parameter("gem.voxel_leaf_x",       gem_segmentation_.params.voxel_leaf_x);
    declare_parameter("gem.voxel_leaf_y",       gem_segmentation_.params.voxel_leaf_y);
    declare_parameter("gem.voxel_leaf_z",       gem_segmentation_.params.voxel_leaf_z);
    declare_parameter("gem.passthrough_min_z",  gem_segmentation_.params.passthrough_min_z);
    declare_parameter("gem.passthrough_max_z",  gem_segmentation_.params.passthrough_max_z);
    declare_parameter("gem.radius_search",      gem_segmentation_.params.radius_search);
    declare_parameter("gem.min_neighbors",      gem_segmentation_.params.min_neighbors);

    get_parameter("gem.invert_z",           gem_segmentation_.params.invert_z);
    get_parameter("gem.lidar_height",       gem_segmentation_.params.lidar_height);
    get_parameter("gem.cell_size",          gem_segmentation_.params.cell_size);
    get_parameter("gem.th_ground",          gem_segmentation_.params.th_ground);
    get_parameter("gem.th_height_diff",     gem_segmentation_.params.th_height_diff);
    get_parameter("gem.min_cell_points",    gem_segmentation_.params.min_cell_points);
    get_parameter("gem.smooth_radius",      gem_segmentation_.params.smooth_radius);
    get_parameter("gem.normal_k_search",    gem_segmentation_.params.normal_k_search);
    get_parameter("gem.normal_z_threshold", gem_segmentation_.params.normal_z_threshold);
    get_parameter("gem.voxel_leaf_x",       gem_segmentation_.params.voxel_leaf_x);
    get_parameter("gem.voxel_leaf_y",       gem_segmentation_.params.voxel_leaf_y);
    get_parameter("gem.voxel_leaf_z",       gem_segmentation_.params.voxel_leaf_z);
    get_parameter("gem.passthrough_min_z",  gem_segmentation_.params.passthrough_min_z);
    get_parameter("gem.passthrough_max_z",  gem_segmentation_.params.passthrough_max_z);
    get_parameter("gem.radius_search",      gem_segmentation_.params.radius_search);
    get_parameter("gem.min_neighbors",      gem_segmentation_.params.min_neighbors);

    // ═══════════════════════════════════════════════════════════════════════
    //  پارامترهای الگوریتم GPF
    // ═══════════════════════════════════════════════════════════════════════
    declare_parameter("gpf.invert_z",           gpf_segmentation_.params.invert_z);
    declare_parameter("gpf.ground_z_hint",      gpf_segmentation_.params.ground_z_hint);
    declare_parameter("gpf.num_iter",           gpf_segmentation_.params.num_iter);
    declare_parameter("gpf.num_lpr",            gpf_segmentation_.params.num_lpr);
    declare_parameter("gpf.th_seeds",           gpf_segmentation_.params.th_seeds);
    declare_parameter("gpf.th_dist",            gpf_segmentation_.params.th_dist);
    declare_parameter("gpf.normal_k_search",    gpf_segmentation_.params.normal_k_search);
    declare_parameter("gpf.normal_z_threshold", gpf_segmentation_.params.normal_z_threshold);
    declare_parameter("gpf.voxel_leaf_x",       gpf_segmentation_.params.voxel_leaf_x);
    declare_parameter("gpf.voxel_leaf_y",       gpf_segmentation_.params.voxel_leaf_y);
    declare_parameter("gpf.voxel_leaf_z",       gpf_segmentation_.params.voxel_leaf_z);
    declare_parameter("gpf.passthrough_min_z",  gpf_segmentation_.params.passthrough_min_z);
    declare_parameter("gpf.passthrough_max_z",  gpf_segmentation_.params.passthrough_max_z);
    declare_parameter("gpf.radius_search",      gpf_segmentation_.params.radius_search);
    declare_parameter("gpf.min_neighbors",      gpf_segmentation_.params.min_neighbors);

    get_parameter("gpf.invert_z",           gpf_segmentation_.params.invert_z);
    get_parameter("gpf.ground_z_hint",      gpf_segmentation_.params.ground_z_hint);
    get_parameter("gpf.num_iter",           gpf_segmentation_.params.num_iter);
    get_parameter("gpf.num_lpr",            gpf_segmentation_.params.num_lpr);
    get_parameter("gpf.th_seeds",           gpf_segmentation_.params.th_seeds);
    get_parameter("gpf.th_dist",            gpf_segmentation_.params.th_dist);
    get_parameter("gpf.normal_k_search",    gpf_segmentation_.params.normal_k_search);
    get_parameter("gpf.normal_z_threshold", gpf_segmentation_.params.normal_z_threshold);
    get_parameter("gpf.voxel_leaf_x",       gpf_segmentation_.params.voxel_leaf_x);
    get_parameter("gpf.voxel_leaf_y",       gpf_segmentation_.params.voxel_leaf_y);
    get_parameter("gpf.voxel_leaf_z",       gpf_segmentation_.params.voxel_leaf_z);
    get_parameter("gpf.passthrough_min_z",  gpf_segmentation_.params.passthrough_min_z);
    get_parameter("gpf.passthrough_max_z",  gpf_segmentation_.params.passthrough_max_z);
    get_parameter("gpf.radius_search",      gpf_segmentation_.params.radius_search);
    get_parameter("gpf.min_neighbors",      gpf_segmentation_.params.min_neighbors);

    // ─── Subscriber ────────────────────────────────────────────────────────
    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic,
        rclcpp::QoS(10).reliable(),
        std::bind(&GroundSegmentationROSNode::cloudCallback, this, std::placeholders::_1));

    // ─── Publisher های مشترک (نهایی) ──────────────────────────────────────
    ground_pub_   = create_publisher<sensor_msgs::msg::PointCloud2>("/ground_cloud",   10);
    obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/obstacle_cloud", 10);

    // ─── Publisher runtime (زمان پردازش هر فریم بر حسب میلی‌ثانیه) ──────────
    seg_runtime_pub_ = create_publisher<std_msgs::msg::Float64>("/seg_runtime_ms", 100);

    // ─── Publisher های میانی CSF ───────────────────────────────────────────
    csf_ground_pub_       = create_publisher<sensor_msgs::msg::PointCloud2>("/csf/ground",       10);
    csf_obstacle_pub_     = create_publisher<sensor_msgs::msg::PointCloud2>("/csf/obstacle",     10);
    ransac1_ground_pub_   = create_publisher<sensor_msgs::msg::PointCloud2>("/ransac1/ground",   10);
    ransac1_obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ransac1/obstacle", 10);
    ransac2_ground_pub_   = create_publisher<sensor_msgs::msg::PointCloud2>("/ransac2/ground",   10);
    ransac2_obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ransac2/obstacle", 10);

    // ─── Publisher های میانی GEM ───────────────────────────────────────────
    gem_ground_pub_   = create_publisher<sensor_msgs::msg::PointCloud2>("/gem/ground",   10);
    gem_obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/gem/obstacle", 10);

    // ─── Publisher های میانی GPF ───────────────────────────────────────────
    gpf_ground_pub_   = create_publisher<sensor_msgs::msg::PointCloud2>("/gpf/ground",   10);
    gpf_obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/gpf/obstacle", 10);

    // ─── لاگ راه‌اندازی ───────────────────────────────────────────────────
    RCLCPP_INFO(get_logger(), "================================================");
    RCLCPP_INFO(get_logger(), "  Ground Segmentation Node Started");
    RCLCPP_INFO(get_logger(), "  Algorithm : %s", algorithm_.c_str());
    RCLCPP_INFO(get_logger(), "  Input     : %s", input_topic.c_str());
    RCLCPP_INFO(get_logger(), "================================================");

    if (algorithm_ == "csf") {
        RCLCPP_INFO(get_logger(), "  [CSF]         %s", csf_segmentation_.params.enable_csf         ? "ENABLED" : "DISABLED");
        RCLCPP_INFO(get_logger(), "  [Voxel]       %s", csf_segmentation_.params.enable_voxel       ? "ENABLED" : "DISABLED");
        RCLCPP_INFO(get_logger(), "  [Passthrough] %s", csf_segmentation_.params.enable_passthrough ? "ENABLED" : "DISABLED");
        RCLCPP_INFO(get_logger(), "  [Outlier]     %s", csf_segmentation_.params.enable_outlier      ? "ENABLED" : "DISABLED");
        RCLCPP_INFO(get_logger(), "  [RANSAC1]     %s", csf_segmentation_.params.enable_ransac1      ? "ENABLED" : "DISABLED");
        RCLCPP_INFO(get_logger(), "  [RANSAC2]     %s", csf_segmentation_.params.enable_ransac2      ? "ENABLED" : "DISABLED");
    } else if (algorithm_ == "gem") {
        RCLCPP_INFO(get_logger(), "  [lidar_height]  %.2f m", gem_segmentation_.params.lidar_height);
        RCLCPP_INFO(get_logger(), "  [cell_size]     %.3f m", gem_segmentation_.params.cell_size);
        RCLCPP_INFO(get_logger(), "  [th_ground]     %.3f m", gem_segmentation_.params.th_ground);
        RCLCPP_INFO(get_logger(), "  [passthrough]   [%.1f , %.1f] m",
            gem_segmentation_.params.passthrough_min_z,
            gem_segmentation_.params.passthrough_max_z);
    } else {  // gpf
        RCLCPP_INFO(get_logger(), "  [num_iter]      %d",    gpf_segmentation_.params.num_iter);
        RCLCPP_INFO(get_logger(), "  [num_lpr]       %d",    gpf_segmentation_.params.num_lpr);
        RCLCPP_INFO(get_logger(), "  [th_seeds]      %.3f m", gpf_segmentation_.params.th_seeds);
        RCLCPP_INFO(get_logger(), "  [th_dist]       %.3f m", gpf_segmentation_.params.th_dist);
        RCLCPP_INFO(get_logger(), "  [passthrough]   [%.1f , %.1f] m",
            gpf_segmentation_.params.passthrough_min_z,
            gpf_segmentation_.params.passthrough_max_z);
    }
    RCLCPP_INFO(get_logger(), "================================================");
}

// ============================================================
//  Callback اصلی — انتخاب pipeline
// ============================================================
void GroundSegmentationROSNode::cloudCallback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    pcl::PointCloud<PointT>::Ptr input_cloud(new pcl::PointCloud<PointT>);
    pcl::fromROSMsg(*msg, *input_cloud);

    // زمان‌گیری runtime پردازش (تبدیل پیام بالا جزو هزینه الگوریتم نیست)؛
    // نتیجه روی /seg_runtime_ms برای نود ارزیابی publish می‌شود (پروتکل §11)
    const auto t0 = std::chrono::steady_clock::now();

    if (algorithm_ == "gem")
        runGEMPipeline(input_cloud, msg);
    else if (algorithm_ == "gpf")
        runGPFPipeline(input_cloud, msg);
    else
        runCSFPipeline(input_cloud, msg);

    const auto t1 = std::chrono::steady_clock::now();
    std_msgs::msg::Float64 rt_msg;
    rt_msg.data = std::chrono::duration<double, std::milli>(t1 - t0).count();
    seg_runtime_pub_->publish(rt_msg);
}

// ============================================================
//  Pipeline CSF
// ============================================================
void GroundSegmentationROSNode::runCSFPipeline(
    const pcl::PointCloud<PointT>::Ptr& input,
    const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg)
{
    SegmentationOutput csf_output;
    SegmentationOutput ransac1_output;
    SegmentationOutput ransac2_output;
    SegmentationOutput final_output;

    csf_segmentation_.process(input, csf_output, ransac1_output, ransac2_output, final_output);

    publishCloud(header_msg, csf_output.ground,       csf_ground_pub_);
    publishCloud(header_msg, csf_output.obstacle,     csf_obstacle_pub_);
    publishCloud(header_msg, ransac1_output.ground,   ransac1_ground_pub_);
    publishCloud(header_msg, ransac1_output.obstacle, ransac1_obstacle_pub_);
    publishCloud(header_msg, ransac2_output.ground,   ransac2_ground_pub_);
    publishCloud(header_msg, ransac2_output.obstacle, ransac2_obstacle_pub_);
    publishCloud(header_msg, final_output.ground,     ground_pub_);
    publishCloud(header_msg, final_output.obstacle,   obstacle_pub_);
}

// ============================================================
//  Pipeline GEM
// ============================================================
void GroundSegmentationROSNode::runGEMPipeline(
    const pcl::PointCloud<PointT>::Ptr& input,
    const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg)
{
    SegmentationOutput gem_output;
    SegmentationOutput final_output;

    gem_segmentation_.process(input, gem_output, final_output);

    publishCloud(header_msg, gem_output.ground,   gem_ground_pub_);
    publishCloud(header_msg, gem_output.obstacle, gem_obstacle_pub_);
    publishCloud(header_msg, final_output.ground,   ground_pub_);
    publishCloud(header_msg, final_output.obstacle, obstacle_pub_);
}

// ============================================================
//  Pipeline GPF
// ============================================================
void GroundSegmentationROSNode::runGPFPipeline(
    const pcl::PointCloud<PointT>::Ptr& input,
    const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg)
{
    SegmentationOutput gpf_output;
    SegmentationOutput final_output;

    gpf_segmentation_.process(input, gpf_output, final_output);

    publishCloud(header_msg, gpf_output.ground,   gpf_ground_pub_);
    publishCloud(header_msg, gpf_output.obstacle, gpf_obstacle_pub_);
    publishCloud(header_msg, final_output.ground,   ground_pub_);
    publishCloud(header_msg, final_output.obstacle, obstacle_pub_);
}

// ============================================================
//  publishCloud — helper
// ============================================================
void GroundSegmentationROSNode::publishCloud(
    const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg,
    const pcl::PointCloud<PointT>::Ptr& cloud,
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub)
{
    cloud->width    = cloud->points.size();
    cloud->height   = 1;
    cloud->is_dense = true;

    sensor_msgs::msg::PointCloud2 out_msg;
    pcl::toROSMsg(*cloud, out_msg);
    out_msg.header = header_msg->header;
    pub->publish(out_msg);
}

// ============================================================
//  Main
// ============================================================
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GroundSegmentationROSNode>());
    rclcpp::shutdown();
    return 0;
}
