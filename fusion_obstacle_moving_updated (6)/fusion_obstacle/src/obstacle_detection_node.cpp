#include "obstacle_detection_node.hpp"

#include <algorithm>
#include <cmath>

// ── ساخت ColorRGBA ساده ────────────────────────────────────────────────────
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

// رنگ/namespace بر اساس کلاس شکل
static void shapeStyle(const OrientedBox& b, int id,
                       std::string& ns, std_msgs::msg::ColorRGBA& color)
{
    switch (b.shape_class)
    {
        case ShapeClass::BOARD:
            ns = "boards";    color = makeColor(1.0f, 0.55f, 0.0f, 0.6f); break;
        case ShapeClass::BOX:
            ns = "boxes";     color = makeColor(0.2f, 0.9f, 0.3f, 0.6f);  break;
        default:
            ns = "obstacles"; color = idColor(id, 0.5f);                 break;
    }
}

ObstacleDetectionNode::ObstacleDetectionNode()
    : Node("obstacle_detection_node")
{
    declare_parameter("input_topic", std::string("/obstacle_cloud"));
    declare_parameter("target_frame", std::string(""));

    get_parameter("input_topic", input_topic_);
    get_parameter("target_frame", target_frame_);

    // ── پارامترهای detector (همان obs.* نود fusion) ─────────────────────
    declareObstacleParameters();
    fetchObstacleParameters();

    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, rclcpp::QoS(10).reliable(),
        std::bind(&ObstacleDetectionNode::cloudCallback, this, std::placeholders::_1));

    markers_pub_     = create_publisher<visualization_msgs::msg::MarkerArray>("/obstacle_markers", 10);
    poses_pub_       = create_publisher<geometry_msgs::msg::PoseArray>("/obstacle_poses", 10);
    board_poses_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/board_poses", 10);
    box_poses_pub_   = create_publisher<geometry_msgs::msg::PoseArray>("/box_poses", 10);

    RCLCPP_INFO(get_logger(), "================================================");
    RCLCPP_INFO(get_logger(), "  Obstacle Detection Node (standalone)");
    RCLCPP_INFO(get_logger(), "  Input : %s", input_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  Output: /obstacle_markers /obstacle_poses");
    RCLCPP_INFO(get_logger(), "================================================");
}

void ObstacleDetectionNode::declareObstacleParameters()
{
    auto& p = detector_.params;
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
    declare_parameter("obs.max_obstacle_height",  p.max_obstacle_height);
    declare_parameter("obs.max_obstacle_width",   p.max_obstacle_width);
    declare_parameter("obs.max_obstacle_volume",  p.max_obstacle_volume);
    declare_parameter("obs.wall_aspect_ratio",    p.wall_aspect_ratio);
    declare_parameter("obs.wall_min_width",       p.wall_min_width);
    declare_parameter("obs.enable_tracking",      p.enable_tracking);
    declare_parameter("obs.tracking_gate",        p.tracking_gate);
    declare_parameter("obs.track_max_age",        p.track_max_age);
    declare_parameter("obs.min_range",            p.min_range);
    declare_parameter("obs.enable_shape_classification", p.enable_shape_classification);
    declare_parameter("obs.board_thickness_max",  p.board_thickness_max);
    declare_parameter("obs.board_planarity_min",  p.board_planarity_min);
    declare_parameter("obs.board_min_area",       p.board_min_area);
    declare_parameter("obs.box_min_dim",          p.box_min_dim);
    declare_parameter("obs.box_max_dim",          p.box_max_dim);
    declare_parameter("obs.keep_boards_only",     p.keep_boards_only);
    declare_parameter("obs.keep_boxes_only",      p.keep_boxes_only);
}

void ObstacleDetectionNode::fetchObstacleParameters()
{
    auto& p = detector_.params;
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
    get_parameter("obs.max_obstacle_height",  p.max_obstacle_height);
    get_parameter("obs.max_obstacle_width",   p.max_obstacle_width);
    get_parameter("obs.max_obstacle_volume",  p.max_obstacle_volume);
    get_parameter("obs.wall_aspect_ratio",    p.wall_aspect_ratio);
    get_parameter("obs.wall_min_width",       p.wall_min_width);
    get_parameter("obs.enable_tracking",      p.enable_tracking);
    get_parameter("obs.tracking_gate",        p.tracking_gate);
    get_parameter("obs.track_max_age",        p.track_max_age);
    get_parameter("obs.min_range",            p.min_range);
    get_parameter("obs.enable_shape_classification", p.enable_shape_classification);
    get_parameter("obs.board_thickness_max",  p.board_thickness_max);
    get_parameter("obs.board_planarity_min",  p.board_planarity_min);
    get_parameter("obs.board_min_area",       p.board_min_area);
    get_parameter("obs.box_min_dim",          p.box_min_dim);
    get_parameter("obs.box_max_dim",          p.box_max_dim);
    get_parameter("obs.keep_boards_only",     p.keep_boards_only);
    get_parameter("obs.keep_boxes_only",      p.keep_boxes_only);
}

void ObstacleDetectionNode::cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker delete_all;
    delete_all.header = msg->header;   // stamp معتبر → sync در نود ارزیابی
    delete_all.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(delete_all);

    geometry_msgs::msg::PoseArray pose_array;
    pose_array.header = msg->header;
    if (!target_frame_.empty()) pose_array.header.frame_id = target_frame_;

    geometry_msgs::msg::PoseArray board_poses, box_poses;
    board_poses.header = pose_array.header;
    box_poses.header   = pose_array.header;

    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
    pcl::fromROSMsg(*msg, *cloud);

    // ابر خالی هم به detect داده می‌شود تا trackها coast کنند (reset نمی‌شوند)

    // ── dt از روی stamp هدر ────────────────────────────────────────────────
    const rclcpp::Time now(msg->header.stamp);
    double dt = 0.1;
    if (has_last_stamp_) {
        const double d = (now - last_stamp_).seconds();
        if (d > 1e-4 && d < 1.0) dt = d;
    }
    last_stamp_ = now;
    has_last_stamp_ = true;

    decltype(detector_.detect(cloud, dt)) tracks;
    try {
        tracks = detector_.detect(cloud, dt);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "[DET] خطا در detect(): %s", e.what());
        tracks = decltype(detector_.detect(cloud, dt)){};
    }

    // گزارش اشکال‌یابی: آیا روی این ابر ورودی اصلاً ترک/خوشه‌ای ساخته می‌شود؟
    // cubes = مارکر CUBE واقعاً منتشرشده (بعد از فیلتر t.missed>0)
    size_t n_active = 0;
    for (const auto& t : tracks) if (t.missed == 0) n_active++;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "[DET] input=%zu pts | tracks=%zu (active=%zu)", cloud->size(), tracks.size(), n_active);

    const int max_coast = std::max(1, detector_.params.track_max_age);
    int id = 0;
    for (const auto& t : tracks)
    {
        if (t.missed > max_coast) continue;

        // ترک coasted: موقعیت را با سرعت پیش‌بینی کن
        OrientedBox b = t.box;
        const bool coasted = (t.missed > 0);
        if (coasted) {
            const double pred = t.missed * dt;
            b.center.x() += t.velocity.x() * static_cast<float>(pred);
            b.center.y() += t.velocity.y() * static_cast<float>(pred);
        }
        Eigen::Quaternionf q(b.axes);

        std::string ns;
        std_msgs::msg::ColorRGBA color;
        shapeStyle(b, t.id, ns, color);
        if (coasted) { ns += "_coasted"; color.a *= 0.30f; }

        // ── Marker: جعبه OBB ─────────────────────────────────────────────
        visualization_msgs::msg::Marker box_mk;
        box_mk.header = pose_array.header;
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

        // ── PoseArrayها ──────────────────────────────────────────────────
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

    markers_pub_->publish(marker_array);
    poses_pub_->publish(pose_array);
    board_poses_pub_->publish(board_poses);
    box_poses_pub_->publish(box_poses);
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObstacleDetectionNode>());
    rclcpp::shutdown();
    return 0;
}
