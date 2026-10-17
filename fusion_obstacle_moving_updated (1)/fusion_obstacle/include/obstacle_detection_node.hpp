#ifndef OBSTACLE_DETECTION_NODE_HPP_
#define OBSTACLE_DETECTION_NODE_HPP_

/******************************************************************************
 * ObstacleDetectionNode — نود مستقل تشخیص مانع
 *
 * برای اینکه تست‌های تک‌سنسوری (LiDAR-only / D455-only) هم نرخ تشخیص
 * مانع داشته باشند، بدون تغییر در نودهای فعلی:
 *
 *   subscribe : /obstacle_cloud  (خروجی ground segmentation)
 *   publish   : /obstacle_markers  (جعبه‌های OBB + شناسه track)
 *               /obstacle_poses    (مرکز موانع)
 *               /board_poses       (فقط صفحه‌ها)
 *               /box_poses         (فقط جعبه‌ها)
 *
 * پارامترها دقیقاً همان obs.* نود fusion هستند تا همان yaml تو کار کند.
 ******************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include "obstacle_detection.hpp"

class ObstacleDetectionNode : public rclcpp::Node
{
public:
    ObstacleDetectionNode();

private:
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void declareObstacleParameters();
    void fetchObstacleParameters();

    std::string input_topic_;
    std::string target_frame_;

    ObstacleDetector detector_;

    rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
    bool has_last_stamp_ = false;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr poses_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr board_poses_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr box_poses_pub_;
};

#endif // OBSTACLE_DETECTION_NODE_HPP_
