#ifndef GROUND_SEGMENTATION_ROS_HPP_
#define GROUND_SEGMENTATION_ROS_HPP_

/******************************************************************************
 * Ground Segmentation ROS2 Node — Header
 *
 * انتخاب الگوریتم با پارامتر "algorithm" انجام می‌شود:
 *
 *   algorithm: "csf"  ← CSF + RANSAC  (پیش‌فرض)
 *   algorithm: "gem"  ← Grid Elevation Map
 *   algorithm: "gpf"  ← Ground Plane Fitting
 *
 * مثال اجرا:
 *   ros2 run CSF_RANSAC ground_segmentation_node --ros-args -p algorithm:=csf
 *   ros2 run CSF_RANSAC ground_segmentation_node --ros-args -p algorithm:=gem
 *   ros2 run CSF_RANSAC ground_segmentation_node --ros-args -p algorithm:=gpf
 ******************************************************************************/

#include "ground_segmentation.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <pcl_conversions/pcl_conversions.h>

#include <chrono>

class GroundSegmentationROSNode : public rclcpp::Node
{
public:
    GroundSegmentationROSNode();

private:
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

    void runCSFPipeline(const pcl::PointCloud<PointT>::Ptr& input,
                        const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg);

    void runGEMPipeline(const pcl::PointCloud<PointT>::Ptr& input,
                        const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg);

    void runGPFPipeline(const pcl::PointCloud<PointT>::Ptr& input,
                        const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg);

    void publishCloud(const sensor_msgs::msg::PointCloud2::SharedPtr& header_msg,
                      const pcl::PointCloud<PointT>::Ptr& cloud,
                      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub);

    // ── انتخاب الگوریتم ───────────────────────────────────────────────────
    std::string algorithm_;   // "csf" یا "gem" یا "gpf"

    // ── پردازشگرها ────────────────────────────────────────────────────────
    GroundSegmentation csf_segmentation_;
    GEMSegmentation    gem_segmentation_;
    GPFSegmentation    gpf_segmentation_;

    // ── Subscriber ────────────────────────────────────────────────────────
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;

    // ── Publisher runtime (زمان پردازش هر فریم [ms] — معیار پروتکل §11) ───
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr seg_runtime_pub_;

    // ── Publisher های مشترک (نهایی) ───────────────────────────────────────
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;

    // ── Publisher های میانی CSF ───────────────────────────────────────────
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr csf_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr csf_obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac1_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac1_obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac2_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ransac2_obstacle_pub_;

    // ── Publisher های میانی GEM ───────────────────────────────────────────
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr gem_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr gem_obstacle_pub_;

    // ── Publisher های میانی GPF ───────────────────────────────────────────
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr gpf_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr gpf_obstacle_pub_;
};

#endif // GROUND_SEGMENTATION_ROS_HPP_
