#ifndef OBSTACLE_DETECTION_HPP_
#define OBSTACLE_DETECTION_HPP_

/******************************************************************************
 * Obstacle Detection — Adaptive Clustering + Polar Density Filter + OBB + Tracking
 *
 * Pipeline:
 *   1. polarDensityFilter   → حذف نویز پراکنده دوربین عمق (فیلتر چگالی پلاری)
 *   2. adaptiveClustering   → کلاسترینگ اقلیدسی با eps وابسته به فاصله
 *   3. computeOBB           → جعبه محصورکننده جهت‌دار (PCA + تراز با جاذبه)
 *   4. dimensional filtering→ حذف دیوار/ساختمان/کلاسترهای نامعتبر
 *   5. updateTracks         → ردیابی زمانی با ID پایدار
 ******************************************************************************/

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/search/kdtree.h>
#include <pcl/common/centroid.h>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <cmath>
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <limits>

using PointT = pcl::PointXYZ;

// ============================================================
//  پارامترها
// ============================================================
struct ObstacleParams {
    // ── فیلتر چگالی پلاری (حذف نویز دوربین عمق) ─────────────────────────
    bool   use_polar_filter  = true;    // فعال/غیرفعال
    double polar_radial_bin  = 0.5;     // [m]  اندازه بازه شعاعی هر سلول
    double polar_angular_bin = 1.0;     // [deg] اندازه بازه زاویایی هر سلول
    int    polar_min_points  = 2;       // حداقل نقطه در همسایگی 3×3 سلول پلاری
    // v2: برای نواحی دور (مانع کم‌نقطه) آستانه کمتر — ۱ = عملاً فیلتر غیرفعال
    double polar_far_range       = 2.5; // [m] از این فاصله به بعد آستانهٔ دور applies
    int    polar_min_points_far  = 1;   // حداقل نقطه در همسایگی برای r > polar_far_range

    // ── Adaptive Euclidean Clustering ─────────────────────────────────────
    bool   adaptive_clustering = true;  // eps متغیر با فاصله
    double cluster_eps_near    = 0.15;  // [m] eps در فاصله صفر از سنسور
    double cluster_eps_slope   = 0.02;  // [m/m] نرخ رشد eps با فاصله
    double cluster_eps_max     = 0.80;  // [m] سقف eps
    double cluster_eps_fixed   = 0.30;  // [m] eps ثابت (وقتی adaptive=false)

    // ── اندازه کلاستر ─────────────────────────────────────────────────────
    int    min_cluster_size     = 10;   // حداقل نقاط کلاستر (فاصله نزدیک)
    int    far_min_cluster_size = 4;    // حداقل نقاط برای موانع دور
    double far_range            = 15.0; // [m] آستانه «دور»
    int    max_cluster_size     = 100000; // سقف اندازه کلاستر (0 = بی‌نهایت)

    // ── فیلتر ابعادی (روی OBB) ────────────────────────────────────────────
    double min_obstacle_height = 0.10;  // [m] کوتاه‌تر از این نادیده گرفته می‌شود
    double max_obstacle_height = 1.80;  // [m] بلندتر از این = دیوار/ساختمان
    double max_obstacle_width  = 3.00;  // [m] بزرگ‌ترین بعد افقی مجاز
    double max_obstacle_volume = 8.00;  // [m³]
    double wall_aspect_ratio   = 3.00;  // حداکثر نسبت ارتفاع/عرض
    double wall_min_width      = 1.00;  // [m] عرض min افقی برای تشخیص «دیوار»

    // ── ردیابی زمانی ──────────────────────────────────────────────────────
    bool   enable_tracking = true;
    double tracking_gate   = 0.80;      // [m] حداکثر جابجایی بین دو فریم
    int    track_max_age   = 5;         // تعداد فریم گم‌شدنی قبل از حذف track

    // ── تشخیص شکل (صفحه چوبی / جعبه) ──────────────────────────────────────
    bool   enable_shape_classification = true;
    double board_thickness_max  = 0.08;  // [m] حداکثر ضخامت صفحه
    double board_planarity_min  = 0.75;  // حداقل planarity برای صفحه (۰..۱)
    double board_min_area       = 0.04;  // [m²] حداقل مساحت بزرگ‌ترین وجه صفحه
    double box_min_dim          = 0.10;  // [m] حداقل کوچک‌ترین بعد جعبه
    double box_max_dim          = 1.50;  // [m] حداکثر بزرگ‌ترین بعد جعبه
    bool   keep_boards_only     = false; // true → فقط صفحه‌ها نگه داشته می‌شوند
    bool   keep_boxes_only      = false; // true → فقط جعبه‌ها نگه داشته می‌شوند

    // ── سایر ──────────────────────────────────────────────────────────────
    double min_range = 0.20;            // [m] نادیده گرفتن نقاط نزدیک‌تر از این
};

// ============================================================
//  کلاس شکل تشخیص‌داده‌شده
// ============================================================
enum class ShapeClass {
    UNKNOWN = 0,   // نامشخص
    BOARD   = 1,   // صفحه/تخته (مثل صفحه چوبی تست)
    BOX     = 2    // جعبه‌مانند
};

// ============================================================
//  جعبه محصورکننده جهت‌دار (OBB) با محور z تراز با جاذبه
// ============================================================
struct OrientedBox {
    Eigen::Vector3f center     = Eigen::Vector3f::Zero();
    Eigen::Matrix3f axes       = Eigen::Matrix3f::Identity();  // ستون‌ها = بردارهای واحد محورها
    Eigen::Vector3f dimensions = Eigen::Vector3f::Zero();      // طول هر بعد روی محورها [m]
    Eigen::Vector3f eigenvalues = Eigen::Vector3f::Zero();     // λ1 ≥ λ2 ≥ λ3 از PCA
    ShapeClass shape_class = ShapeClass::UNKNOWN;              // نتیجه classifyShape
    int    point_count = 0;
    double range       = 0.0;   // فاصله مرکز از سنسور در صفحه xy [m]
};

// ============================================================
//  مانع ردیابی‌شده
// ============================================================
struct TrackedObstacle {
    int id = -1;
    OrientedBox box;
    Eigen::Vector2f velocity = Eigen::Vector2f::Zero();  // [m/s] در صفحه xy
    int age   = 0;    // چند فریم متوالی دیده شده
    int missed = 0;   // چند فریم پشت سر هم گم شده
};

// ============================================================
//  کلاس اصلی
// ============================================================
class ObstacleDetector {
public:
    ObstacleParams params;

    // pipeline کامل. dt = فاصله زمانی از فریم قبلی [s] (برای سرعت)
    std::vector<TrackedObstacle> detect(const pcl::PointCloud<PointT>::Ptr& obstacle_cloud,
                                        double dt);

    // مراحل جداگانه (برای تست/دیباگ)
    pcl::PointCloud<PointT>::Ptr polarDensityFilter(const pcl::PointCloud<PointT>::Ptr& cloud);
    std::vector<std::vector<int>> adaptiveClustering(const pcl::PointCloud<PointT>::Ptr& cloud);
    bool computeOBB(const pcl::PointCloud<PointT>::Ptr& cloud,
                    const std::vector<int>& indices,
                    OrientedBox& box);
    void classifyShape(OrientedBox& box) const;   // BOARD / BOX / UNKNOWN
    std::vector<TrackedObstacle> updateTracks(const std::vector<OrientedBox>& boxes, double dt);

    void resetTracks();

private:
    double epsForRange(double range) const;

    pcl::search::KdTree<PointT>::Ptr tree_;

    // وضعیت ردیابی
    std::vector<TrackedObstacle> tracks_;
    int next_id_ = 1;
};

#endif // OBSTACLE_DETECTION_HPP_
