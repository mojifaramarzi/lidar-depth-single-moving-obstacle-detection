#ifndef OBSTACLE_DETECTION_HPP_
#define OBSTACLE_DETECTION_HPP_

/******************************************************************************
 * Obstacle Detection — Adaptive Clustering + Polar Density Filter + OBB + Tracking
 *  نسخهٔ اصلاح‌شدهٔ حالت داینامیک (ربات متحرک)
 *
 * Pipeline:
 *   1. polarDensityFilter   → حذف نویز پراکنده دوربین عمق (فیلتر چگالی پلاری)
 *   2. adaptiveClustering   → کلاسترینگ اقلیدسی با eps وابسته به فاصله
 *   3. computeOBB           → جعبه محصورکننده جهت‌دار (PCA + تراز با جاذبه)
 *   4. dimensional filtering→ حذف دیوار/ساختمان/کلاسترهای نامعتبر
 *        + self-filter مکانی (ساختار خود ربات)
 *        + wall-flat (قطعه‌های دیوار)  — با معافیت صفحه‌های BOARD
 *        + جراحی خوشهٔ ادغام‌شده (مانع چسبیده به دیوار)
 *   5. updateTracks         → ردیابی زمانی + فیلتر مبتنی بر حرکت (self/rear)
 *
 * ── اصلاحات این نسخه نسبت به نسخهٔ داینامیک قبلی ──────────────────────────
 *  [BUGFIX-1] فیلتر حرکتی دیگر ترک‌ها را از state داخلی حذف نمی‌کند؛ فقط از
 *      خروجی. قبلاً tracks_.swap(kept) باعث می‌شد ساختار ربات هر ۲-۳ فریم با
 *      ID جدید ظاهر و محو شود (flicker) و شمارنده ID هم بی‌نهایت رشد کند.
 *  [BUGFIX-2] تطبیق ردیابی: min(d_stale, d_pred) حذف شد — ناحیهٔ قبول را
 *      دوبرابر می‌کرد و ID-switch می‌داد. حالا: سرعت قابل‌اعتماد → d_pred،
 *      وگرنه d_stale.
 *  [BUGFIX-3] wall-flat دیگر صفحه‌های BOARD (مانع هدف) را رد نمی‌کند؛
 *      classifyShape قبل از گیت‌ها اجرا می‌شود و BOARD از wall-flat معاف است
 *      (قبلاً keep_boards_only=true با wall-flat ناسازگار بود).
 *  [FIX-4] همهٔ ثابت‌های compile-time (self/wall-flat/surgery/motion) به
 *      پارامتر ROS منتقل شدند — بدون rebuild از yaml قابل تنظیم‌اند.
 *  [FIX-5] هیسترزیس روی تشخیص «صحنه متحرک» (ورود/خروج با دو آستانهٔ متفاوت)
 *      تا فیلتر حرکتی نزدیک آستانه flicker نکند. سرعت در اولین نمونه بدون
 *      damping مقداردهی می‌شود (EMA از صفر شروع نمی‌شود).
 *  [FIX-6] min_track_hits (تأیید زمانی قبل از انتشار) از نسخهٔ استاتیک
 *      برگردانده شد — در حالت داینامیک، خروجی متناوب جراحی خوشه بدون این
 *      گیت، جعبه‌های شبح تک‌فریمی منتشر می‌کرد.
 *  [FIX-7] eps ریز جراحی با فاصله تطبیق می‌یابد (در برد دور، نقاط مانع واقعی
 *      پراکنده‌ترند و eps ثابت ۰٫۱۲ آن‌ها را می‌شکست).
 *  [FIX-8] fallback جراحی: اگر همهٔ تلاش‌های تفکیک شکست خورد ولی خوشهٔ اصلی
 *      از گیت‌های ابعادی عبور می‌کرد، خوشه به‌جای حذف کامل نگه داشته می‌شود
 *      (حذف سکوت‌آمیز = علت اصلی «جعبه در نیمی از فریم‌ها نیست»).
 *  [FIX-9] ارتفاع نسبت به کف (floor_z fallback / صفحهٔ کف اختیاری) و رمپ
 *      min_height با فاصله از نسخهٔ استاتیک برگردانده شد — ارتفاع اجسام
 *      مسطحِ نیمه‌بلعیده‌شده در زمین درست سنجیده می‌شود.
 *  [FIX-10] فیلتر rear فقط برای نیم‌فضای عقب (x < mot_rear_x_max) اعمال
 *      می‌شود تا در حرکت عقب/چرخش، مانع واقعی جلو سرکوب نشود.
 *  [OPT] obb_yaw_from_2d: yaw جعبه از PCA دوبعدی روی xy (پایدار) به‌جای
 *      cross با نویز tilt — مرکز OBB کمتر jitter می‌کند → سرعت تمیزتر.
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
    // رمپ خطی آستانهٔ ارتفاع با فاصله (از نسخهٔ استاتیک برگردانده شد):
    // min_obstacle_height_far ≤ 0 → غیرفعال (آستانه ثابت، رفتار قبلی)
    double min_obstacle_height_far = -1.0;  // [m] آستانه در برد height_far_range
    double height_far_range      = 3.0;     // [m] مرجع درون‌یابی خطی
    // ارتفاع نسبت به کف: برای اجسام مسطحِ نیمه‌بلعیده‌شده در زمین، ضخامت OBB
    // فقط ضخامت لایهٔ بازمانده است؛ ارتفاع واقعی = بالاترین نقطه − کف.
    bool   use_floor_height_gate = true;
    double floor_z               = 0.0;  // [m] fallback (اگر صفحه کف set شود، آن مقدم است)
    double max_obstacle_height = 1.80;  // [m] بلندتر از این = دیوار/ساختمان
    double max_obstacle_width  = 3.00;  // [m] بزرگ‌ترین بعد افقی مجاز
    double max_obstacle_volume = 8.00;  // [m³]
    double wall_aspect_ratio   = 3.00;  // حداکثر نسبت ارتفاع/عرض
    double wall_min_width      = 1.00;  // [m] عرض min افقی برای تشخیص «دیوار»

    // ── self-filter مکانی (ساختار خود ربات) ──────────────────────────────
    // ⚠️ خطر: مانع واقعیِ بلند در برد < range هم حذف می‌شود — در سناریوی
    // approach که ربات به مانع نزدیک می‌شود، آستانه‌ها را محافظه‌کار بگذار.
    bool   self_filter_enable = true;
    double self_filter_range  = 1.0;   // [m] نزدیک‌تر از این
    double self_filter_height = 0.8;   // [m] و بلندتر از این = ساختار ربات

    // ── wall-flat: قطعهٔ دیوار = صفحهٔ بزرگِ نازکِ بلند ──────────────────
    bool   wall_flat_enable      = true;
    double wall_flat_h           = 0.8;   // [m] حداقل ارتفاع
    double wall_flat_area        = 1.5;   // [m2] حداقل مساحت صفحه w*h
    double wall_flat_thick       = 0.25;  // [m] حداکثر ضخامت wmin
    // صفحه‌هایی که classifyShape آن‌ها را BOARD تشخیص دهد از این گیت معاف‌اند
    // (تداخل قبلی: صفحهٔ چوبی بزرگ = مانع هدف، ولی wall-flat آن را رد می‌کرد)
    bool   wall_flat_skip_boards = true;

    // ── جراحی خوشهٔ ادغام‌شده (مانع چسبیده به دیوار) ──────────────────────
    bool   surgery_enable     = true;
    double surgery_min_range  = 1.2;   // [m] فقط خوشه‌های دورتر از این
    double surgery_h          = 0.7;   // [m] ارتفاع ≥ این → کاندید
    double surgery_vol        = 1.5;   // [m3] و حجم ≥ این
    double surgery_fine_eps   = 0.12;  // [m] eps ریز (تلاش اول)
    double surgery_fine_eps2  = 0.08;  // [m] تلاش دوم اگر خوشه نشکست
    // eps ریز با فاصله رشد کند (مانع دور چگالی کمتر دارد و با eps ثابت می‌شکند)
    bool   surgery_adaptive_eps = true;
    double surgery_z_floor    = 0.06;  // [m] حذف باند تماس با زمین (پل دیوار-مانع)
    double surgery_z_split    = 0.6;   // [m] باند بالا = فقط دیوار
    double surgery_plane_tol2 = 0.12;  // [m] نیم‌باند حذف نقاط نزدیک صفحهٔ برآوردشده
    double surgery_max_vol    = 0.8;   // [m3] سقف حجم خروجی جراحی
    int    surgery_min_remain = 30;    // حداقل نقاط زیرخوشه برای پذیرش
    // اگر همهٔ تلاش‌های تفکیک شکست خورد ولی خوشهٔ اصلی گیت‌های ابعادی را
    // می‌گذراند، خوشهٔ اصلی نگه داشته شود (بهتر از dropout کامل مانع)
    bool   surgery_fallback_keep = true;

    // ── لایه‌برداری صفحهٔ عمودی غالب (دیوار) قبل از تفکیک ────────────────
    // مشکل پایدار: مانعِ چسبیده به دیوار با آن یک خوشه می‌شود و چون پل اتصال
    // همیشه روی زمین نیست، حذف باند زمینی و کلاسترینگ ریز کافی نیستند. این
    // مرحله بزرگ‌ترین صفحهٔ عمودی خوشه (نرمال افقی) را با PCA پیدا می‌کند؛
    // اگر گسترهٔ درون‌صفحه‌ای inlierها به‌اندازهٔ «دیوار» بود (نه وجه خود
    // مانع)، آن‌ها حذف می‌شوند و باقی‌مانده وارد کلاسترینگ ریز می‌شود.
    // تریگر نجات: خوشه‌ای هم که با wall/wall-flat/h>max/w>max/v>max رد
    // می‌شد، ابتدا وارد این مسیر می‌شود تا مانعِ داخلش نجات پیدا کند.
    bool   wall_remove_enable      = true;
    double wall_remove_tol         = 0.06;  // [m] آستانه فاصله inlier (باید ≥ leaf وکسل باشد)
    int    wall_remove_min_inliers = 40;    // حداقل نقاط inlier صفحه
    double wall_remove_min_ratio   = 0.25;  // حداقل سهم inlier از نقاط خوشه
    double wall_remove_min_width   = 0.8;   // [m] حداقل گستره افقی صفحه (دیوار، نه وجه مانع)
    double wall_remove_min_height  = 0.5;   // [m] حداقل گستره قائم صفحه
    int    wall_remove_max_planes  = 2;     // حداکثر صفحه‌های پیاپی قابل حذف
    double wall_remove_max_tilt_deg = 25.0; // [deg] حداکثر انحراف نرمال صفحه از افق
    // ── لایه‌برداری صفحهٔ افقی غالب (تودهٔ کفی misclassified) ───────────
    bool   slab_peel_enable      = false;  // پیش‌فرض خاموش (پایدار)
    double slab_peel_tol         = 0.06;   // [m] آستانهٔ فاصلهٔ inlier
    double slab_peel_min_nz      = 0.90;   // حداقل |n.z| (افقی بودن)
    int    slab_peel_min_inliers = 150;    // حداقل نقاط inlier (تودهٔ بزرگ)
    double slab_peel_min_extent  = 0.8;    // [m] حداقل گسترهٔ درون‌صفحه‌ای
    int    slab_peel_max_planes  = 1;      // حداکثر صفحه‌های افقی پیاپی
    int    wall_rescue_min_remain = 0;    // حداقل نقاط باقیمانده برای نجات wallish (0=خاموش)

    // ── ردیابی زمانی ──────────────────────────────────────────────────────
    bool   enable_tracking = true;
    double tracking_gate   = 0.80;      // [m] حداکثر جابجایی بین دو فریم
    int    track_max_age   = 5;         // تعداد فریم گم‌شدنی قبل از حذف track
    int    min_track_hits  = 1;         // حداقل فریم‌های دیده‌شدن قبل از انتشار (۱ = خاموش)

    // ── فیلتر مبتنی بر حرکت (self / rear در حالت داینامیک) ────────────────
    bool   motion_filter_enable = true;
    // هیسترزیس: ورود به حالت «صحنه متحرک» با آستانهٔ بالاتر، خروج با پایین‌تر
    double mot_scene_vmin_on  = 0.30;  // [m/s] میانهٔ |v| ترک‌ها > این → moving
    double mot_scene_vmin_off = 0.15;  // [m/s] میانهٔ |v| < این → static
    double mot_self_vmax      = 0.20;  // [m/s] |v| زیر این در حال حرکت = روی ربات
    double mot_rear_rvmin     = 0.15;  // [m/s] سرعت شعاعی مثبت بیشتر = دورشونده
    double mot_rear_x_max     = 0.0;   // [m] فیلتر rear فقط برای x < این (نیم‌فضای عقب)
    int    mot_min_age        = 3;     // ترک‌های جوان‌تر فیلتر نمی‌شوند

    // ── تشخیص شکل (صفحه چوبی / جعبه) ──────────────────────────────────────
    bool   enable_shape_classification = true;
    double board_thickness_max  = 0.08;  // [m] حداکثر ضخامت صفحه
    double board_planarity_min  = 0.75;  // حداقل planarity برای صفحه (۰..۱)
    double board_min_area       = 0.04;  // [m²] حداقل مساحت بزرگ‌ترین وجه صفحه
    double box_min_dim          = 0.10;  // [m] حداقل کوچک‌ترین بعد جعبه
    double box_max_dim          = 1.50;  // [m] حداکثر بزرگ‌ترین بعد جعبه
    bool   keep_boards_only     = false; // true → فقط صفحه‌ها نگه داشته می‌شوند
    bool   keep_boxes_only      = false; // true → فقط جعبه‌ها نگه داشته می‌شوند

    // ── OBB ────────────────────────────────────────────────────────────────
    // true → yaw از PCA دوبعدی روی xy (پایدار، مستقل از نویز tilt)؛
    // false → رفتار قبلی (cross با بردار ویژهٔ عمودی — yaw ناپایدار)
    bool   obb_yaw_from_2d = false;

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
    int vel_samples = 0;  // تعداد نمونه‌های سرعت (۰ = سرعت هنوز معتبر نیست)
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

    // صفحه کف فریم جاری (اختیاری — اگر segmentation آن را برآورد کرده باشد).
    // نرمال باید رو به بالا باشد تا فاصلهٔ علامت‌دار مثبت = بالای کف.
    void setFloorPlane(const Eigen::Vector4f& plane) {
        floor_plane_ = plane;
        has_floor_plane_ = true;
    }
    void clearFloorPlane() { has_floor_plane_ = false; }

private:
    double epsForRange(double range) const;
    // گیت‌های ابعادی مشترک مسیر اصلی و جراحی — nullptr یعنی PASS
    const char* dimensionalGate(const OrientedBox& b, double h) const;
    // ارتفاع مؤثر خوشه: نسبت به صفحهٔ کف (اگر هست) یا floor_z یا ضخامت OBB
    double effectiveHeight(const pcl::PointCloud<PointT>::Ptr& cloud,
                           const std::vector<int>& indices,
                           const OrientedBox& b) const;
    // حذف صفحه(های) عمودی غالب (دیوار) از خوشه؛ ایندکس‌های باقی‌مانده برمی‌گردد
    std::vector<int> peelWallPlanes(const pcl::PointCloud<PointT>::Ptr& cloud,
                                    const std::vector<int>& indices) const;

    // حذف صفحهٔ افقی غالب (تودهٔ کفی) از خوشه؛ ایندکس‌های باقی‌مانده (جسم)
    std::vector<int> peelSlabPlanes(const pcl::PointCloud<PointT>::Ptr& cloud,
                                    const std::vector<int>& indices) const;

    pcl::search::KdTree<PointT>::Ptr tree_;

    // وضعیت ردیابی
    std::vector<TrackedObstacle> tracks_;
    int next_id_ = 1;

    // هیسترزیس حالت حرکت صحنه (فیلتر self/rear)
    bool scene_moving_ = false;

    // صفحه کف اختیاری برای گیت ارتفاع نسبت به زمین
    Eigen::Vector4f floor_plane_ = Eigen::Vector4f::Zero();
    bool            has_floor_plane_ = false;
};

#endif // OBSTACLE_DETECTION_HPP_
