#include "obstacle_detection.hpp"
#include <numeric>
#include <iomanip>
#include <iostream>
#include <cstring>

// ============================================================
//  eps تطبیقی: رشد خطی با فاصله + سقف
// ============================================================
double ObstacleDetector::epsForRange(double range) const
{
    const double eps = params.cluster_eps_near + params.cluster_eps_slope * range;
    return std::min(eps, params.cluster_eps_max);
}

// ============================================================
//  ۱. فیلتر چگالی پلاری — حذف نویز پراکنده دوربین عمق
//
//  ایده: نویز دوربین عمق در فضای پلاری (r, θ) پراکنده و گپ‌دار است
//  ولی مانع واقعی در سلول‌های مجاور چگالیت دارد. هر نقطه فقط اگر
//  در همسایگی 3×3 سلول پلاری خود حداقل polar_min_points نقطه داشته
//  باشد نگه داشته می‌شود.
// ============================================================
pcl::PointCloud<PointT>::Ptr ObstacleDetector::polarDensityFilter(
    const pcl::PointCloud<PointT>::Ptr& cloud)
{
    auto out = std::make_shared<pcl::PointCloud<PointT>>();
    if (!cloud || cloud->empty()) return out;

    const double dr     = std::max(1e-3, params.polar_radial_bin);
    const double dt_deg = std::max(0.1,  params.polar_angular_bin);
    const int n_theta   = static_cast<int>(std::ceil(360.0 / dt_deg));

    // ── ساخت هیستوگرام پلاری ─────────────────────────────────────────────
    std::unordered_map<long long, int> bin_count;
    bin_count.reserve(cloud->size() / 2 + 1);

    auto binOf = [&](const PointT& p, int& ri, int& ti) -> bool {
        double r = std::hypot(p.x, p.y);
        if (r < params.min_range) return false;
        ri = static_cast<int>(std::floor(r / dr));
        double deg = std::atan2(static_cast<double>(p.y), static_cast<double>(p.x)) * 180.0 / M_PI;
        if (deg < 0.0) deg += 360.0;
        ti = static_cast<int>(std::floor(deg / dt_deg)) % n_theta;
        return true;
    };

    const int N = static_cast<int>(cloud->size());
    std::vector<int> ris(N, -1), tis(N, -1);
    std::vector<double> rads(N, 0.0);   // شعاع ذخیره‌شده — hypot دوباره حساب نشود
    for (int i = 0; i < N; ++i)
    {
        if (!binOf(cloud->points[i], ris[i], tis[i])) continue;
        rads[i] = std::hypot(static_cast<double>(cloud->points[i].x),
                             static_cast<double>(cloud->points[i].y));
        long long key = (static_cast<long long>(ris[i]) << 21) ^ tis[i];
        bin_count[key]++;
    }

    // ── فیلتر کردن ────────────────────────────────────────────────────────
    out->reserve(cloud->size());
    for (int i = 0; i < N; ++i)
    {
        if (ris[i] < 0) continue;  // نزدیک‌تر از min_range → حذف
        int count = 0;
        for (int a = -1; a <= 1; ++a)
        {
            int rr = ris[i] + a;
            if (rr < 0) continue;
            for (int b = -1; b <= 1; ++b)
            {
                int tt = (tis[i] + b + n_theta) % n_theta;
                long long key = (static_cast<long long>(rr) << 21) ^ tt;
                auto it = bin_count.find(key);
                if (it != bin_count.end()) count += it->second;
            }
        }
        // آستانهٔ چگالی وابسته به فاصله — نقاط دور (مانع کم‌نقطه) راحت‌تر عبور می‌کنند
        const int thr = (rads[i] >= params.polar_far_range)
                            ? std::max(1, params.polar_min_points_far)
                            : params.polar_min_points;
        if (count >= thr)
            out->points.push_back(cloud->points[i]);
    }

    out->width  = out->points.size();
    out->height = 1;
    return out;
}

// ============================================================
//  ۲. Adaptive Euclidean Clustering (BFS + kd-tree)
//
//  هر نقطه با شعاع eps(r) خودش همسایه‌ها را جمع می‌کند:
//      eps(r) = min(eps_max, eps_near + slope * r)
// ============================================================
std::vector<std::vector<int>> ObstacleDetector::adaptiveClustering(
    const pcl::PointCloud<PointT>::Ptr& cloud)
{
    std::vector<std::vector<int>> clusters;
    if (!cloud || cloud->empty()) return clusters;

    if (!tree_) tree_.reset(new pcl::search::KdTree<PointT>);
    tree_->setInputCloud(cloud);

    const int N = static_cast<int>(cloud->size());
    std::vector<char> visited(N, 0);
    std::vector<int>   search_idx;
    std::vector<float> search_dist;

    for (int seed = 0; seed < N; ++seed)
    {
        if (visited[seed]) continue;

        std::vector<int> cluster;
        std::vector<int> queue(1, seed);
        visited[seed] = 1;

        while (!queue.empty())
        {
            int cur = queue.back();
            queue.pop_back();
            cluster.push_back(cur);

            const PointT& cp = cloud->points[cur];
            const double  cr = std::hypot(cp.x, cp.y);
            const double  ce = params.adaptive_clustering
                                   ? epsForRange(cr)
                                   : params.cluster_eps_fixed;

            int found = tree_->radiusSearch(cp, ce, search_idx, search_dist);
            for (int k = 0; k < found; ++k)
            {
                int j = search_idx[k];
                if (!visited[j]) { visited[j] = 1; queue.push_back(j); }
            }
        }

        // ── گیت اندازه + فاصله ────────────────────────────────────────────
        Eigen::Vector4f centroid;
        pcl::compute3DCentroid(*cloud, cluster, centroid);
        const double range = std::hypot(centroid[0], centroid[1]);

        bool keep = cluster.size() >= static_cast<size_t>(params.min_cluster_size);
        if (!keep && range > params.far_range &&
            cluster.size() >= static_cast<size_t>(params.far_min_cluster_size))
            keep = true;  // مانع دور با نقاط کم
        if (params.max_cluster_size > 0 &&
            cluster.size() > static_cast<size_t>(params.max_cluster_size))
            keep = false; // کلاستر غول‌پیکر = دیوار/سقف

        if (keep) clusters.push_back(std::move(cluster));
    }

    return clusters;
}

// ============================================================
//  ۳. محاسبه OBB با PCA + تراز محور z با جاذبه
//
//  obb_yaw_from_2d=true: yaw از PCA دوبعدی روی تصویر xy نقاط — پایدار و
//  مستقل از نویز tilt؛ مرکز جعبه بین فریم‌ها کمتر می‌پرد و برآورد سرعت
//  تمیزتر می‌شود (مهم برای فیلتر حرکتی). false = رفتار قبلی.
// ============================================================
bool ObstacleDetector::computeOBB(const pcl::PointCloud<PointT>::Ptr& cloud,
                                  const std::vector<int>& indices,
                                  OrientedBox& box)
{
    const size_t n = indices.size();
    if (n < 3) return false;

    // مرکز
    Eigen::Vector3f mean = Eigen::Vector3f::Zero();
    for (int idx : indices)
        mean += Eigen::Vector3f(cloud->points[idx].x,
                                cloud->points[idx].y,
                                cloud->points[idx].z);
    mean /= static_cast<float>(n);

    // کوواریانس ۳بعدی (برای eigenvalues و مسیر قدیمی)
    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
    for (int idx : indices)
    {
        Eigen::Vector3f v = Eigen::Vector3f(cloud->points[idx].x,
                                            cloud->points[idx].y,
                                            cloud->points[idx].z) - mean;
        cov += v * v.transpose();
    }
    cov /= static_cast<float>(n);

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
    if (es.info() != Eigen::Success) return false;
    const Eigen::Matrix3f& V = es.eigenvectors();  // ستون‌ها صعودی اند

    Eigen::Matrix3f R;
    if (params.obb_yaw_from_2d)
    {
        // ── yaw پایدار از PCA دوبعدی روی xy ───────────────────────────────
        Eigen::Matrix2f cov2 = Eigen::Matrix2f::Zero();
        for (int idx : indices)
        {
            const float dx = cloud->points[idx].x - mean.x();
            const float dy = cloud->points[idx].y - mean.y();
            cov2(0,0) += dx*dx; cov2(0,1) += dx*dy;
            cov2(1,0) += dx*dy; cov2(1,1) += dy*dy;
        }
        cov2 /= static_cast<float>(n);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> es2(cov2);
        if (es2.info() != Eigen::Success) return false;
        Eigen::Vector2f ex2 = es2.eigenvectors().col(1);  // بیشترین واریانس
        Eigen::Vector3f xax(ex2.x(), ex2.y(), 0.0f);
        if (xax.norm() < 1e-6f) xax = Eigen::Vector3f::UnitX();
        xax.normalize();
        Eigen::Vector3f zax = Eigen::Vector3f::UnitZ();
        Eigen::Vector3f yax = zax.cross(xax).normalized();
        R.col(0) = xax;  R.col(1) = yax;  R.col(2) = zax;
    }
    else
    {
        // ── مسیر قبلی: محور عمودی از PCA سه‌بعدی ──────────────────────────
        int zcol = 0;
        float best = -1.0f;
        for (int k = 0; k < 3; ++k)
        {
            float az = std::fabs(V(2, k));
            if (az > best) { best = az; zcol = k; }
        }
        Eigen::Vector3f zax = V.col(zcol);
        if (zax.z() < 0.0f) zax = -zax;

        Eigen::Vector3f xax = Eigen::Vector3f::UnitZ().cross(zax);
        if (xax.norm() < 1e-4f) xax = Eigen::Vector3f::UnitX();
        xax.normalize();
        Eigen::Vector3f yax = zax.cross(xax).normalized();
        R.col(0) = xax;  R.col(1) = yax;  R.col(2) = zax;
    }

    // پروجکت روی محورها و یافتن min/max
    Eigen::Vector3f mn =  Eigen::Vector3f::Constant( std::numeric_limits<float>::max());
    Eigen::Vector3f mx =  Eigen::Vector3f::Constant(-std::numeric_limits<float>::max());
    for (int idx : indices)
    {
        Eigen::Vector3f q = R.transpose() *
            (Eigen::Vector3f(cloud->points[idx].x,
                             cloud->points[idx].y,
                             cloud->points[idx].z) - mean);
        mn = mn.cwiseMin(q);
        mx = mx.cwiseMax(q);
    }

    box.dimensions = (mx - mn).cwiseMax(0.02f);
    box.center     = mean + R * (0.5f * (mx + mn));
    box.axes       = R;
    // مقادیر ویژه به ترتیب نزولی (λ1 ≥ λ2 ≥ λ3) — برای تشخیص شکل
    box.eigenvalues = Eigen::Vector3f(es.eigenvalues()(2),
                                      es.eigenvalues()(1),
                                      es.eigenvalues()(0));
    box.point_count = static_cast<int>(n);
    box.range      = std::hypot(box.center.x(), box.center.y());
    return true;
}

// ============================================================
//  ۳.۵ تشخیص شکل: صفحه چوبی (BOARD) یا جعبه (BOX)
// ============================================================
void ObstacleDetector::classifyShape(OrientedBox& box) const
{
    box.shape_class = ShapeClass::UNKNOWN;

    const float l1 = box.eigenvalues.x();
    const float l2 = box.eigenvalues.y();
    const float l3 = box.eigenvalues.z();
    if (l1 <= 0.0f) return;

    const double planarity = static_cast<double>((l2 - l3) / l1);

    double d[3] = { static_cast<double>(box.dimensions.x()),
                    static_cast<double>(box.dimensions.y()),
                    static_cast<double>(box.dimensions.z()) };
    std::sort(d, d + 3, std::greater<double>());
    const double dmax      = d[0];
    const double thickness = d[2];
    const double face_area = d[0] * d[1];   // مساحت بزرگ‌ترین وجه

    // ── صفحه/تخته ─────────────────────────────────────────────────────────
    if (planarity >= params.board_planarity_min &&
        thickness  <= params.board_thickness_max &&
        face_area  >= params.board_min_area)
    {
        box.shape_class = ShapeClass::BOARD;
        return;
    }

    // ── جعبه‌مانند ─────────────────────────────────────────────────────────
    if (thickness >= params.box_min_dim && dmax <= params.box_max_dim)
        box.shape_class = ShapeClass::BOX;
}

// ============================================================
//  ارتفاع مؤثر خوشه: برای اجسام مسطحِ نیمه‌بلعیده‌شده در زمین، ضخامت OBB
//  فقط ضخامت لایهٔ نقاط بازمانده است؛ معیار درست «بیشترین ارتفاع نقطه از
//  کف» است. صفحهٔ کف (اگر set شده) مقدم است، وگرنه floor_z.
// ============================================================
double ObstacleDetector::effectiveHeight(
    const pcl::PointCloud<PointT>::Ptr& cloud,
    const std::vector<int>& indices,
    const OrientedBox& b) const
{
    if (!params.use_floor_height_gate)
        return b.dimensions.z();

    if (has_floor_plane_)
    {
        Eigen::Vector4f plane = floor_plane_;
        if (plane[2] < 0.0f) plane = -plane;   // فاصلهٔ مثبت = بالای کف
        float max_dist = -std::numeric_limits<float>::max();
        for (int idx : indices)
        {
            const auto& p = cloud->points[idx];
            const float dist = plane[0]*p.x + plane[1]*p.y +
                               plane[2]*p.z + plane[3];
            if (dist > max_dist) max_dist = dist;
        }
        return static_cast<double>(max_dist);
    }

    float max_z = -std::numeric_limits<float>::max();
    for (int idx : indices)
        max_z = std::max(max_z, cloud->points[idx].z);
    return static_cast<double>(max_z) - params.floor_z;
}

// ============================================================
//  گیت‌های ابعادی مشترک (مسیر اصلی + خروجی جراحی)
//  پیش‌شرط: classifyShape قبلاً روی b اجرا شده باشد (معافیت BOARD از
//  wall-flat به shape_class نیاز دارد). nullptr = PASS.
// ============================================================
const char* ObstacleDetector::dimensionalGate(const OrientedBox& b, double h) const
{
    const double dx   = b.dimensions.x();
    const double dy   = b.dimensions.y();
    const double w    = std::max(dx, dy);
    const double wmin = std::min(dx, dy);
    const double vol  = static_cast<double>(b.dimensions.prod());

    // حداقل ارتفاع تطبیقی با فاصله (اگر فعال باشد)
    double min_h = params.min_obstacle_height;
    if (params.min_obstacle_height_far > 0.0 && params.height_far_range > 0.0)
    {
        const double t = std::min(1.0, std::max(0.0, b.range / params.height_far_range));
        min_h = params.min_obstacle_height +
                (params.min_obstacle_height_far - params.min_obstacle_height) * t;
    }

    if (h < min_h) return "h<min";
    // self-filter مکانی: بلندِ بسیار نزدیک = ساختار خود ربات
    if (params.self_filter_enable &&
        b.range < params.self_filter_range && h > params.self_filter_height)
        return "self-tall";
    // wall-flat: صفحهٔ بزرگِ نازکِ بلند = قطعهٔ دیوار
    //  [BUGFIX-3] صفحه‌ای که BOARD شناخته شده معاف است — قبلاً صفحهٔ چوبیِ
    //  بزرگ (مانع هدف) به‌عنوان دیوار رد می‌شد و keep_boards_only با این
    //  گیت ناسازگار بود.
    if (params.wall_flat_enable && h >= params.wall_flat_h &&
        w * h >= params.wall_flat_area && wmin <= params.wall_flat_thick)
    {
        const bool exempt = params.wall_flat_skip_boards &&
                            params.enable_shape_classification &&
                            b.shape_class == ShapeClass::BOARD;
        if (!exempt) return "wall-flat";
    }
    if (h > params.max_obstacle_height)  return "h>max";
    if (w > params.max_obstacle_width)   return "w>max";
    if (vol > params.max_obstacle_volume) return "v>max";
    if (wmin > params.wall_min_width &&
        w > 0.05 && h / w > params.wall_aspect_ratio) return "wall";
    return nullptr;
}

// ============================================================
//  ۴+۵. فیلتر ابعادی + ردیابی زمانی
// ============================================================
// ── برآورد صفحهٔ عمودی از باندِ بالای خوشه (z≥SPLIT: فقط دیوار) ──
// کوچک‌ترین بردارِ ویژهٔ کوواریانس = نرمالِ صفحه. اگر نرمالِ قائم بود، صفحهٔ
// عمودی نیست (سقف/کف) و تفکیک لغو می‌شود.
static bool fitVerticalPlane(const pcl::PointCloud<PointT>::Ptr& cloud,
                             const std::vector<int>& indices,
                             Eigen::Vector3f& n_out, Eigen::Vector3f& q_out)
{
    if (indices.size() < 20) return false;
    Eigen::Vector3f mean = Eigen::Vector3f::Zero();
    for (int idx : indices)
        mean += Eigen::Vector3f(cloud->points[idx].x, cloud->points[idx].y, cloud->points[idx].z);
    mean /= static_cast<float>(indices.size());

    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
    for (int idx : indices) {
        Eigen::Vector3f v = Eigen::Vector3f(cloud->points[idx].x,
                                            cloud->points[idx].y,
                                            cloud->points[idx].z) - mean;
        cov += v * v.transpose();
    }
    cov /= static_cast<float>(indices.size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
    if (es.info() != Eigen::Success) return false;
    const Eigen::Vector3f n = es.eigenvectors().col(0);
    if (std::fabs(n.z()) > 0.6f) return false;   // صفحهٔ عمودی نیست
    n_out = n; q_out = mean;
    return true;
}

// ── کلاسترینگِ ریزِ زیرمجموعه: مانعِ چگال از پراکندگیِ دیوار جدا می‌شود ──
static std::vector<std::vector<int>> fineClusterPoints(
    const pcl::PointCloud<PointT>::Ptr& cloud,
    const std::vector<int>& indices,
    double eps, int min_pts)
{
    auto sub = std::make_shared<pcl::PointCloud<PointT>>();
    sub->points.reserve(indices.size());
    for (int idx : indices) sub->points.push_back(cloud->points[idx]);

    pcl::search::KdTree<PointT> tree;
    tree.setInputCloud(sub);
    const int n = static_cast<int>(sub->points.size());
    std::vector<char> visited(n, 0);
    std::vector<int>   sidx;
    std::vector<float> sdist;
    std::vector<std::vector<int>> out;

    for (int seed = 0; seed < n; ++seed)
    {
        if (visited[seed]) continue;
        std::vector<int> comp, q(1, seed);
        visited[seed] = 1;
        while (!q.empty())
        {
            int cur = q.back(); q.pop_back();
            comp.push_back(cur);
            const int f = tree.radiusSearch(sub->points[cur], eps, sidx, sdist);
            for (int k = 0; k < f; ++k)
                if (!visited[sidx[k]]) { visited[sidx[k]] = 1; q.push_back(sidx[k]); }
        }
        if (static_cast<int>(comp.size()) >= min_pts)
        {
            std::vector<int> mapped;
            mapped.reserve(comp.size());
            for (int i : comp) mapped.push_back(indices[i]);
            out.push_back(std::move(mapped));
        }
    }
    return out;
}

// ============================================================
//  لایه‌برداری صفحهٔ عمودی غالب (دیوار)
//
//  در هر تکرار: PCA روی نقاط باقی‌مانده → کوچک‌ترین بردار ویژه = نرمال
//  صفحه. اگر نرمال تقریباً افقی بود (صفحهٔ عمودی)، یک refit روی inlierها
//  انجام می‌شود و صفحه فقط وقتی حذف می‌شود که «به‌اندازهٔ دیوار» باشد:
//  تعداد/سهم inlier کافی + گسترهٔ افقی ≥ wall_remove_min_width + گسترهٔ
//  قائم ≥ wall_remove_min_height. این دو گستره باعث می‌شوند وجهِ صافِ خود
//  مانع (مثل صفحهٔ چوبی کوچک) اشتباهی حذف نشود.

// ============================================================
// لایه‌برداری صفحهٔ افقی غالب (تودهٔ کفیِ misclassified) از خوشه
// وقتی CSF کف/سطحِ بین جسم و دیوار را obstacle کند، صفحهٔ افقیِ بزرگِ
// غالبِ خوشه را می‌کند و بقیه (جسم) را نگه می‌دارد. ایمنی: فقط صفحه‌های
// بزرگ (≥min_inliers و گستره ≥min_extent) کنده می‌شوند و فقط اگر
// باقیمانده هنوز خوشهٔ معتبری بماند (≥surgery_min_remain).
// ============================================================
std::vector<int> ObstacleDetector::peelSlabPlanes(
    const pcl::PointCloud<PointT>::Ptr& cloud,
    const std::vector<int>& indices) const
{
    std::vector<int> remaining = indices;

    for (int iter = 0; iter < params.slab_peel_max_planes; ++iter)
    {
        if (static_cast<int>(remaining.size()) < params.slab_peel_min_inliers) break;

        // برازش PCA: کوچک‌ترین بردار ویژه = نرمال صفحه (همان الگوی peelWallPlanes)
        Eigen::Vector3f q = Eigen::Vector3f::Zero();
        for (int idx : remaining)
            q += Eigen::Vector3f(cloud->points[idx].x,
                                 cloud->points[idx].y,
                                 cloud->points[idx].z);
        q /= static_cast<float>(remaining.size());
        Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
        for (int idx : remaining) {
            Eigen::Vector3f v = Eigen::Vector3f(cloud->points[idx].x,
                                                cloud->points[idx].y,
                                                cloud->points[idx].z) - q;
            cov += v * v.transpose();
        }
        cov /= static_cast<float>(remaining.size());
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
        if (es.info() != Eigen::Success) break;
        Eigen::Vector3f n = es.eigenvectors().col(0);

        if (std::fabs(n.z()) < static_cast<float>(params.slab_peel_min_nz)) {
            std::cout << "[SLAB-PEEL] break: plane not horizontal (|n.z|="
                      << std::fabs(n.z()) << " < " << params.slab_peel_min_nz << ")"
                      << std::endl;
            break;
        }

        // inlierهای صفحهٔ افقی
        std::vector<int> inl;
        inl.reserve(remaining.size());
        for (int idx : remaining) {
            const auto& p = cloud->points[idx];
            const float d = std::fabs(
                (Eigen::Vector3f(p.x, p.y, p.z) - q).dot(n));
            if (d < static_cast<float>(params.slab_peel_tol)) inl.push_back(idx);
        }
        if (static_cast<int>(inl.size()) < params.slab_peel_min_inliers) {
            std::cout << "[SLAB-PEEL] break: inliers=" << inl.size()
                      << " < " << params.slab_peel_min_inliers << std::endl;
            break;
        }

        // گسترهٔ درون‌صفحه‌ای (صفحهٔ بزرگ است یا فقط سَرِ یک جسم کوچک؟)
        Eigen::Vector3f u = (std::fabs(n.z()) < 0.9f)
            ? n.cross(Eigen::Vector3f::UnitZ()).normalized()
            : n.cross(Eigen::Vector3f::UnitX()).normalized();
        const Eigen::Vector3f v = n.cross(u);
        float umin = 1e9f, umax = -1e9f, vmin = 1e9f, vmax = -1e9f;
        for (int idx : inl) {
            const Eigen::Vector3f d = Eigen::Vector3f(cloud->points[idx].x,
                                                      cloud->points[idx].y,
                                                      cloud->points[idx].z) - q;
            const float pu = d.dot(u), pv = d.dot(v);
            umin = std::min(umin, pu); umax = std::max(umax, pu);
            vmin = std::min(vmin, pv); vmax = std::max(vmax, pv);
        }
        const double extent = std::max(static_cast<double>(umax - umin),
                                       static_cast<double>(vmax - vmin));
        if (extent < params.slab_peel_min_extent) {
            std::cout << "[SLAB-PEEL] break: extent=" << extent
                      << " < " << params.slab_peel_min_extent << std::endl;
            break;
        }

        // باقیمانده (جسم) — باید خوشهٔ معتبری بماند وگرنه هیچ نمی‌کنیم
        std::sort(inl.begin(), inl.end());
        std::vector<int> rest;
        rest.reserve(remaining.size() - inl.size());
        for (int idx : remaining)
            if (!std::binary_search(inl.begin(), inl.end(), idx)) rest.push_back(idx);
        if (static_cast<int>(rest.size()) < params.surgery_min_remain) {
            std::cout << "[SLAB-PEEL] break: remainder=" << rest.size()
                      << " < surgery_min_remain=" << params.surgery_min_remain
                      << " (keep everything)" << std::endl;
            break;
        }

        std::cout << "[SLAB-PEEL] removed plane: inliers=" << inl.size()
                  << "/" << remaining.size() << " extent=" << extent
                  << " nz=" << std::fabs(n.z()) << " -> remain=" << rest.size()
                  << std::endl;
        remaining = rest;
    }
    return remaining;
}

// ============================================================
std::vector<int> ObstacleDetector::peelWallPlanes(
    const pcl::PointCloud<PointT>::Ptr& cloud,
    const std::vector<int>& indices) const
{
    std::vector<int> remaining = indices;
    const double max_nz = std::sin(params.wall_remove_max_tilt_deg * M_PI / 180.0);

    for (int iter = 0; iter < params.wall_remove_max_planes; ++iter)
    {
        if (static_cast<int>(remaining.size()) < params.wall_remove_min_inliers) break;

        auto fitPlane = [&](const std::vector<int>& pts,
                            Eigen::Vector3f& n, Eigen::Vector3f& q) -> bool {
            if (pts.size() < 20) return false;
            q = Eigen::Vector3f::Zero();
            for (int idx : pts)
                q += Eigen::Vector3f(cloud->points[idx].x, cloud->points[idx].y, cloud->points[idx].z);
            q /= static_cast<float>(pts.size());
            Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
            for (int idx : pts) {
                Eigen::Vector3f v = Eigen::Vector3f(cloud->points[idx].x,
                                                    cloud->points[idx].y,
                                                    cloud->points[idx].z) - q;
                cov += v * v.transpose();
            }
            cov /= static_cast<float>(pts.size());
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
            if (es.info() != Eigen::Success) return false;
            n = es.eigenvectors().col(0);
            return true;
        };

        Eigen::Vector3f n, q;
        if (!fitPlane(remaining, n, q)) {
            std::cout << "[WALL-PEEL] break: PCA fit failed (n=" << remaining.size() << ")" << std::endl;
            break;
        }
        if (std::fabs(n.z()) > max_nz) {   // صفحهٔ عمودی نیست (کف/سقف/شیب‌دار)
            std::cout << "[WALL-PEEL] break: plane not vertical (|n.z|=" << std::fabs(n.z())
                      << " > " << max_nz << ")" << std::endl;
            break;
        }

        // inlierهای صفحه + refit یک‌باره روی inlierها (نقاط مانع، صفحه را منحرف می‌کنند)
        auto collectInliers = [&](const Eigen::Vector3f& nn, const Eigen::Vector3f& qq) {
            std::vector<int> inl;
            inl.reserve(remaining.size());
            for (int idx : remaining) {
                const auto& p = cloud->points[idx];
                const float d = std::fabs(
                    (Eigen::Vector3f(p.x, p.y, p.z) - qq).dot(nn));
                if (d < static_cast<float>(params.wall_remove_tol)) inl.push_back(idx);
            }
            return inl;
        };
        std::vector<int> inliers = collectInliers(n, q);
        if (inliers.size() >= 20) {
            Eigen::Vector3f n2, q2;
            if (fitPlane(inliers, n2, q2) && std::fabs(n2.z()) <= max_nz) {
                auto inliers2 = collectInliers(n2, q2);
                if (inliers2.size() >= inliers.size()) { n = n2; q = q2; inliers = std::move(inliers2); }
            }
        }

        if (static_cast<int>(inliers.size()) < params.wall_remove_min_inliers) {
            std::cout << "[WALL-PEEL] break: inliers=" << inliers.size()
                      << " < min_inliers=" << params.wall_remove_min_inliers
                      << " (tol=" << params.wall_remove_tol << " — با leaf وکسل بزرگ‌ترش کن)" << std::endl;
            break;
        }
        if (static_cast<double>(inliers.size()) <
            params.wall_remove_min_ratio * static_cast<double>(remaining.size())) {
            std::cout << "[WALL-PEEL] break: inlier ratio="
                      << static_cast<double>(inliers.size()) / static_cast<double>(remaining.size())
                      << " < " << params.wall_remove_min_ratio
                      << " (tol=" << params.wall_remove_tol << " — با leaf وکسل بزرگ‌ترش کن)" << std::endl;
            break;
        }

        // گسترهٔ درون‌صفحه‌ای: u = جهت افقی در صفحه، v = جهت قائم (z)
        Eigen::Vector3f u = Eigen::Vector3f::UnitZ().cross(n);
        if (u.norm() < 1e-6f) break;
        u.normalize();
        float umin =  std::numeric_limits<float>::max(), umax = -umin;
        float zmin =  std::numeric_limits<float>::max(), zmax = -zmin;
        for (int idx : inliers) {
            const auto& p = cloud->points[idx];
            const float pu = (Eigen::Vector3f(p.x, p.y, p.z) - q).dot(u);
            umin = std::min(umin, pu); umax = std::max(umax, pu);
            zmin = std::min(zmin, p.z); zmax = std::max(zmax, p.z);
        }
        const double extent_u = static_cast<double>(umax - umin);
        const double extent_z = static_cast<double>(zmax - zmin);
        if (extent_u < params.wall_remove_min_width ||
            extent_z < params.wall_remove_min_height)
        {
            std::cout << "[WALL-PEEL] plane too small (w=" << extent_u
                      << " h=" << extent_z << ") — keeping (obstacle face?)" << std::endl;
            break;   // صفحهٔ کوچک = احتمالاً وجه خود مانع → توقف
        }

        // حذف inlierها
        std::vector<char> is_inlier(cloud->size(), 0);
        for (int idx : inliers) is_inlier[idx] = 1;
        std::vector<int> next;
        next.reserve(remaining.size() - inliers.size());
        for (int idx : remaining) if (!is_inlier[idx]) next.push_back(idx);

        std::cout << "[WALL-PEEL] removed plane: inliers=" << inliers.size()
                  << "/" << remaining.size() << " w=" << extent_u << " h=" << extent_z
                  << " -> remain=" << next.size() << std::endl;
        remaining = std::move(next);
    }
    return remaining;
}

// ============================================================
//  pipeline کامل تشخیص
// ============================================================
std::vector<TrackedObstacle> ObstacleDetector::detect(
    const pcl::PointCloud<PointT>::Ptr& obstacle_cloud,
    double dt)
{
    int c_in    = obstacle_cloud ? static_cast<int>(obstacle_cloud->size()) : 0;
    int c_polar = 0, c_clusters = 0, c_obb = 0, c_dims = 0, c_final = 0;

    // ابر خالی reset نمی‌کند؛ ترک‌ها تا track_max_age فریم coast می‌کنند
    if (!obstacle_cloud || obstacle_cloud->empty()) {
        if (params.enable_tracking) return updateTracks({}, dt);
        return {};
    }

    pcl::PointCloud<PointT>::Ptr cloud = params.use_polar_filter
        ? polarDensityFilter(obstacle_cloud)
        : obstacle_cloud;
    c_polar = static_cast<int>(cloud->size());

    if (cloud->empty()) {
        std::cout << "[DET-GATES] in=" << c_in
                  << " polar=0 clusters=0 obb=0 dims=0 final=0 (polar killed all)"
                  << std::endl;
        if (params.enable_tracking) return updateTracks({}, dt);
        return {};
    }

    auto clusters = adaptiveClustering(cloud);
    c_clusters = static_cast<int>(clusters.size());

    std::vector<OrientedBox> boxes;
    boxes.reserve(clusters.size());
    for (const auto& c : clusters)
    {
        OrientedBox b;
        if (!computeOBB(cloud, c, b)) continue;
        c_obb++;

        // [FIX] تشخیص شکل قبل از گیت‌ها — معافیت BOARD از wall-flat به آن نیاز دارد
        if (params.enable_shape_classification)
            classifyShape(b);

        const double h = effectiveHeight(cloud, c, b);   // [FIX-9] ارتفاع نسبت به کف
        const double vol = static_cast<double>(b.dimensions.prod());

        // ── جراحی خوشهٔ ادغام‌شده ──
        // تریگر اصلی: خوشهٔ بزرگ/بلند در برد کافی. تریگر نجات: خوشه‌ای که
        // به‌خاطر «دیوارگونه» بودن در گیت‌های ابعادی رد می‌شود — احتمالاً
        // دیوار با مانع چسبیده است و با لایه‌برداری صفحهٔ دیوار نجات می‌یابد.
        // (self-tall عمداً نجات نمی‌یابد: ساختار خود ربات است.)
        const char* why_early = dimensionalGate(b, h);
        const bool wallish_fail = why_early &&
            (std::strcmp(why_early, "wall") == 0 ||
             std::strcmp(why_early, "wall-flat") == 0 ||
             std::strcmp(why_early, "h>max") == 0 ||
             std::strcmp(why_early, "w>max") == 0 ||
             std::strcmp(why_early, "v>max") == 0);
        const bool surgery_trigger = params.surgery_enable &&
            b.range >= params.surgery_min_range &&
            h >= params.surgery_h && vol >= params.surgery_vol;
        const bool rescue_trigger  = params.wall_remove_enable && wallish_fail;

        if (surgery_trigger || rescue_trigger)
        {
            // ۰) لایه‌برداری صفحهٔ عمودی غالب (دیوار) — قبل از هر تفکیکی.
            //    اگر چیزی نماند (خوشه = دیوار خالص)، مستقیم رد می‌شود.
            // اول صفحهٔ افقی غالب (تودهٔ کفی)، بعد صفحهٔ عمودی (دیوار)
            std::vector<int> peeled = c;
            if (params.slab_peel_enable)
                peeled = peelSlabPlanes(cloud, peeled);
            const std::vector<int> work = params.wall_remove_enable
                ? peelWallPlanes(cloud, peeled) : peeled;
            if (rescue_trigger)
                std::cout << "[RESCUE] wallish cluster (" << why_early << ") r="
                          << std::fixed << std::setprecision(2) << b.range
                          << " h=" << h << " n=" << c.size()
                          << " -> after peel=" << work.size() << std::endl;
            if (static_cast<int>(work.size()) < params.surgery_min_remain)
            {
                std::cout << "[SURGERY] nothing left after wall peel (pure wall)"
                          << std::endl;
                continue;
            }
            // [RESCUE-DISCARD] خوشهٔ wallish که پس از پوست‌کنی بیشترِ آستانه
            // حذف شده: باقیمانده «ریزهٔ دیوار» است، نه مانع. دور ریخته می‌شود
            // (مانعِ واقعی معمولاً خوشهٔ جدای خود را دارد یا از آستانه بزرگ‌تر
            // می‌ماند). با wall_rescue_min_remain=0 خاموش است.
            if (rescue_trigger && params.wall_rescue_min_remain > 0 &&
                static_cast<int>(work.size()) < params.wall_rescue_min_remain)
            {
                std::cout << "[RESCUE] discard wall residue: remain=" << work.size()
                          << " < " << params.wall_rescue_min_remain << std::endl;
                continue;
            }
            // [FIX-7] eps ریز تطبیقی با فاصله — مانع دور با eps ثابت می‌شکست
            double fine_eps1 = params.surgery_fine_eps;
            double fine_eps2 = params.surgery_fine_eps2;
            if (params.surgery_adaptive_eps) {
                const double adaptive = 0.6 * epsForRange(b.range);
                fine_eps1 = std::max(fine_eps1, adaptive);
                fine_eps2 = std::max(fine_eps2, 0.6 * adaptive);
            }

            // ۱) حذف باندِ تماس با زمین — پلِ اصلی اتصالِ دیوار-به-مانع
            std::vector<int> lifted;
            lifted.reserve(work.size());
            for (int idx : work)
                if (cloud->points[idx].z >= params.surgery_z_floor)
                    lifted.push_back(idx);
            const bool use_lifted = lifted.size() >= static_cast<size_t>(params.surgery_min_remain);

            auto trySubs = [&](const std::vector<int>& src, double eps, const char* tag) -> int {
                const auto subs = fineClusterPoints(cloud, src, eps, params.surgery_min_remain);
                std::cout << "[SURGERY] r=" << std::fixed << std::setprecision(2) << b.range
                          << " h=" << h << " v=" << vol << " n=" << src.size()
                          << " " << tag << " eps=" << eps << " subs=" << subs.size() << std::endl;
                int kept = 0;
                for (const auto& sub : subs)
                {
                    OrientedBox nb;
                    if (!computeOBB(cloud, sub, nb)) continue;
                    if (params.enable_shape_classification) classifyShape(nb);
                    const double h2 = effectiveHeight(cloud, sub, nb);
                    const double v2 = static_cast<double>(nb.dimensions.prod());
                    // [FIX] همان گیت‌های مسیر اصلی (شامل wall-flat با معافیت BOARD)
                    const char* why2 = dimensionalGate(nb, h2);
                    if (!why2 && v2 > params.surgery_max_vol) why2 = "v>surg";
                    std::cout << "[SURGERY]   -> r=" << nb.range << " h=" << h2
                              << " w=" << std::max(nb.dimensions.x(), nb.dimensions.y())
                              << " v=" << v2 << " n=" << nb.point_count
                              << (why2 ? (" FAIL:" + std::string(why2)) : " KEEP") << std::endl;
                    if (why2) continue;
                    bool keep2 = true;
                    if (params.keep_boards_only && nb.shape_class != ShapeClass::BOARD) keep2 = false;
                    if (params.keep_boxes_only  && nb.shape_class != ShapeClass::BOX)   keep2 = false;
                    if (keep2) { boxes.push_back(nb); c_dims++; c_final++; kept++; }
                }
                return kept;
            };

            // ۲) کلاسترینگِ ریز با eps بازگشتی
            int kept = 0;
            for (double eps : {fine_eps1, fine_eps2}) {
                kept = trySubs(use_lifted ? lifted : work, eps, use_lifted ? "zband" : "raw");
                if (kept > 0) break;
            }

            // ۳) چگال‌های نشکستنی: برشِ صفحه‌ای از باندِ بالا (فقط دیوار)
            if (kept == 0)
            {
                std::vector<int> high;
                for (int idx : work)
                    if (cloud->points[idx].z >= params.surgery_z_split)
                        high.push_back(idx);
                Eigen::Vector3f pn, pq;
                if (high.size() >= 40 && fitVerticalPlane(cloud, high, pn, pq)) {
                    std::vector<int> protrusion;
                    protrusion.reserve(work.size());
                    for (int idx : work) {
                        const auto& pt = cloud->points[idx];
                        const float d = std::fabs(
                            (Eigen::Vector3f(pt.x, pt.y, pt.z) - pq).dot(pn));
                        if (d >= static_cast<float>(params.surgery_plane_tol2))
                            protrusion.push_back(idx);
                    }
                    std::cout << "[SURGERY] plane-cut high=" << high.size()
                              << " -> protrusion=" << protrusion.size() << std::endl;
                    if (protrusion.size() >= static_cast<size_t>(params.surgery_min_remain))
                        kept = trySubs(protrusion, fine_eps1, "plane");
                }
            }

            // [FIX-8] fallback: اگر تفکیک شکست خورد ولی خوشهٔ اصلی خودش از
            // گیت‌های ابعادی می‌گذرد، نگهش دار — حذف سکوت‌آمیز قبلی علت
            // اصلی ناپدید شدن جعبه در بخشی از فریم‌ها بود.
            if (kept == 0 && params.surgery_fallback_keep) {
                const char* why_main = dimensionalGate(b, h);
                if (!why_main) {
                    bool keep_main = true;
                    if (params.keep_boards_only && b.shape_class != ShapeClass::BOARD) keep_main = false;
                    if (params.keep_boxes_only  && b.shape_class != ShapeClass::BOX)   keep_main = false;
                    if (keep_main) {
                        std::cout << "[SURGERY] fallback: keeping original cluster (r="
                                  << b.range << " h=" << h << ")" << std::endl;
                        boxes.push_back(b); c_dims++; c_final++;
                    }
                }
            }
            continue;   // خوشهٔ ادغامِ اصلی مصرف شد
        }

        // ── گیت‌های ابعادی مسیر اصلی ──
        const char* why = why_early;

        const char shp = (b.shape_class == ShapeClass::BOARD) ? 'B' :
                         (b.shape_class == ShapeClass::BOX)   ? 'X' : '-';

        if (c_obb <= 6)
            std::cout << "[CL] r=" << std::fixed << std::setprecision(2) << b.range
                      << " h=" << h
                      << " w=" << std::max(b.dimensions.x(), b.dimensions.y())
                      << " wmin=" << std::min(b.dimensions.x(), b.dimensions.y())
                      << " v=" << vol << " n=" << b.point_count
                      << " " << shp
                      << (why ? (" FAIL:" + std::string(why)) : " PASS")
                      << std::endl;

        if (why) continue;
        c_dims++;

        if (params.keep_boards_only && b.shape_class != ShapeClass::BOARD) continue;
        if (params.keep_boxes_only  && b.shape_class != ShapeClass::BOX)   continue;
        c_final++;

        boxes.push_back(b);
    }

    std::cout << "[DET-GATES] in=" << c_in
              << " polar=" << c_polar
              << " clusters=" << c_clusters
              << " obb=" << c_obb
              << " dims=" << c_dims
              << " final=" << c_final;
    if (!boxes.empty())
        std::cout << "  ranges=" << std::fixed << std::setprecision(2) << boxes.front().range;
    if (boxes.size() > 1)
        std::cout << "," << boxes.back().range;
    std::cout << std::endl;

    if (!params.enable_tracking) {
        std::vector<TrackedObstacle> instant;
        instant.reserve(boxes.size());
        for (const auto& b : boxes) {
            TrackedObstacle t;
            t.id = next_id_++;
            t.box = b;
            t.age = 1;
            instant.push_back(t);
        }
        return instant;
    }

    return updateTracks(boxes, dt);
}

// ============================================================
//  ردیابی + فیلتر مبتنی بر حرکت (self / rear)
//
//  [BUGFIX-1] فیلتر حرکتی و min_track_hits فقط روی «کپی خروجی» اعمال
//  می‌شوند؛ tracks_ (state داخلی) دست‌نخورده می‌ماند. قبلاً tracks_ خود
//  جایگزین می‌شد و ترک‌های فیلترشده برای همیشه حذف می‌شدند → ظهور/محو
//  چرخه‌ای با ID جدید (flicker) و رشد بی‌نهایت شمارنده ID.
// ============================================================
std::vector<TrackedObstacle> ObstacleDetector::updateTracks(
    const std::vector<OrientedBox>& boxes, double dt)
{
    const size_t nt = tracks_.size();
    const size_t nb = boxes.size();
    std::vector<char> track_matched(nt, 0), box_matched(nb, 0);

    struct Cand { double d; size_t t, b; };
    std::vector<Cand> cands;
    for (size_t t = 0; t < nt; ++t)
    {
        for (size_t b = 0; b < nb; ++b)
        {
            // [BUGFIX-2] قبلاً min(d_stale, d_pred) بود — ناحیهٔ قبول مؤثر را
            // دوبرابر می‌کرد (جعبه نزدیک موقعیت قدیمی *یا* پیش‌بینی‌شده) و
            // در صحنهٔ شلوغ ID-switch می‌داد. حالا: اگر سرعت معتبر است فقط
            // موقعیت پیش‌بینی‌شده معیار است؛ وگرنه موقعیت فعلی.
            const bool vel_ok = tracks_[t].vel_samples >= 2;
            double d;
            if (vel_ok) {
                const double span = dt * static_cast<double>(tracks_[t].missed + 1);
                const double px = tracks_[t].box.center.x() + tracks_[t].velocity.x() * span;
                const double py = tracks_[t].box.center.y() + tracks_[t].velocity.y() * span;
                d = std::hypot(boxes[b].center.x() - px,
                               boxes[b].center.y() - py);
            } else {
                d = std::hypot(boxes[b].center.x() - tracks_[t].box.center.x(),
                               boxes[b].center.y() - tracks_[t].box.center.y());
            }
            if (d < params.tracking_gate) cands.push_back({d, t, b});
        }
    }
    std::sort(cands.begin(), cands.end(),
              [](const Cand& a, const Cand& b){ return a.d < b.d; });

    std::vector<Eigen::Vector2f> new_vel(nt, Eigen::Vector2f::Zero());
    std::vector<char> has_vel(nt, 0);
    for (const auto& c : cands)
    {
        if (track_matched[c.t] || box_matched[c.b]) continue;
        track_matched[c.t] = 1;
        box_matched[c.b]   = 1;

        auto& tr = tracks_[c.t];
        if (dt > 1e-4)
        {
            const double span = dt * static_cast<double>(tr.missed + 1);
            Eigen::Vector2f v(
                static_cast<float>((boxes[c.b].center.x() - tr.box.center.x()) / span),
                static_cast<float>((boxes[c.b].center.y() - tr.box.center.y()) / span));
            // [FIX-5] اولین نمونهٔ سرعت بدون damping مقداردهی می‌شود؛
            // قبلاً EMA از صفر شروع می‌شد و در age=mot_min_age هنوز ~۳۴٪
            // کمتر از مقدار واقعی بود → تشخیص «صحنه متحرک» دیر/ناپایدار.
            if (tr.vel_samples == 0)
                new_vel[c.t] = v;
            else
                new_vel[c.t] = tr.velocity * 0.7f + v * 0.3f;  // EMA هموارسازی
            has_vel[c.t] = 1;
        }
        tr.box    = boxes[c.b];
        tr.age++;
        tr.missed = 0;
    }

    for (size_t t = 0; t < nt; ++t)
        if (track_matched[t] && has_vel[t]) {
            tracks_[t].velocity = new_vel[t];
            tracks_[t].vel_samples++;
        }

    for (size_t b = 0; b < nb; ++b)
    {
        if (box_matched[b]) continue;
        TrackedObstacle tr;
        tr.id  = next_id_++;
        tr.box = boxes[b];
        tr.age = 1;
        tracks_.push_back(std::move(tr));
    }

    std::vector<TrackedObstacle> active;
    active.reserve(tracks_.size());
    for (size_t i = 0; i < tracks_.size(); ++i)
    {
        if (i < nt && !track_matched[i]) tracks_[i].missed++;
        if (tracks_[i].missed <= params.track_max_age)
            active.push_back(std::move(tracks_[i]));
    }
    tracks_.swap(active);

    // ── برآورد حرکت صحنه: میانهٔ |v| ترک‌های تأییدشدهٔ فعال ──────────────
    double scene_v = 0.0;
    {
        std::vector<double> sp;
        for (const auto& t : tracks_)
            if (t.age >= params.mot_min_age && t.missed == 0 && t.vel_samples >= 2)
                sp.push_back(t.velocity.norm());
        if (!sp.empty()) {
            std::nth_element(sp.begin(), sp.begin() + sp.size() / 2, sp.end());
            scene_v = sp[sp.size() / 2];
        }
    }

    // [FIX-5] هیسترزیس: ورود/خروج به حالت «صحنه متحرک» با دو آستانهٔ متفاوت
    // تا فیلتر حرکتی نزدیک آستانه بین روشن/خاموش نپرد (فلیکر خروجی).
    const bool was_moving = scene_moving_;
    if (scene_moving_) {
        if (scene_v < params.mot_scene_vmin_off) scene_moving_ = false;
    } else {
        if (scene_v > params.mot_scene_vmin_on) scene_moving_ = true;
    }

    // ── کپی خروجی — فیلترها فقط روی این اعمال می‌شوند ─────────────────────
    std::vector<TrackedObstacle> out = tracks_;

    int n_self = 0, n_rear = 0;
    if (params.motion_filter_enable && scene_moving_) {
        std::vector<TrackedObstacle> kept;
        kept.reserve(out.size());
        for (const auto& t : out) {
            if (t.missed > 0) { kept.push_back(t); continue; }  // coasted نگه داشته شود
            if (t.age >= params.mot_min_age && t.vel_samples >= 2 &&
                t.velocity.norm() < params.mot_self_vmax) {
                ++n_self; continue;                                  // self: نصب‌شده روی ربات
            }
            // [FIX-10] rear: فقط نیم‌فضای عقب — قبلاً در حرکت عقب/چرخش،
            // مانع واقعیِ جلو هم می‌توانست rv>۰ بگیرد و سرکوب شود.
            const double r = std::hypot(t.box.center.x(), t.box.center.y());
            if (t.age >= params.mot_min_age && t.vel_samples >= 2 &&
                t.box.center.x() < params.mot_rear_x_max && r > 1e-3) {
                const double rv = (t.box.center.x() * t.velocity.x() +
                                   t.box.center.y() * t.velocity.y()) / r;
                if (rv > params.mot_rear_rvmin) { ++n_rear; continue; }  // rear: پشت ربات
            }
            kept.push_back(t);
        }
        out.swap(kept);
    }

    // [FIX-6] تأیید زمانی: فقط ترک‌هایی که حداقل min_track_hits فریم متوالی
    // دیده شده‌اند منتشر می‌شوند؛ خروجی متناوب جراحی خوشه و شبح‌نقطه‌ها از
    // این گیت رد می‌شوند (state داخلی برای تطبیق فریم بعد سالم می‌ماند).
    int n_unconfirmed = 0;
    if (params.min_track_hits > 1) {
        std::vector<TrackedObstacle> confirmed;
        confirmed.reserve(out.size());
        for (const auto& t : out) {
            if (t.missed == 0 && t.age < params.min_track_hits) { ++n_unconfirmed; continue; }
            confirmed.push_back(t);
        }
        out.swap(confirmed);
    }

    std::cout << "[MOTION] scene_v=" << std::fixed << std::setprecision(2) << scene_v
              << " moving=" << (scene_moving_ ? 1 : 0)
              << (was_moving != scene_moving_ ? " [transition]" : "")
              << " self=" << n_self << " rear=" << n_rear
              << " unconfirmed=" << n_unconfirmed
              << " kept=" << out.size() << std::endl;

    return out;
}

void ObstacleDetector::resetTracks()
{
    tracks_.clear();
    next_id_ = 1;
    scene_moving_ = false;
}
