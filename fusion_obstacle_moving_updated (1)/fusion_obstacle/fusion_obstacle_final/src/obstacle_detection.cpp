#include "obstacle_detection.hpp"
#include <numeric>
#include <iomanip>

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
    for (int i = 0; i < N; ++i)
    {
        if (!binOf(cloud->points[i], ris[i], tis[i])) continue;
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
        // v2: آستانهٔ چگالی وابسته به فاصله — نقاط دور (مانع کم‌نقطه) راحت‌تر عبور می‌کنند
        const double r_i = std::hypot(static_cast<double>(cloud->points[i].x),
                                      static_cast<double>(cloud->points[i].y));
        const int thr = (r_i >= params.polar_far_range)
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

    // کوواریانس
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

    // انتخاب محوری که بیشترین |z| را دارد به‌عنوان محور عمودی
    int zcol = 0;
    float best = -1.0f;
    for (int k = 0; k < 3; ++k)
    {
        float az = std::fabs(V(2, k));
        if (az > best) { best = az; zcol = k; }
    }
    Eigen::Vector3f zax = V.col(zcol);
    if (zax.z() < 0.0f) zax = -zax;

    // ساخت قاب راست‌گرد با محور عمودی تراز با جاذبه
    Eigen::Vector3f xax = Eigen::Vector3f::UnitZ().cross(zax);
    if (xax.norm() < 1e-4f) xax = Eigen::Vector3f::UnitX();
    xax.normalize();
    Eigen::Vector3f yax = zax.cross(xax).normalized();

    Eigen::Matrix3f R;
    R.col(0) = xax;  R.col(1) = yax;  R.col(2) = zax;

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
//
//  λ1 ≥ λ2 ≥ λ3  (واریانس روی محورهای اصلی PCA):
//    planarity = (λ2 - λ3) / λ1    → نزدیک ۱ یعنی «صفحه»
//  صفحه: planarity بالا + ضخامت (کوچک‌ترین بعد) کم + مساحت وجه کافی
//  جعبه: هر سه بعد در بازه مجاز (نه صفحه نخست باشد)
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
    const double dmax     = d[0];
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
// eps ریز → نقاطِ چگالِ مانع (voxel 0.05) یکپارچه می‌مانند؛ پراکندگیِ
// دیوار (فاصلهٔ 0.15-0.3 بین نقاط) به تکه‌های کوچک می‌شکند و حذف می‌شود.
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
//  pipeline + self-filter مکانی + دیباگ [CL]
// ============================================================
static constexpr double SELF_FILTER_RANGE  = 1.0;   // [m]
static constexpr double SELF_FILTER_HEIGHT = 0.8;   // [m]

// ── wall-flat: قطعهٔ دیوار = صفحهٔ بزرگِ نازکِ بلند ──────────────
// اگر پوشش زون دور افتاد → WALL_FLAT_ENABLE را false کنید
static constexpr bool   WALL_FLAT_ENABLE = true;
static constexpr double WALL_FLAT_H      = 0.8;   // [m] حداقل ارتفاع
static constexpr double WALL_FLAT_AREA   = 1.5;   // [m2] حداقل مساحتٔ صفحه w*h
static constexpr double WALL_FLAT_THICK  = 0.25;  // [m] حداکثر ضخامت wmin

// ── جراحی خوشهٔ ادغام‌شده: کلاسترینگِ ریز (تفکیک مانعِ چگال از پراکندگیِ دیوار) ──
static constexpr bool   SURGERY_ENABLE     = true;
static constexpr double SURGERY_MIN_RANGE  = 1.2;   // [m] فقط خوشه‌های دور (بلوب نزدیک → self-tall)
static constexpr double SURGERY_H          = 0.7;   // [m] خوشه با ارتفاع ≥ این → کاندیدا
static constexpr double SURGERY_VOL        = 1.5;   // [m3] و حجم ≥ این
static constexpr double SURGERY_FINE_EPS   = 0.12;  // [m] نیم‌قطرِ ریزِ کلاسترینگِ داخلی (تلاش اول)
static constexpr double SURGERY_FINE_EPS2  = 0.08;  // [m] تلاش دوم اگر خوشه نشکست
static constexpr double SURGERY_Z_FLOOR    = 0.06;  // [m] حذف باندِ تماس با زمین (پلِ دیوار-مانع)
static constexpr double SURGERY_Z_SPLIT    = 0.6;   // [m] باندِ بالا = فقط دیوار (مانع کوتاه‌تر است)
static constexpr double SURGERY_PLANE_TOL2 = 0.12;  // [m] نیم‌باندِ حذفِ نقاطِ نزدیک به صفحهٔ برآوردشده
static constexpr double SURGERY_MAX_VOL    = 0.8;   // [m3] سقفِ حجمِ مخصوصِ خروجی جراحی (دیوارِ ورقه‌ای v≈1.3 رد)
static constexpr int    SURGERY_MIN_REMAIN = 30;    // حداقل نقاطِ زیرخوشه برای پذیرش

std::vector<TrackedObstacle> ObstacleDetector::detect(
    const pcl::PointCloud<PointT>::Ptr& obstacle_cloud,
    double dt)
{
    int c_in    = obstacle_cloud ? static_cast<int>(obstacle_cloud->size()) : 0;
    int c_polar = 0, c_clusters = 0, c_obb = 0, c_dims = 0, c_final = 0;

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

        const double h    = b.dimensions.z();
        const double dx   = b.dimensions.x();
        const double dy   = b.dimensions.y();
        const double w    = std::max(dx, dy);
        const double wmin = std::min(dx, dy);
        const double vol  = static_cast<double>(b.dimensions.prod());

        // ── جراحی خوشهٔ ادغام‌شده ──
        if (SURGERY_ENABLE && b.range >= SURGERY_MIN_RANGE &&
            h >= SURGERY_H && vol >= SURGERY_VOL)
        {
            // ۱) حذف باندِ تماس با زمین — پلِ اصلی اتصالِ دیوار-به-مانع
            std::vector<int> lifted;
            lifted.reserve(c.size());
            for (int idx : c)
                if (cloud->points[idx].z >= SURGERY_Z_FLOOR)
                    lifted.push_back(idx);
            const bool use_lifted = lifted.size() >= static_cast<size_t>(SURGERY_MIN_REMAIN);

            auto trySubs = [&](const std::vector<int>& src, double eps, const char* tag) -> int {
                const auto subs = fineClusterPoints(cloud, src, eps, SURGERY_MIN_REMAIN);
                std::cout << "[SURGERY] r=" << std::fixed << std::setprecision(2) << b.range
                          << " h=" << h << " v=" << vol << " n=" << c.size()
                          << " " << tag << " eps=" << eps << " subs=" << subs.size() << std::endl;
                int kept = 0;
                for (const auto& sub : subs)
                {
                    OrientedBox nb;
                    if (!computeOBB(cloud, sub, nb)) continue;
                    const double h2    = nb.dimensions.z();
                    const double w2    = std::max(nb.dimensions.x(), nb.dimensions.y());
                    const double wmin2 = std::min(nb.dimensions.x(), nb.dimensions.y());
                    const double v2    = static_cast<double>(nb.dimensions.prod());
                    const char* why2 = nullptr;
                    if      (h2 < params.min_obstacle_height)  why2 = "h<min";
                    else if (nb.range < SELF_FILTER_RANGE && h2 > SELF_FILTER_HEIGHT) why2 = "self-tall";
                    else if (h2 > params.max_obstacle_height)  why2 = "h>max";
                    else if (w2 > params.max_obstacle_width)   why2 = "w>max";
                    else if (v2 > params.max_obstacle_volume)  why2 = "v>max";
                    else if (v2 > SURGERY_MAX_VOL)             why2 = "v>surg";
                    else if (wmin2 > params.wall_min_width && w2 > 0.05 &&
                             h2 / w2 > params.wall_aspect_ratio) why2 = "wall";
                    std::cout << "[SURGERY]   -> r=" << nb.range << " h=" << h2
                              << " w=" << w2 << " v=" << v2 << " n=" << nb.point_count
                              << (why2 ? (" FAIL:" + std::string(why2)) : " KEEP") << std::endl;
                    if (why2) continue;
                    if (params.enable_shape_classification) classifyShape(nb);
                    bool keep2 = true;
                    if (params.keep_boards_only && nb.shape_class != ShapeClass::BOARD) keep2 = false;
                    if (params.keep_boxes_only  && nb.shape_class != ShapeClass::BOX)   keep2 = false;
                    if (keep2) { boxes.push_back(nb); c_dims++; c_final++; kept++; }
                }
                return kept;
            };

            // ۲) کلاسترینگِ ریز با eps بازگشتی
            int kept = 0;
            for (double eps : {SURGERY_FINE_EPS, SURGERY_FINE_EPS2}) {
                kept = trySubs(use_lifted ? lifted : c, eps, use_lifted ? "zband" : "raw");
                if (kept > 0) break;
            }

            // ۳) چگال‌های نشکستنی: برشِ صفحه‌ای از باندِ بالا (فقط دیوار)
            if (kept == 0)
            {
                std::vector<int> high;
                for (int idx : c)
                    if (cloud->points[idx].z >= SURGERY_Z_SPLIT)
                        high.push_back(idx);
                Eigen::Vector3f pn, pq;
                if (high.size() >= 40 && fitVerticalPlane(cloud, high, pn, pq)) {
                    std::vector<int> protrusion;
                    protrusion.reserve(c.size());
                    for (int idx : c) {
                        const auto& pt = cloud->points[idx];
                        const float d = std::fabs(
                            (Eigen::Vector3f(pt.x, pt.y, pt.z) - pq).dot(pn));
                        if (d >= static_cast<float>(SURGERY_PLANE_TOL2))
                            protrusion.push_back(idx);
                    }
                    std::cout << "[SURGERY] plane-cut high=" << high.size()
                              << " -> protrusion=" << protrusion.size() << std::endl;
                    if (protrusion.size() >= static_cast<size_t>(SURGERY_MIN_REMAIN))
                        kept = trySubs(protrusion, SURGERY_FINE_EPS, "plane");
                }
            }
            (void)kept;
            continue;   // خوشهٔ ادغامِ اصلی مصرف شد
        }

        const char* why = nullptr;
        if (h < params.min_obstacle_height)  why = "h<min";
        // self-filter مکانی: بلندِ بسیار نزدیک = ساختار خود ربات
        else if (b.range < SELF_FILTER_RANGE && h > SELF_FILTER_HEIGHT)
            why = "self-tall";
        // wall-flat: صفحهٔ بزرگِ نازکِ بلند = قطعهٔ دیوار
        else if (WALL_FLAT_ENABLE && h >= WALL_FLAT_H &&
                 w * h >= WALL_FLAT_AREA && wmin <= WALL_FLAT_THICK)
            why = "wall-flat";
        else if (h > params.max_obstacle_height)  why = "h>max";
        else if (w > params.max_obstacle_width)   why = "w>max";
        else if (vol > params.max_obstacle_volume) why = "v>max";
        else if (wmin > params.wall_min_width &&
                 w > 0.05 && h / w > params.wall_aspect_ratio) why = "wall";

        if (params.enable_shape_classification)
            classifyShape(b);
        const char shp = (b.shape_class == ShapeClass::BOARD) ? 'B' :
                         (b.shape_class == ShapeClass::BOX)   ? 'X' : '-';

        if (c_obb <= 6)
            std::cout << "[CL] r=" << std::fixed << std::setprecision(2) << b.range
                      << " h=" << h << " w=" << w << " wmin=" << wmin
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
//  فقط روی خروجی اعمال می‌شود؛ state داخلی ترک‌ها سالم می‌ماند.
// ============================================================
namespace {
constexpr double MOT_SCENE_VMIN  = 0.25;  // صحنه «در حال حرکت»: میانهٔ |v| ترک‌ها > این
constexpr double MOT_SELF_VMAX   = 0.20;  // |v| زیر این در حال حرکت = نصب‌شده روی ربات
constexpr double MOT_REAR_RVMIN  = 0.15;  // سرعت شعاعیِ مثبتِ بیشتر = پشت ربات
constexpr int    MOT_MIN_AGE     = 3;     // ترک‌های جوان‌تر (EMA نرسیده) فیلتر نمی‌شوند
}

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
        const double span = dt * static_cast<double>(tracks_[t].missed + 1);
        const double px = tracks_[t].box.center.x() + tracks_[t].velocity.x() * span;
        const double py = tracks_[t].box.center.y() + tracks_[t].velocity.y() * span;
        for (size_t b = 0; b < nb; ++b)
        {
            const double d_stale = std::hypot(
                boxes[b].center.x() - tracks_[t].box.center.x(),
                boxes[b].center.y() - tracks_[t].box.center.y());
            const double d_pred = std::hypot(boxes[b].center.x() - px,
                                             boxes[b].center.y() - py);
            const double d = std::min(d_stale, d_pred);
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
            new_vel[c.t] = tr.velocity * 0.7f + v * 0.3f;  // EMA هموارسازی
            has_vel[c.t] = 1;
        }
        tr.box    = boxes[c.b];
        tr.age++;
        tr.missed = 0;
    }

    for (size_t t = 0; t < nt; ++t)
        if (track_matched[t] && has_vel[t]) tracks_[t].velocity = new_vel[t];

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

    // ── فیلتر مبتنی بر حرکت (فقط خروجی؛ حذف از انتشار) ─────────────
    // برآورد حرکتِ صحنه: میانهٔ |v| ترک‌های تأییدشدهٔ فعال
    double scene_v = 0.0;
    {
        std::vector<double> sp;
        for (const auto& t : tracks_)
            if (t.age >= MOT_MIN_AGE && t.missed == 0)
                sp.push_back(t.velocity.norm());
        if (!sp.empty()) {
            std::nth_element(sp.begin(), sp.begin() + sp.size() / 2, sp.end());
            scene_v = sp[sp.size() / 2];
        }
    }

    int n_self = 0, n_rear = 0;
    if (scene_v > MOT_SCENE_VMIN) {
        std::vector<TrackedObstacle> kept;
        kept.reserve(tracks_.size());
        for (const auto& t : tracks_) {
            if (t.missed > 0) { kept.push_back(t); continue; }        // coasted نگه داشته شود
            if (t.age >= MOT_MIN_AGE && t.velocity.norm() < MOT_SELF_VMAX) {
                ++n_self; continue;                                      // self: نصب‌شده روی ربات
            }
            const double r = std::hypot(t.box.center.x(), t.box.center.y());
            if (t.age >= MOT_MIN_AGE && r > 1e-3) {
                const double rv = (t.box.center.x() * t.velocity.x() +
                                   t.box.center.y() * t.velocity.y()) / r;
                if (rv > MOT_REAR_RVMIN) { ++n_rear; continue; }         // rear: پشت ربات
            }
            kept.push_back(t);
        }
        tracks_.swap(kept);
    }

    std::cout << "[MOTION] scene_v=" << std::fixed << std::setprecision(2) << scene_v
              << " self=" << n_self << " rear=" << n_rear
              << " kept=" << tracks_.size() << std::endl;

    return tracks_;
}

void ObstacleDetector::resetTracks()
{
    tracks_.clear();
    next_id_ = 1;
}
