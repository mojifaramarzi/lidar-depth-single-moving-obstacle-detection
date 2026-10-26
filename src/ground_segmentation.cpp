#include "ground_segmentation.hpp"
#include <pcl/features/normal_3d_omp.h>   // نسخه چندنخی برای real-time
#include <iostream>
#include <numeric>
#include <algorithm>

// ╔══════════════════════════════════════════════════════════════╗
// ║               الگوریتم ۱: CSF + RANSAC                      ║
// ╚══════════════════════════════════════════════════════════════╝

GroundSegmentation::GroundSegmentation() {}

// ============================================================
//  تبدیل و فیلتر نقاط نامعتبر
// ============================================================
bool GroundSegmentation::convertAndFilter(
    const pcl::PointCloud<PointT>::Ptr& input_cloud,
    std::vector<PointT>&     valid_points,
    std::vector<csf::Point>& csf_points)
{
    if (input_cloud->empty()) return false;

    static bool mode_printed = false;
    if (!mode_printed) {
        std::cout << "[CSF] mode: " << (params.invert_z
                    ? "INVERTED mount (z-flip ON, ground at max z)"
                    : "UPRIGHT scene (z-flip OFF, ground at min z)") << std::endl;
        mode_printed = true;
    }

    for (const auto& p : input_cloud->points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;
        if (p.x == 0.0f && p.y == 0.0f && p.z == 0.0f)
            continue;

        valid_points.push_back(p);

        // ⚠️ فلیپ فقط برای نصب معکوس سنسور (csf.invert_z=true) —
        //    در صحنه راست‌گرد (زمین پایین) فلیپ باعث می‌شود CSF «سقف» را
        //    زمین بگیرد. داده فیوژن فعلی راست‌گرد است → invert_z=false
        csf::Point pt;
        pt.x =  p.x;
        pt.y =  p.y;
        pt.z =  params.invert_z ? -p.z : p.z;
        csf_points.push_back(pt);
    }
    return !csf_points.empty();
}

// ============================================================
//  اجرای CSF
// ============================================================
void GroundSegmentation::runCSF(
    const std::vector<PointT>&     valid_points,
    const std::vector<csf::Point>& csf_points,
    pcl::PointCloud<PointT>::Ptr&  ground_raw,
    pcl::PointCloud<PointT>::Ptr&  obstacle_csf)
{
    CSF csf;
    csf.params.cloth_resolution = params.cloth_resolution;
    csf.params.rigidness        = params.rigidness;
    csf.params.time_step        = params.time_step;
    csf.params.class_threshold  = params.class_threshold;
    csf.params.interations      = params.iterations;
    csf.setPointCloud(const_cast<std::vector<csf::Point>&>(csf_points));

    std::vector<int> ground_indices, obstacle_indices;
    csf.do_filtering(ground_indices, obstacle_indices);

    ground_raw->reserve(ground_indices.size());
    obstacle_csf->reserve(obstacle_indices.size());

    for (int idx : ground_indices)
        ground_raw->points.push_back(valid_points[idx]);
    for (int idx : obstacle_indices)
        obstacle_csf->points.push_back(valid_points[idx]);

    ground_raw->width    = ground_raw->points.size();
    ground_raw->height   = 1;
    obstacle_csf->width  = obstacle_csf->points.size();
    obstacle_csf->height = 1;
}

// ============================================================
//  فیلتر نرمال روی خروجی CSF
// ============================================================
void GroundSegmentation::applyNormalFilter(
    const pcl::PointCloud<PointT>::Ptr& ground_raw,
    pcl::PointCloud<PointT>::Ptr&       ground_cloud,
    pcl::PointCloud<PointT>::Ptr&       normal_obstacle)
{
    // نسخه چندنخی (OpenMP) — تا 8x سریع‌تر از نسخه تک‌نخی
    pcl::NormalEstimationOMP<PointT, pcl::Normal> ne;
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<PointT>::Ptr  tree(new pcl::search::KdTree<PointT>);

    ne.setNumberOfThreads(0);   // 0 = همه هسته‌های در دسترس
    ne.setInputCloud(ground_raw);
    ne.setSearchMethod(tree);
    ne.setKSearch(params.normal_k_search);
    ne.compute(*normals);

    ground_cloud->reserve(ground_raw->size());

    for (size_t i = 0; i < ground_raw->points.size(); i++)
    {
        float nz = std::fabs(normals->points[i].normal_z);
        if (nz > params.normal_z_threshold)
            ground_cloud->points.push_back(ground_raw->points[i]);
        else
            normal_obstacle->points.push_back(ground_raw->points[i]);
    }

    std::cout << "[CSF] CSF ground: " << ground_raw->size()
              << " | after normal: " << ground_cloud->size()
              << " | normal_obstacle: " << normal_obstacle->size() << std::endl;
}

// ============================================================
//  Voxel Downsample
// ============================================================
pcl::PointCloud<PointT>::Ptr GroundSegmentation::voxelDownsample(
    const pcl::PointCloud<PointT>::Ptr& input)
{
    pcl::PointCloud<PointT>::Ptr output(new pcl::PointCloud<PointT>);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(input);
    voxel.setLeafSize(params.voxel_leaf_x, params.voxel_leaf_y, params.voxel_leaf_z);
    voxel.filter(*output);
    return output;
}

// ============================================================
//  PassThrough روی محور z
// ============================================================
void GroundSegmentation::applyPassThrough(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       filtered,
    pcl::PointCloud<PointT>::Ptr&       rejected)
{
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(input);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(params.passthrough_min_z, params.passthrough_max_z);

    pass.setNegative(false);
    pass.filter(*filtered);

    pass.setNegative(true);
    pass.filter(*rejected);

    std::cout << "[CSF] after voxel: " << input->size()
              << " | after passthrough: " << filtered->size()
              << " | passthrough_rejected: " << rejected->size() << std::endl;
}

// ============================================================
//  Radius Outlier Removal
// ============================================================
void GroundSegmentation::applyRadiusOutlierRemoval(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       clean,
    pcl::PointCloud<PointT>::Ptr&       rejected)
{
    pcl::RadiusOutlierRemoval<PointT> outrem;
    outrem.setInputCloud(input);
    outrem.setRadiusSearch(params.radius_search);
    outrem.setMinNeighborsInRadius(params.min_neighbors);

    outrem.setNegative(false);
    outrem.filter(*clean);

    outrem.setNegative(true);
    outrem.filter(*rejected);

    std::cout << "[CSF] after outlier removal: " << clean->size()
              << " | outlier_rejected: " << rejected->size() << std::endl;
}

// ============================================================
//  RANSAC صفحه زمین
// ============================================================
void GroundSegmentation::runRANSAC(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       ground_out,
    pcl::PointCloud<PointT>::Ptr&       obstacle_out,
    std::array<float,4>*                plane_coeffs)
{
    pcl::SACSegmentation<PointT>  seg;
    pcl::PointIndices::Ptr        inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr   coef(new pcl::ModelCoefficients);

    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(params.ransac_max_iterations);
    seg.setDistanceThreshold(params.ransac_distance_threshold);
    seg.setAxis(Eigen::Vector3f(0, 0, 1));
    seg.setEpsAngle(params.ransac_eps_angle_deg * M_PI / 180.0);
    seg.setInputCloud(input);
    seg.segment(*inliers, *coef);

    std::cout << "[CSF] RANSAC inliers: " << inliers->indices.size()
              << " / " << input->size() << std::endl;

    if (inliers->indices.empty() || coef->values.size() < 4)
    {
        std::cout << "[CSF][WARN] RANSAC failed — all input → obstacle" << std::endl;
        *obstacle_out = *input;
        return;
    }

    float a    = coef->values[0];
    float b    = coef->values[1];
    float c    = coef->values[2];
    float d    = coef->values[3];
    float norm = std::sqrt(a*a + b*b + c*c);

    if (norm < 1e-6f)
    {
        std::cout << "[CSF][WARN] RANSAC plane normal is zero" << std::endl;
        *obstacle_out = *input;
        return;
    }

    std::cout << "[CSF] RANSAC plane: [" << a << " " << b << " " << c << " " << d << "]" << std::endl;
    if (plane_coeffs)
    {
        (*plane_coeffs)[0] = a/norm; (*plane_coeffs)[1] = b/norm;
        (*plane_coeffs)[2] = c/norm; (*plane_coeffs)[3] = d/norm;
    }

    ground_out->reserve(input->size());
    obstacle_out->reserve(input->size());

    for (const auto& p : input->points)
    {
        float dist = std::fabs(a*p.x + b*p.y + c*p.z + d) / norm;
        if (dist < params.ransac_inlier_threshold)
            ground_out->points.push_back(p);
        else
            obstacle_out->points.push_back(p);
    }

    std::cout << "[CSF] RANSAC → ground: " << ground_out->size()
              << " | obstacle: " << obstacle_out->size() << std::endl;
}

// ============================================================
//  ادغام نتایج نهایی
// ============================================================
void GroundSegmentation::mergeClouds(
    pcl::PointCloud<PointT>::Ptr&       ground_final,
    pcl::PointCloud<PointT>::Ptr&       obstacle_final,
    const pcl::PointCloud<PointT>::Ptr& ground_in_obstacle,
    const pcl::PointCloud<PointT>::Ptr& passthrough_rejected,
    const pcl::PointCloud<PointT>::Ptr& outlier_rejected,
    const pcl::PointCloud<PointT>::Ptr& obstacle_csf,
    const pcl::PointCloud<PointT>::Ptr& normal_obstacle,
    const pcl::PointCloud<PointT>::Ptr& ransac2_obstacle)
{
    *ground_final   += *ground_in_obstacle;

    *obstacle_final += *obstacle_csf;
    *obstacle_final += *normal_obstacle;
    *obstacle_final += *passthrough_rejected;
    *obstacle_final += *outlier_rejected;
    *obstacle_final += *ransac2_obstacle;

    std::cout << "[CSF] final ground: " << ground_final->size()
              << " | final obstacle: " << obstacle_final->size() << std::endl;
}

// ============================================================
//  پردازش کامل CSF
// ============================================================
void GroundSegmentation::process(
    const pcl::PointCloud<PointT>::Ptr& input_cloud,
    SegmentationOutput& csf_output,
    SegmentationOutput& ransac1_output,
    SegmentationOutput& ransac2_output,
    SegmentationOutput& final_output)
{
    // ── reset ─────────────────────────────────────────────────────────────
    valid_points_.clear();
    csf_points_.clear();
    ground_raw_->clear();
    obstacle_csf_->clear();
    ground_cloud_->clear();
    normal_obstacle_->clear();
    cloud_filtered_->clear();
    passthrough_rejected_->clear();
    cloud_clean_->clear();
    outlier_rejected_->clear();
    ground_in_obstacle_->clear();

    // ── فیلتر اولیه ───────────────────────────────────────────────────────
    if (!convertAndFilter(input_cloud, valid_points_, csf_points_)) {
        std::cout << "[CSF][WARN] No valid points after filtering" << std::endl;
        return;
    }

    // ── مرحله ۱: CSF ──────────────────────────────────────────────────────
    if (params.enable_csf) {
        runCSF(valid_points_, csf_points_, ground_raw_, obstacle_csf_);
    } else {
        for (const auto& p : valid_points_) ground_raw_->points.push_back(p);
        std::cout << "[CSF] CSF disabled — bypass" << std::endl;
    }
    *csf_output.ground   = *ground_raw_;
    *csf_output.obstacle = *obstacle_csf_;

    if (ground_raw_->empty()) {
        std::cout << "[CSF][WARN] ground_raw is empty after CSF" << std::endl;
        *final_output.obstacle = *obstacle_csf_;
        return;
    }

    // ── مرحله ۲: Normal filter ────────────────────────────────────────────
    applyNormalFilter(ground_raw_, ground_cloud_, normal_obstacle_);

    if (ground_cloud_->empty()) {
        std::cout << "[CSF][WARN] ground_cloud is empty after normal filter" << std::endl;
        *obstacle_csf_ += *normal_obstacle_;
        *final_output.obstacle = *obstacle_csf_;
        return;
    }

    // ── مرحله ۳: Voxel Downsample ─────────────────────────────────────────
    pcl::PointCloud<PointT>::Ptr cloud_ds(new pcl::PointCloud<PointT>);
    if (params.enable_voxel) {
        cloud_ds = voxelDownsample(ground_cloud_);
        std::cout << "[CSF] Voxel: " << ground_cloud_->size() << " → " << cloud_ds->size() << std::endl;
    } else {
        *cloud_ds = *ground_cloud_;
        std::cout << "[CSF] Voxel disabled — bypass" << std::endl;
    }

    // ── مرحله ۴: PassThrough ──────────────────────────────────────────────
    if (params.enable_passthrough) {
        applyPassThrough(cloud_ds, cloud_filtered_, passthrough_rejected_);
        if (cloud_filtered_->empty()) {
            std::cout << "[CSF][WARN] passthrough removed all points, bypassing" << std::endl;
            *cloud_filtered_ = *cloud_ds;
            passthrough_rejected_->clear();
        }
    } else {
        *cloud_filtered_ = *cloud_ds;
        std::cout << "[CSF] PassThrough disabled — bypass" << std::endl;
    }

    // ── مرحله ۵: Radius Outlier Removal ───────────────────────────────────
    if (params.enable_outlier) {
        applyRadiusOutlierRemoval(cloud_filtered_, cloud_clean_, outlier_rejected_);
        if (cloud_clean_->empty()) {
            std::cout << "[CSF][WARN] outlier removal removed all points, bypassing" << std::endl;
            *cloud_clean_ = *cloud_filtered_;
            outlier_rejected_->clear();
        }
    } else {
        *cloud_clean_ = *cloud_filtered_;
        std::cout << "[CSF] Outlier removal disabled — bypass" << std::endl;
    }

    // ── مرحله ۶: RANSAC اول ───────────────────────────────────────────────
    if (params.enable_ransac1) {
        std::array<float,4> floor_plane{0.f, 0.f, 1.f, 0.f};
        runRANSAC(cloud_clean_, final_output.ground, ransac1_output.obstacle, &floor_plane);
        // صفحهٔ RANSAC1 = کفِ باقی‌مانده → مرجع low-band recovery
        last_floor_plane_ = floor_plane;
        has_floor_plane_  = true;
        *ransac1_output.ground = *final_output.ground;
    } else {
        *final_output.ground   = *cloud_clean_;
        *ransac1_output.ground = *cloud_clean_;
        std::cout << "[CSF] RANSAC1 disabled — bypass" << std::endl;
    }

    // ── مرحله ۷: RANSAC دوم ───────────────────────────────────────────────
    if (params.enable_ransac2 && !ransac1_output.obstacle->empty()) {
        runRANSAC(ransac1_output.obstacle, ground_in_obstacle_, ransac2_output.obstacle);
        *ransac2_output.ground = *ground_in_obstacle_;
    } else {
        if (!params.enable_ransac2)
            std::cout << "[CSF] RANSAC2 disabled — bypass" << std::endl;
        else if (ransac1_output.obstacle->empty())
            std::cout << "[CSF][WARN] RANSAC1 obstacle is empty, skipping RANSAC2" << std::endl;
        *ransac2_output.obstacle = *ransac1_output.obstacle;
    }

    // ── مرحله ۸: ادغام نهایی ──────────────────────────────────────────────
    mergeClouds(final_output.ground, final_output.obstacle,
                ground_in_obstacle_, passthrough_rejected_, outlier_rejected_,
                obstacle_csf_, normal_obstacle_,
                ransac2_output.obstacle);

    // ── low-band recovery: بازیابی اجسام کوتاه (همگام با static leo) ────
    if (params.low_band_min > 0.0 && has_floor_plane_ &&
        !final_output.ground->empty())
    {
        const float a = last_floor_plane_[0], b = last_floor_plane_[1],
                    c = last_floor_plane_[2], d = last_floor_plane_[3];
        const float lo = static_cast<float>(params.low_band_min);
        const float hi = static_cast<float>(params.class_threshold);

        pcl::PointCloud<PointT>::Ptr recovered(new pcl::PointCloud<PointT>);
        pcl::PointCloud<PointT>::Ptr still_ground(new pcl::PointCloud<PointT>);
        recovered->reserve(final_output.ground->size()/20 + 16);
        still_ground->reserve(final_output.ground->size());

        for (const auto& p : final_output.ground->points) {
            const float dist = a*p.x + b*p.y + c*p.z + d;   // صفحه نرمال‌شده
            if (dist >= lo && dist < hi) recovered->points.push_back(p);
            else                         still_ground->points.push_back(p);
        }
        recovered->width = static_cast<uint32_t>(recovered->points.size());
        recovered->height = 1;
        still_ground->width = static_cast<uint32_t>(still_ground->points.size());
        still_ground->height = 1;

        *final_output.ground = *still_ground;
        *final_output.obstacle += *recovered;

        std::cout << "[CSF] low-band recovery [" << lo << ", " << hi
                  << ") m: +" << recovered->size() << " pts -> obstacle" << std::endl;
    }
}


// ╔══════════════════════════════════════════════════════════════╗
// ║               الگوریتم ۲: GEM                               ║
// ╚══════════════════════════════════════════════════════════════╝

GEMSegmentation::GEMSegmentation() {}

// ============================================================
//  فیلتر نقاط نامعتبر
// ============================================================
bool GEMSegmentation::convertAndFilter(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr& output)
{
    if (input->empty()) return false;

    output->reserve(input->size());
    for (const auto& p : input->points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;
        if (p.x == 0.0f && p.y == 0.0f && p.z == 0.0f)
            continue;
        output->points.push_back(p);
    }
    output->width  = output->points.size();
    output->height = 1;
    return !output->empty();
}

// ============================================================
//  تبدیل x,y به کلید شبکه
// ============================================================
GridKey GEMSegmentation::toGridKey(float x, float y) const
{
    return {
        static_cast<int>(std::floor(x / params.cell_size)),
        static_cast<int>(std::floor(y / params.cell_size))
    };
}

// ============================================================
//  ساخت نقشه ارتفاعی
//
//  BUGFIX: محدوده ارتفاعی hardcoded ±0.5m حذف شد.
//  اکنون محدوده وسیع‌تر (±2.0m) استفاده می‌شود تا نقاط زمین
//  در ارتفاعات مختلف (شیب، پستی/بلندی) هم پوشش داده شوند.
// ============================================================
ElevationMap GEMSegmentation::buildElevationMap(
    const pcl::PointCloud<PointT>::Ptr& cloud)
{
    static bool gem_mode_printed = false;
    if (!gem_mode_printed) {
        std::cout << "[GEM] mode: " << (params.invert_z
                    ? "INVERTED mount (elevation = max_z)"
                    : "UPRIGHT scene (elevation = min_z)") << std::endl;
        gem_mode_printed = true;
    }

    // محدوده ارتفاعی وسیع‌تر — قبلاً lidar_height ± 0.5m بود
    const float max_ground_z = params.lidar_height + 2.0f;
    const float min_ground_z = params.lidar_height - 2.0f;

    ElevationMap em;
    em.reserve(cloud->size() / 4);

    for (const auto& p : cloud->points)
    {
        if (p.z < min_ground_z || p.z > max_ground_z) continue;

        GridKey key = toGridKey(p.x, p.y);
        auto& cell  = em[key];
        cell.max_z  = std::max(cell.max_z, p.z);
        cell.min_z  = std::min(cell.min_z, p.z);
        cell.sum_z += p.z;
        cell.count++;
    }

    for (auto& [key, cell] : em)
    {
        if (cell.count < params.min_cell_points) continue;
        if ((cell.max_z - cell.min_z) > params.th_height_diff) continue;

        // نصب معکوس (invert_z=true): نزدیک‌ترین نقطه به سنسور (max_z) = زمین
        // صحنه راست‌گرد (invert_z=false): پایین‌ترین نقطه سلول (min_z) = زمین
        cell.elevation = params.invert_z ? cell.max_z : cell.min_z;
        cell.valid     = true;
    }

    std::cout << "[GEM] تعداد سلول معتبر: "
              << std::count_if(em.begin(), em.end(),
                               [](const auto& e){ return e.second.valid; })
              << std::endl;

    return em;
}

// ============================================================
//  صاف‌سازی نقشه ارتفاعی
//
//  BUGFIX: اکنون سلول‌های invalid که همسایه valid دارند هم
//  صاف‌سازی می‌شوند تا حفره‌های مربعی پر شوند.
// ============================================================
void GEMSegmentation::smoothElevationMap(ElevationMap& em)
{
    std::unordered_map<GridKey, float, GridKeyHash> original;
    for (const auto& [k, c] : em)
        if (c.valid)
            original[k] = c.elevation;

    const int R = params.smooth_radius;

    // مرحله ۱: صاف‌سازی سلول‌های valid
    for (auto& [key, cell] : em)
    {
        if (!cell.valid) continue;

        float sum   = 0.0f;
        int   count = 0;

        for (int di = -R; di <= R; ++di)
        for (int dj = -R; dj <= R; ++dj)
        {
            auto it = original.find({key.ix + di, key.iy + dj});
            if (it != original.end()) { sum += it->second; count++; }
        }

        if (count > 0)
            cell.elevation = sum / static_cast<float>(count);
    }

    // مرحله ۲: پر کردن سلول‌های invalid از همسایگان valid
    for (auto& [key, cell] : em)
    {
        if (cell.valid) continue;  // فقط invalid‌ها

        float sum   = 0.0f;
        int   count = 0;

        for (int di = -R; di <= R; ++di)
        for (int dj = -R; dj <= R; ++dj)
        {
            auto it = original.find({key.ix + di, key.iy + dj});
            if (it != original.end()) { sum += it->second; count++; }
        }

        if (count > 0) {
            cell.elevation = sum / static_cast<float>(count);
            cell.valid     = true;  // BUGFIX: سلول invalid از همسایه پر می‌شود
        }
    }
}

// ============================================================
//  جستجوی ارتفاع با interpolation همسایگان
//
//  اگر سلول مستقیم valid نبود، از همسایگان در شعاع search_r
//  برای تخمین ارتفاع زمین استفاده می‌شود.
// ============================================================
static float getElevationInterpolated(
    const ElevationMap& em,
    const GridKey& key,
    int search_r)
{
    auto it = em.find(key);
    if (it != em.end() && it->second.valid)
        return it->second.elevation;

    float sum   = 0.0f;
    int   count = 0;

    for (int di = -search_r; di <= search_r; ++di)
    for (int dj = -search_r; dj <= search_r; ++dj)
    {
        if (di == 0 && dj == 0) continue;
        auto nit = em.find({key.ix + di, key.iy + dj});
        if (nit != em.end() && nit->second.valid) {
            sum += nit->second.elevation;
            count++;
        }
    }

    if (count > 0) return sum / static_cast<float>(count);
    return std::numeric_limits<float>::quiet_NaN();
}

// ============================================================
//  دسته‌بندی نقاط با نقشه ارتفاعی
//
//  BUGFIX: نقاطی که سلول valid ندارند دیگر خودکار obstacle
//  محسوب نمی‌شوند. ابتدا از همسایگان interpolation زده می‌شود.
//  فقط اگر هیچ داده‌ای در شعاع معقول نباشد، obstacle محسوب می‌شوند.
// ============================================================
void GEMSegmentation::runGEM(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       ground_out,
    pcl::PointCloud<PointT>::Ptr&       obstacle_out)
{
    if (input->empty()) {
        std::cout << "[GEM][WARN] ورودی خالی است" << std::endl;
        return;
    }

    ElevationMap em = buildElevationMap(input);
    smoothElevationMap(em);

    ground_out->reserve(input->size());
    obstacle_out->reserve(input->size());
    size_t no_cell_count = 0;
    size_t interp_count  = 0;

    // شعاع جستجو برای interpolation: ۳ برابر شعاع صاف‌سازی
    const int interp_radius = std::max(2, params.smooth_radius * 3);

    // ابرِ موقتِ باندِ پایین (اجسام کوتاهِ روی کف)
    pcl::PointCloud<PointT>::Ptr low_band_out(new pcl::PointCloud<PointT>);

    for (const auto& p : input->points)
    {
        GridKey key = toGridKey(p.x, p.y);
        float elevation = getElevationInterpolated(em, key, interp_radius);

        if (std::isnan(elevation)) {
            // هیچ داده زمینی در شعاع معقول نیست → obstacle
            obstacle_out->points.push_back(p);
            no_cell_count++;
            continue;
        }

        // BUGFIX: em.at(key) وقتی سلول در نقشه نیست out_of_range پرتاب می‌کرد
        // و کل نود را می‌کشت — تشخیص interpolation فقط با find ایمن انجام می‌شود
        auto cell_it = em.find(key);
        if (cell_it == em.end() || !cell_it->second.valid)
            interp_count++;

        float dist = std::fabs(p.z - elevation);
        if (params.low_band_min > 0.0f &&
            dist >= params.low_band_min && dist < params.th_ground)
            low_band_out->points.push_back(p);   // جسم کوتاه روی کف
        else if (dist < params.th_ground)
            ground_out->points.push_back(p);
        else
            obstacle_out->points.push_back(p);
    }

    // low-band recovery (همگام با CSF): باند [low_band_min, th_ground) → obstacle
    if (!low_band_out->empty()) {
        *obstacle_out += *low_band_out;
        std::cout << "[GEM] low-band recovery [" << params.low_band_min << ", "
                  << params.th_ground << ") m: +" << low_band_out->size()
                  << " pts -> obstacle" << std::endl;
    }

    std::cout << "[GEM] زمین: " << ground_out->size()
              << " | مانع: "    << obstacle_out->size()
              << " (بدون داده: " << no_cell_count
              << " | interpolation: " << interp_count << ")" << std::endl;
}

// ============================================================
//  Normal filter
// ============================================================
void GEMSegmentation::applyNormalFilter(
    const pcl::PointCloud<PointT>::Ptr& ground_raw,
    pcl::PointCloud<PointT>::Ptr&       ground_cloud,
    pcl::PointCloud<PointT>::Ptr&       normal_obstacle)
{
    // نسخه چندنخی (OpenMP) — تا 8x سریع‌تر از نسخه تک‌نخی
    pcl::NormalEstimationOMP<PointT, pcl::Normal> ne;
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<PointT>::Ptr  tree(new pcl::search::KdTree<PointT>);

    ne.setNumberOfThreads(0);   // 0 = همه هسته‌های در دسترس
    ne.setInputCloud(ground_raw);
    ne.setSearchMethod(tree);
    ne.setKSearch(params.normal_k_search);
    ne.compute(*normals);

    ground_cloud->reserve(ground_raw->size());

    for (size_t i = 0; i < ground_raw->points.size(); i++)
    {
        float nz = std::fabs(normals->points[i].normal_z);
        if (nz > params.normal_z_threshold)
            ground_cloud->points.push_back(ground_raw->points[i]);
        else
            normal_obstacle->points.push_back(ground_raw->points[i]);
    }

    std::cout << "[GEM] GEM ground: " << ground_raw->size()
              << " | after normal: "  << ground_cloud->size()
              << " | normal_obstacle: " << normal_obstacle->size() << std::endl;
}

// ============================================================
//  Voxel Downsample
// ============================================================
pcl::PointCloud<PointT>::Ptr GEMSegmentation::voxelDownsample(
    const pcl::PointCloud<PointT>::Ptr& input)
{
    pcl::PointCloud<PointT>::Ptr output(new pcl::PointCloud<PointT>);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(input);
    voxel.setLeafSize(params.voxel_leaf_x, params.voxel_leaf_y, params.voxel_leaf_z);
    voxel.filter(*output);
    return output;
}

// ============================================================
//  PassThrough
// ============================================================
void GEMSegmentation::applyPassThrough(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       filtered,
    pcl::PointCloud<PointT>::Ptr&       rejected)
{
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(input);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(params.passthrough_min_z, params.passthrough_max_z);

    pass.setNegative(false);
    pass.filter(*filtered);

    pass.setNegative(true);
    pass.filter(*rejected);

    std::cout << "[GEM] after voxel: " << input->size()
              << " | after passthrough [" << params.passthrough_min_z
              << "," << params.passthrough_max_z << "]: " << filtered->size()
              << " | rejected: " << rejected->size() << std::endl;
}

// ============================================================
//  Radius Outlier Removal
// ============================================================
void GEMSegmentation::applyRadiusOutlierRemoval(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       clean,
    pcl::PointCloud<PointT>::Ptr&       rejected)
{
    pcl::RadiusOutlierRemoval<PointT> outrem;
    outrem.setInputCloud(input);
    outrem.setRadiusSearch(params.radius_search);
    outrem.setMinNeighborsInRadius(params.min_neighbors);

    outrem.setNegative(false);
    outrem.filter(*clean);

    outrem.setNegative(true);
    outrem.filter(*rejected);

    std::cout << "[GEM] after outlier removal: " << clean->size()
              << " | outlier_rejected: " << rejected->size() << std::endl;
}

// ============================================================
//  پردازش کامل GEM
// ============================================================
void GEMSegmentation::process(
    const pcl::PointCloud<PointT>::Ptr& input_cloud,
    SegmentationOutput& gem_output,
    SegmentationOutput& final_output)
{
    // ── فیلتر اولیه ───────────────────────────────────────────────────────
    pcl::PointCloud<PointT>::Ptr full_cloud(new pcl::PointCloud<PointT>);
    if (!convertAndFilter(input_cloud, full_cloud)) {
        std::cout << "[GEM][WARN] No valid points after filtering" << std::endl;
        return;
    }

    // ── مرحله ۱: GEM ──────────────────────────────────────────────────────
    runGEM(full_cloud, gem_output.ground, gem_output.obstacle);

    pcl::PointCloud<PointT>::Ptr obstacle_final(new pcl::PointCloud<PointT>);
    *obstacle_final += *gem_output.obstacle;

    if (gem_output.ground->empty()) {
        std::cout << "[GEM][WARN] ground_gem is empty" << std::endl;
        *final_output.obstacle = *obstacle_final;
        return;
    }

    // ── مرحله ۲: Normal filter ────────────────────────────────────────────
    pcl::PointCloud<PointT>::Ptr ground_normal  (new pcl::PointCloud<PointT>);
    pcl::PointCloud<PointT>::Ptr normal_obstacle(new pcl::PointCloud<PointT>);
    applyNormalFilter(gem_output.ground, ground_normal, normal_obstacle);
    if (!normal_obstacle->empty()) {
        *obstacle_final += *normal_obstacle;
    }

    if (ground_normal->empty()) {
        std::cout << "[GEM][WARN] ground_normal is empty after normal filter" << std::endl;
        *final_output.obstacle = *obstacle_final;
        return;
    }

    // ── مرحله ۳: Voxel Downsample ─────────────────────────────────────────
    pcl::PointCloud<PointT>::Ptr cloud_ds = voxelDownsample(ground_normal);
    std::cout << "[GEM] Voxel: " << ground_normal->size() << " → " << cloud_ds->size() << std::endl;

    // ── مرحله ۴: PassThrough ──────────────────────────────────────────────
    pcl::PointCloud<PointT>::Ptr cloud_filtered      (new pcl::PointCloud<PointT>);
    pcl::PointCloud<PointT>::Ptr passthrough_rejected(new pcl::PointCloud<PointT>);
    applyPassThrough(cloud_ds, cloud_filtered, passthrough_rejected);

    if (cloud_filtered->empty()) {
        std::cout << "[GEM][WARN] passthrough removed all points, bypassing" << std::endl;
        *cloud_filtered = *cloud_ds;
        passthrough_rejected->clear();
    } else if (!passthrough_rejected->empty()) {
        *obstacle_final += *passthrough_rejected;
    }

    // ── مرحله ۵: Radius Outlier Removal ───────────────────────────────────
    pcl::PointCloud<PointT>::Ptr cloud_clean     (new pcl::PointCloud<PointT>);
    pcl::PointCloud<PointT>::Ptr outlier_rejected(new pcl::PointCloud<PointT>);
    applyRadiusOutlierRemoval(cloud_filtered, cloud_clean, outlier_rejected);

    if (cloud_clean->empty()) {
        std::cout << "[GEM][WARN] outlier removal removed all points, bypassing" << std::endl;
        *cloud_clean = *cloud_filtered;
        outlier_rejected->clear();
    } else if (!outlier_rejected->empty()) {
        *obstacle_final += *outlier_rejected;
    }

    // ── خروجی نهایی ───────────────────────────────────────────────────────
    *final_output.ground   = *cloud_clean;
    *final_output.obstacle = *obstacle_final;

    std::cout << "[GEM] final ground: " << final_output.ground->size()
              << " | final obstacle: "  << final_output.obstacle->size() << std::endl;
}


// ╔══════════════════════════════════════════════════════════════╗
// ║               الگوریتم ۳: GPF                               ║
// ║  Ground Plane Fitting — برازش تکراری صفحه زمین با SVD        ║
// ╚══════════════════════════════════════════════════════════════╝

GPFSegmentation::GPFSegmentation() {}

// ============================================================
//  فیلتر نقاط نامعتبر
// ============================================================
bool GPFSegmentation::convertAndFilter(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr& output)
{
    if (input->empty()) return false;

    output->reserve(input->size());
    for (const auto& p : input->points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;
        if (p.x == 0.0f && p.y == 0.0f && p.z == 0.0f)
            continue;
        output->points.push_back(p);
    }
    output->width  = output->points.size();
    output->height = 1;
    return !output->empty();
}

// ============================================================
//  GPF — Ground Plane Fitting (نسخه نصب معکوس)
// ============================================================
void GPFSegmentation::runGPF(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       ground_out,
    pcl::PointCloud<PointT>::Ptr&       obstacle_out)
{
    if (input->empty()) {
        std::cout << "[GPF][WARN] ورودی خالی است" << std::endl;
        return;
    }

    static bool gpf_mode_printed = false;
    if (!gpf_mode_printed) {
        std::cout << "[GPF] mode: " << (params.invert_z
                    ? "INVERTED mount (seeds from highest z)"
                    : "UPRIGHT scene (seeds from lowest z)") << std::endl;
        gpf_mode_printed = true;
    }

    // ── LPR مقاوم با هیستوگرام z دور ارتفاع مورد انتظار کف ─────────────
    // ground_z_hint = ارتفاع کفِ رانش در فریم پردازش (base_link) — فرض
    // استاندارد GPF: ارتفاع نصب سنسور معلوم است. در صحنه فیوژن، سطحِ
    // چگالِ پایین‌تر از کفِ رانش وجود دارد (کفِ سالن در z≈-6 زیر سکوی
    // تست) که روشِ «پایین‌ترین باندِ چگال» آن را به‌جای کفِ رانش برمی‌داشت
    // و صفحه روی آن فیت می‌شد (LPR ≈ -6 / -11 در لاگ قبلی).
    const float kBinW     = 0.02f;   // [m] پهنای بازهٔ هیستوگرام
    const float kHalfBand = 0.60f;   // [m] نیم‌باند جستجو دور hint
    const int   kBins     = static_cast<int>(2.0f * kHalfBand / kBinW);

    std::vector<int> hist(kBins, 0);
    for (const auto& p : input->points)
    {
        const float rel = p.z - (params.ground_z_hint - kHalfBand);
        if (rel < 0.0f || rel >= 2.0f * kHalfBand) continue;
        hist[static_cast<int>(rel / kBinW)]++;
    }

    int best_bin   = 0;
    int best_count = 0;
    for (int b = 0; b < kBins; ++b)
        if (hist[b] > best_count) { best_count = hist[b]; best_bin = b; }

    float lpr_z;
    if (best_count > 0)
    {
        lpr_z = params.ground_z_hint - kHalfBand + (best_bin + 0.5f) * kBinW;
    }
    else
    {
        // fallback: اگر hint خیلی اشتباه باشد، باند یک‌متریِ لبهٔ صحنه
        float edge = params.invert_z
            ? -std::numeric_limits<float>::infinity()
            :  std::numeric_limits<float>::infinity();
        for (const auto& p : input->points)
            if (params.invert_z ? (p.z > edge) : (p.z < edge)) edge = p.z;

        std::fill(hist.begin(), hist.end(), 0);
        for (const auto& p : input->points)
        {
            const float rel = params.invert_z ? (edge - p.z) : (p.z - edge);
            if (rel < 0.0f || rel >= 1.0f) continue;
            hist[static_cast<int>(rel / kBinW)]++;
        }
        best_bin = 0; best_count = 0;
        for (int b = 0; b < kBins; ++b)
            if (hist[b] > best_count) { best_count = hist[b]; best_bin = b; }
        lpr_z = params.invert_z
            ? (edge - (best_bin + 0.5f) * kBinW)
            : (edge + (best_bin + 0.5f) * kBinW);
    }

    std::cout << "[GPF] LPR height: " << lpr_z << " m" << std::endl;

    pcl::PointCloud<PointT>::Ptr seeds(new pcl::PointCloud<PointT>);
    for (const auto& p : input->points)
    {
        // باند دوطرفه: نویز زیر کف (یا بالای سقف در نصب معکوس) وارد
        // کوواریانسِ فیت صفحه نمی‌شود
        const bool in_seed_band =
            params.invert_z
                ? (p.z > lpr_z - params.th_seeds && p.z < lpr_z + 0.25f)
                : (p.z < lpr_z + params.th_seeds && p.z > lpr_z - 0.25f);
        if (in_seed_band)
            seeds->points.push_back(p);
    }

    if (seeds->empty()) {
        std::cout << "[GPF][WARN] نقطه seed یافت نشد — همه به obstacle رفتند" << std::endl;
        *obstacle_out = *input;
        return;
    }

    Eigen::Vector3f normal = -Eigen::Vector3f::UnitZ();
    float           d      = 0.0f;

    for (int iter = 0; iter < params.num_iter; ++iter)
    {
        Eigen::Vector3f mean = Eigen::Vector3f::Zero();
        for (const auto& p : seeds->points)
            mean += Eigen::Vector3f(p.x, p.y, p.z);
        mean /= static_cast<float>(seeds->size());

        Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
        for (const auto& p : seeds->points)
        {
            Eigen::Vector3f v(p.x - mean.x(), p.y - mean.y(), p.z - mean.z());
            cov += v * v.transpose();
        }
        cov /= static_cast<float>(seeds->size());

        Eigen::JacobiSVD<Eigen::Matrix3f> svd(cov, Eigen::ComputeFullV);
        normal = svd.matrixV().col(2);
        d      = -normal.dot(mean);

        if (normal.z() > 0.0f) { normal = -normal; d = -d; }

        seeds->clear();
        for (const auto& p : input->points)
        {
            float dist = std::fabs(normal.dot(Eigen::Vector3f(p.x, p.y, p.z)) + d);
            if (dist < params.th_dist)
                seeds->points.push_back(p);
        }

        if (seeds->empty()) {
            std::cout << "[GPF][WARN] seed در تکرار " << iter << " خالی شد" << std::endl;
            break;
        }
    }

    std::cout << "[GPF] نرمال صفحه: ["
              << normal.x() << " " << normal.y() << " " << normal.z()
              << "]  d=" << d << std::endl;

    ground_out->reserve(input->size());
    obstacle_out->reserve(input->size());

    pcl::PointCloud<PointT>::Ptr low_band_out(new pcl::PointCloud<PointT>);
    for (const auto& p : input->points)
    {
        float dist = std::fabs(normal.dot(Eigen::Vector3f(p.x, p.y, p.z)) + d);
        if (params.low_band_min > 0.0f &&
            dist >= params.low_band_min && dist < params.th_dist)
            low_band_out->points.push_back(p);   // جسم کوتاه روی کف
        else if (dist < params.th_dist)
            ground_out->points.push_back(p);
        else
            obstacle_out->points.push_back(p);
    }

    // low-band recovery (همگام با CSF): باند [low_band_min, th_dist) → obstacle
    if (!low_band_out->empty()) {
        *obstacle_out += *low_band_out;
        std::cout << "[GPF] low-band recovery [" << params.low_band_min << ", "
                  << params.th_dist << ") m: +" << low_band_out->size()
                  << " pts -> obstacle" << std::endl;
    }

    ground_out->width    = ground_out->points.size();
    ground_out->height   = 1;
    obstacle_out->width  = obstacle_out->points.size();
    obstacle_out->height = 1;

    std::cout << "[GPF] زمین: " << ground_out->size()
              << " | مانع: "    << obstacle_out->size() << std::endl;
}

// ============================================================
//  Normal filter
// ============================================================
void GPFSegmentation::applyNormalFilter(
    const pcl::PointCloud<PointT>::Ptr& ground_raw,
    pcl::PointCloud<PointT>::Ptr&       ground_cloud,
    pcl::PointCloud<PointT>::Ptr&       normal_obstacle)
{
    // نسخه چندنخی (OpenMP) — تا 8x سریع‌تر از نسخه تک‌نخی
    pcl::NormalEstimationOMP<PointT, pcl::Normal> ne;
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<PointT>::Ptr  tree(new pcl::search::KdTree<PointT>);

    ne.setNumberOfThreads(0);   // 0 = همه هسته‌های در دسترس
    ne.setInputCloud(ground_raw);
    ne.setSearchMethod(tree);
    ne.setKSearch(params.normal_k_search);
    ne.compute(*normals);

    ground_cloud->reserve(ground_raw->size());

    for (size_t i = 0; i < ground_raw->points.size(); i++)
    {
        float nz = std::fabs(normals->points[i].normal_z);
        if (nz > params.normal_z_threshold)
            ground_cloud->points.push_back(ground_raw->points[i]);
        else
            normal_obstacle->points.push_back(ground_raw->points[i]);
    }

    std::cout << "[GPF] GPF ground: " << ground_raw->size()
              << " | after normal: "  << ground_cloud->size()
              << " | normal_obstacle: " << normal_obstacle->size() << std::endl;
}

// ============================================================
//  Voxel Downsample
// ============================================================
pcl::PointCloud<PointT>::Ptr GPFSegmentation::voxelDownsample(
    const pcl::PointCloud<PointT>::Ptr& input)
{
    pcl::PointCloud<PointT>::Ptr output(new pcl::PointCloud<PointT>);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(input);
    voxel.setLeafSize(params.voxel_leaf_x, params.voxel_leaf_y, params.voxel_leaf_z);
    voxel.filter(*output);
    return output;
}

// ============================================================
//  PassThrough
// ============================================================
void GPFSegmentation::applyPassThrough(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       filtered,
    pcl::PointCloud<PointT>::Ptr&       rejected)
{
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(input);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(params.passthrough_min_z, params.passthrough_max_z);

    pass.setNegative(false);
    pass.filter(*filtered);

    pass.setNegative(true);
    pass.filter(*rejected);

    std::cout << "[GPF] after voxel: " << input->size()
              << " | after passthrough [" << params.passthrough_min_z
              << "," << params.passthrough_max_z << "]: " << filtered->size()
              << " | rejected: " << rejected->size() << std::endl;
}

// ============================================================
//  Radius Outlier Removal
// ============================================================
void GPFSegmentation::applyRadiusOutlierRemoval(
    const pcl::PointCloud<PointT>::Ptr& input,
    pcl::PointCloud<PointT>::Ptr&       clean,
    pcl::PointCloud<PointT>::Ptr&       rejected)
{
    pcl::RadiusOutlierRemoval<PointT> outrem;
    outrem.setInputCloud(input);
    outrem.setRadiusSearch(params.radius_search);
    outrem.setMinNeighborsInRadius(params.min_neighbors);

    outrem.setNegative(false);
    outrem.filter(*clean);

    outrem.setNegative(true);
    outrem.filter(*rejected);

    std::cout << "[GPF] after outlier removal: " << clean->size()
              << " | outlier_rejected: " << rejected->size() << std::endl;
}

// ============================================================
//  پردازش کامل GPF
// ============================================================
void GPFSegmentation::process(
    const pcl::PointCloud<PointT>::Ptr& input_cloud,
    SegmentationOutput& gpf_output,
    SegmentationOutput& final_output)
{
    // ── فیلتر اولیه ───────────────────────────────────────────────────────
    pcl::PointCloud<PointT>::Ptr full_cloud(new pcl::PointCloud<PointT>);
    if (!convertAndFilter(input_cloud, full_cloud)) {
        std::cout << "[GPF][WARN] No valid points after filtering" << std::endl;
        return;
    }

    // ── مرحله ۱: GPF ──────────────────────────────────────────────────────
    runGPF(full_cloud, gpf_output.ground, gpf_output.obstacle);

    pcl::PointCloud<PointT>::Ptr obstacle_final(new pcl::PointCloud<PointT>);
    *obstacle_final += *gpf_output.obstacle;

    if (gpf_output.ground->empty()) {
        std::cout << "[GPF][WARN] ground_gpf is empty" << std::endl;
        *final_output.obstacle = *obstacle_final;
        return;
    }

    // ── مرحله ۲: Normal filter ────────────────────────────────────────────
    pcl::PointCloud<PointT>::Ptr ground_normal  (new pcl::PointCloud<PointT>);
    pcl::PointCloud<PointT>::Ptr normal_obstacle(new pcl::PointCloud<PointT>);
    applyNormalFilter(gpf_output.ground, ground_normal, normal_obstacle);
    if (!normal_obstacle->empty()) {
        *obstacle_final += *normal_obstacle;
    }

    if (ground_normal->empty()) {
        std::cout << "[GPF][WARN] ground_normal is empty after normal filter" << std::endl;
        *final_output.obstacle = *obstacle_final;
        return;
    }

    // ── مرحله ۳: Voxel Downsample ─────────────────────────────────────────
    pcl::PointCloud<PointT>::Ptr cloud_ds = voxelDownsample(ground_normal);
    std::cout << "[GPF] Voxel: " << ground_normal->size() << " → " << cloud_ds->size() << std::endl;

    // ── مرحله ۴: PassThrough ──────────────────────────────────────────────
    pcl::PointCloud<PointT>::Ptr cloud_filtered      (new pcl::PointCloud<PointT>);
    pcl::PointCloud<PointT>::Ptr passthrough_rejected(new pcl::PointCloud<PointT>);
    applyPassThrough(cloud_ds, cloud_filtered, passthrough_rejected);

    if (cloud_filtered->empty()) {
        std::cout << "[GPF][WARN] passthrough removed all points, bypassing" << std::endl;
        *cloud_filtered = *cloud_ds;
        passthrough_rejected->clear();
    } else if (!passthrough_rejected->empty()) {
        *obstacle_final += *passthrough_rejected;
    }

    // ── مرحله ۵: Radius Outlier Removal ───────────────────────────────────
    pcl::PointCloud<PointT>::Ptr cloud_clean     (new pcl::PointCloud<PointT>);
    pcl::PointCloud<PointT>::Ptr outlier_rejected(new pcl::PointCloud<PointT>);
    applyRadiusOutlierRemoval(cloud_filtered, cloud_clean, outlier_rejected);

    if (cloud_clean->empty()) {
        std::cout << "[GPF][WARN] outlier removal removed all points, bypassing" << std::endl;
        *cloud_clean = *cloud_filtered;
        outlier_rejected->clear();
    } else if (!outlier_rejected->empty()) {
        *obstacle_final += *outlier_rejected;
    }

    // ── خروجی نهایی ───────────────────────────────────────────────────────
    *final_output.ground   = *cloud_clean;
    *final_output.obstacle = *obstacle_final;

    std::cout << "[GPF] final ground: " << final_output.ground->size()
              << " | final obstacle: "  << final_output.obstacle->size() << std::endl;
}