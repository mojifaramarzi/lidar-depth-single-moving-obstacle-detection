#ifndef METRICS_HPP_
#define METRICS_HPP_

/******************************************************************************
 * Metrics — معیارهای زمان‌بندی و آمار کلی (نسخه بدون Ground Truth)
 *
 *  بخش‌های وابسته به GT (ماتریس درهم‌ریختگی، ramp، تطبیق detection)
 *  حذف شدند تا بدون فایل ground_truth.hpp کامپایل شود.
 *  TimingSummary: Mean / Median / P95 / P99 / Max
 ******************************************************************************/

#include <pcl/point_types.h>
#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>

namespace eval {

using PointT = pcl::PointXYZ;

// ═══════════════════════════════════════════════════════════════════════════
//  آمار زمان‌بندی — Mean / Median / P95 / P99 / Max
// ═══════════════════════════════════════════════════════════════════════════
template <typename T>
inline double percentile(std::vector<T> samples, double p)
{
    if (samples.empty()) return std::numeric_limits<double>::quiet_NaN();
    std::sort(samples.begin(), samples.end());
    const double rank = (p / 100.0) * static_cast<double>(samples.size());
    const size_t idx  = static_cast<size_t>(std::min(
        std::max(static_cast<long>(std::ceil(rank)) - 1, 0L),
        static_cast<long>(samples.size()) - 1));
    return static_cast<double>(samples[idx]);
}

struct TimingSummary {
    long   n      = 0;
    double mean   = std::numeric_limits<double>::quiet_NaN();
    double median = std::numeric_limits<double>::quiet_NaN();
    double p95    = std::numeric_limits<double>::quiet_NaN();
    double p99    = std::numeric_limits<double>::quiet_NaN();
    double max_v  = std::numeric_limits<double>::quiet_NaN();
};

inline TimingSummary summarizeTimings(const std::vector<double>& samples_ms)
{
    TimingSummary s;
    s.n = static_cast<long>(samples_ms.size());
    if (samples_ms.empty()) return s;
    double sum = 0.0;
    for (double v : samples_ms) sum += v;
    s.mean   = sum / samples_ms.size();
    s.median = percentile(samples_ms, 50.0);
    s.p95    = percentile(samples_ms, 95.0);
    s.p99    = percentile(samples_ms, 99.0);
    s.max_v  = *std::max_element(samples_ms.begin(), samples_ms.end());
    return s;
}

inline double meanOf(const std::vector<double>& v)
{
    if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
    double sum = 0.0;
    for (double x : v) sum += x;
    return sum / v.size();
}

} // namespace eval

#endif // METRICS_HPP_
