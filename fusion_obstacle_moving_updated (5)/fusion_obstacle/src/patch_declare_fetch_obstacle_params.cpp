// ============================================================================
//  پچ پارامترهای obstacle detector — نسخهٔ داینامیک اصلاح‌شده
//
//  این دو تابع را در ground_segmentation_fusion_ros.cpp جایگزین
//  declareObstacleParameters() و fetchObstacleParameters() فعلی کنید.
//  همین دو بدنه را می‌توانید در obstacle_detection_node.cpp (نود standalone)
//  هم جایگزین کنید (نام کلاس فرق می‌کند، بدنه یکسان است).
//
//  موارد جدید نسبت به نسخهٔ قبلی:
//    obs.self_filter_*        — self-filter مکانی (قبلاً constexpr)
//    obs.wall_flat_*          — گیت قطعه‌های دیوار (قبلاً constexpr)
//    obs.surgery_*            — جراحی خوشهٔ ادغام‌شده (قبلاً constexpr)
//    obs.min_track_hits       — تأیید زمانی قبل از انتشار (برگردانده شد)
//    obs.mot_*                — فیلتر مبتنی بر حرکت (قبلاً constexpr)
//    obs.use_floor_height_gate / obs.floor_z
//    obs.min_obstacle_height_far / obs.height_far_range — رمپ ارتفاع با فاصله
//    obs.obb_yaw_from_2d      — yaw پایدار OBB
// ============================================================================

void GroundSegmentationFusionNode::declareObstacleParameters()
{
    auto& p = obstacle_detector_.params;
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
    declare_parameter("obs.min_obstacle_height_far", p.min_obstacle_height_far);
    declare_parameter("obs.height_far_range",     p.height_far_range);
    declare_parameter("obs.use_floor_height_gate", p.use_floor_height_gate);
    declare_parameter("obs.floor_z",               p.floor_z);
    declare_parameter("obs.max_obstacle_height",  p.max_obstacle_height);
    declare_parameter("obs.max_obstacle_width",   p.max_obstacle_width);
    declare_parameter("obs.max_obstacle_volume",  p.max_obstacle_volume);
    declare_parameter("obs.wall_aspect_ratio",    p.wall_aspect_ratio);
    declare_parameter("obs.wall_min_width",       p.wall_min_width);
    // ── self-filter مکانی ──
    declare_parameter("obs.self_filter_enable",   p.self_filter_enable);
    declare_parameter("obs.self_filter_range",    p.self_filter_range);
    declare_parameter("obs.self_filter_height",   p.self_filter_height);
    // ── wall-flat ──
    declare_parameter("obs.wall_flat_enable",      p.wall_flat_enable);
    declare_parameter("obs.wall_flat_h",           p.wall_flat_h);
    declare_parameter("obs.wall_flat_area",        p.wall_flat_area);
    declare_parameter("obs.wall_flat_thick",       p.wall_flat_thick);
    declare_parameter("obs.wall_flat_skip_boards", p.wall_flat_skip_boards);
    // ── جراحی خوشه ──
    declare_parameter("obs.surgery_enable",        p.surgery_enable);
    declare_parameter("obs.surgery_min_range",     p.surgery_min_range);
    declare_parameter("obs.surgery_h",             p.surgery_h);
    declare_parameter("obs.surgery_vol",           p.surgery_vol);
    declare_parameter("obs.surgery_fine_eps",      p.surgery_fine_eps);
    declare_parameter("obs.surgery_fine_eps2",     p.surgery_fine_eps2);
    declare_parameter("obs.surgery_adaptive_eps",  p.surgery_adaptive_eps);
    declare_parameter("obs.surgery_z_floor",       p.surgery_z_floor);
    declare_parameter("obs.surgery_z_split",       p.surgery_z_split);
    declare_parameter("obs.surgery_plane_tol2",    p.surgery_plane_tol2);
    declare_parameter("obs.surgery_max_vol",       p.surgery_max_vol);
    declare_parameter("obs.surgery_min_remain",    p.surgery_min_remain);
    declare_parameter("obs.surgery_fallback_keep", p.surgery_fallback_keep);
    // ── ردیابی + فیلتر حرکتی ──
    declare_parameter("obs.enable_tracking",      p.enable_tracking);
    declare_parameter("obs.tracking_gate",        p.tracking_gate);
    declare_parameter("obs.track_max_age",        p.track_max_age);
    declare_parameter("obs.min_track_hits",       p.min_track_hits);
    declare_parameter("obs.motion_filter_enable", p.motion_filter_enable);
    declare_parameter("obs.mot_scene_vmin_on",    p.mot_scene_vmin_on);
    declare_parameter("obs.mot_scene_vmin_off",   p.mot_scene_vmin_off);
    declare_parameter("obs.mot_self_vmax",        p.mot_self_vmax);
    declare_parameter("obs.mot_rear_rvmin",       p.mot_rear_rvmin);
    declare_parameter("obs.mot_rear_x_max",       p.mot_rear_x_max);
    declare_parameter("obs.mot_min_age",          p.mot_min_age);
    // ── سایر ──
    declare_parameter("obs.min_range",            p.min_range);
    declare_parameter("obs.enable_shape_classification", p.enable_shape_classification);
    declare_parameter("obs.board_thickness_max",  p.board_thickness_max);
    declare_parameter("obs.board_planarity_min",  p.board_planarity_min);
    declare_parameter("obs.board_min_area",       p.board_min_area);
    declare_parameter("obs.box_min_dim",          p.box_min_dim);
    declare_parameter("obs.box_max_dim",          p.box_max_dim);
    declare_parameter("obs.keep_boards_only",     p.keep_boards_only);
    declare_parameter("obs.keep_boxes_only",      p.keep_boxes_only);
    declare_parameter("obs.obb_yaw_from_2d",      p.obb_yaw_from_2d);
}

void GroundSegmentationFusionNode::fetchObstacleParameters()
{
    auto& p = obstacle_detector_.params;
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
    get_parameter("obs.min_obstacle_height_far", p.min_obstacle_height_far);
    get_parameter("obs.height_far_range",     p.height_far_range);
    get_parameter("obs.use_floor_height_gate", p.use_floor_height_gate);
    get_parameter("obs.floor_z",               p.floor_z);
    get_parameter("obs.max_obstacle_height",  p.max_obstacle_height);
    get_parameter("obs.max_obstacle_width",   p.max_obstacle_width);
    get_parameter("obs.max_obstacle_volume",  p.max_obstacle_volume);
    get_parameter("obs.wall_aspect_ratio",    p.wall_aspect_ratio);
    get_parameter("obs.wall_min_width",       p.wall_min_width);
    get_parameter("obs.self_filter_enable",   p.self_filter_enable);
    get_parameter("obs.self_filter_range",    p.self_filter_range);
    get_parameter("obs.self_filter_height",   p.self_filter_height);
    get_parameter("obs.wall_flat_enable",      p.wall_flat_enable);
    get_parameter("obs.wall_flat_h",           p.wall_flat_h);
    get_parameter("obs.wall_flat_area",        p.wall_flat_area);
    get_parameter("obs.wall_flat_thick",       p.wall_flat_thick);
    get_parameter("obs.wall_flat_skip_boards", p.wall_flat_skip_boards);
    get_parameter("obs.surgery_enable",        p.surgery_enable);
    get_parameter("obs.surgery_min_range",     p.surgery_min_range);
    get_parameter("obs.surgery_h",             p.surgery_h);
    get_parameter("obs.surgery_vol",           p.surgery_vol);
    get_parameter("obs.surgery_fine_eps",      p.surgery_fine_eps);
    get_parameter("obs.surgery_fine_eps2",     p.surgery_fine_eps2);
    get_parameter("obs.surgery_adaptive_eps",  p.surgery_adaptive_eps);
    get_parameter("obs.surgery_z_floor",       p.surgery_z_floor);
    get_parameter("obs.surgery_z_split",       p.surgery_z_split);
    get_parameter("obs.surgery_plane_tol2",    p.surgery_plane_tol2);
    get_parameter("obs.surgery_max_vol",       p.surgery_max_vol);
    get_parameter("obs.surgery_min_remain",    p.surgery_min_remain);
    get_parameter("obs.surgery_fallback_keep", p.surgery_fallback_keep);
    get_parameter("obs.enable_tracking",      p.enable_tracking);
    get_parameter("obs.tracking_gate",        p.tracking_gate);
    get_parameter("obs.track_max_age",        p.track_max_age);
    get_parameter("obs.min_track_hits",       p.min_track_hits);
    get_parameter("obs.motion_filter_enable", p.motion_filter_enable);
    get_parameter("obs.mot_scene_vmin_on",    p.mot_scene_vmin_on);
    get_parameter("obs.mot_scene_vmin_off",   p.mot_scene_vmin_off);
    get_parameter("obs.mot_self_vmax",        p.mot_self_vmax);
    get_parameter("obs.mot_rear_rvmin",       p.mot_rear_rvmin);
    get_parameter("obs.mot_rear_x_max",       p.mot_rear_x_max);
    get_parameter("obs.mot_min_age",          p.mot_min_age);
    get_parameter("obs.min_range",            p.min_range);
    get_parameter("obs.enable_shape_classification", p.enable_shape_classification);
    get_parameter("obs.board_thickness_max",  p.board_thickness_max);
    get_parameter("obs.board_planarity_min",  p.board_planarity_min);
    get_parameter("obs.board_min_area",       p.board_min_area);
    get_parameter("obs.box_min_dim",          p.box_min_dim);
    get_parameter("obs.box_max_dim",          p.box_max_dim);
    get_parameter("obs.keep_boards_only",     p.keep_boards_only);
    get_parameter("obs.keep_boxes_only",      p.keep_boxes_only);
    get_parameter("obs.obb_yaw_from_2d",      p.obb_yaw_from_2d);
}
