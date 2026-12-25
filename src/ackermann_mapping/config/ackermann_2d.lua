include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_footprint", -- 或者是 imu_link (gyro_link)，但通常用基座标系
  published_frame = "odom", -- 发布机器人位姿的坐标系，应与 tracking_frame 一致
  odom_frame = "odom",                -- 里程计坐标系名字
  provide_odom_frame = false,          -- 由 Cartographer 提供 map -> odom，EKF 继续发布 odom -> base_footprint
  publish_frame_projected_to_2d = false,
  use_pose_extrapolator = true,
  use_odometry = true,              -- 你的 EKF 提供了里程计，开启它能辅助建图
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,              -- 对应你的单线激光数据
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

-- 2D 轨迹构建器参数微调
TRAJECTORY_BUILDER_2D.use_imu_data = false -- 阿克曼底盘强烈建议开启 IMU
TRAJECTORY_BUILDER_2D.min_range = 0.5     -- 对应 sensors.xacro [cite: 15]
TRAJECTORY_BUILDER_2D.max_range = 30.0    -- 虽然 xacro 写 100，但建图通常限制在 30-50m

-- 防止 IMU 数据抖动导致地图错乱
TRAJECTORY_BUILDER_2D.imu_gravity_time_constant = 10.

-- 稳定建图 & 降低漂移的加强参数
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 60                 -- 默认 90，子图更紧凑
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.05    -- 默认 0.2，减少姿态跳变
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(1.0) -- 限制姿态跳变到 ~1°
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 20.0 -- 提高平移匹配权重
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 10.0    -- 保持默认
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 5.0 -- 提高对栅格占据的一致性要求

POSE_GRAPH.optimize_every_n_nodes = 35               -- 更频繁全局优化
POSE_GRAPH.optimization_problem.huber_scale = 1e2     
POSE_GRAPH.optimization_problem.odometry_translation_weight = 10.0
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 5.0
POSE_GRAPH.constraint_builder.min_score = 0.65                   -- 丢弃低质量约束
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7

return options
