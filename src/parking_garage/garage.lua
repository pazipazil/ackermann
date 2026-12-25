include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "gyro_link",        -- IMU 所在坐标系
  published_frame = "odom",  -- 发布机器人姿态的坐标系（与机器人本体一致）
  odom_frame = "odom",                 -- EKF 提供的里程计坐标系
  provide_odom_frame = false,          -- 仅发布 map -> odom，odom -> base_footprint 由 EKF 发布
  publish_frame_projected_to_2d = false, -- 保留坡道高度和俯仰
  use_pose_extrapolator = true,
  use_odometry = false,           -- 不引入二维 EKF 的高度约束
  use_nav_sat = false,
  use_landmarks = false,
  
  -- 关键修改：关闭 LaserScan，开启 PointCloud
  num_laser_scans = 0,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 1,          -- 使用1个点云源
  
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 0.35,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

-- 启用 3D 建图器
MAP_BUILDER.use_trajectory_builder_3d = true

-- 3D 轨迹构建器参数配置
TRAJECTORY_BUILDER_3D.num_accumulated_range_data = 1 -- 仿真中点云频率高，设为1即可
TRAJECTORY_BUILDER_3D.min_range = 0.5
TRAJECTORY_BUILDER_3D.max_range = 30.0

-- 调整子图大小，避免内存占用过大
TRAJECTORY_BUILDER_3D.submaps.high_resolution = 0.10
TRAJECTORY_BUILDER_3D.submaps.low_resolution = 0.45

TRAJECTORY_BUILDER_3D.voxel_filter_size = 0.07
TRAJECTORY_BUILDER_3D.submaps.num_range_data = 100
-- 单程采集采用局部 SLAM，避免相似楼层被误闭环。
POSE_GRAPH.optimize_every_n_nodes = 0
return options
