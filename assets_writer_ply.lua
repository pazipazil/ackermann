include "transform.lua"

VOXEL_SIZE = 5e-2

options = {
  -- 与建图时一致：gyro_link 是 IMU 帧
  tracking_frame = "gyro_link",
  pipeline = {
    {
      action = "min_max_range_filter",
      min_range = 0.5,
      max_range = 60.,
    },
    {
      action = "write_ply",
      filename = "map_3d_assets_points.ply",  -- 输出 PLY 名称
    },
  },
}

return options
