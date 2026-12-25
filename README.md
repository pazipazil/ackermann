# 删除旧的install和build目录，确保重新安装所有文件
rm -rf build install log

# 重新编译
colcon build

# 加载环境并运行
source install/setup.bash

#特殊说明
1、
ROS2control中原始里程计输出重映射(odom -> odom_wheel)
ekf输出为odom_combined

2、控制器只接收 TwistStamped 类型的消息；监听的话题从 ~/cmd_vel 变为 ~/reference
ros2_control 控制器希望接受TwistStamped，而Nav2 默认发布Twist
修改操作：将ackermann_controllers.yaml中ackermann_steering_controller下use_stamped_vel设置为true，此时控制器订阅的话题名称通常会变更为~/reference，而不再接受旧的非时间戳话题
使用cmd_vel_stamper.py将'/cmd_vel'的TWist消息转为TwistStamped消息

3、
目前主要里程计融合的模型做开发，_ekf的为较新版本

=================================================================================================================================


# rviz预览小车模型
ros2 launch ackermann_robot review.launch.py

# gazebo预览小车模型
ros2 launch ackermann_robot gazebo_ekf.launch.py

#键盘控制
ros2 launch ackermann_robot keyboard_control.launch.py

#2D建图
ros2 launch ackermann_mapping gazebo_cartographer_2d.launch.py

#3D建图
ros2 launch ackermann_mapping gazebo_cartographer_3d.launch.py

#nav2已知环境导航
1、单纯轮式里程计
ros2 launch ackermann_robot gazebo.launch.py
ros2 launch ackermann_navigation2 nav2.launch.py

2、轮式里程计+IMU融合(ekf)
ros2 launch ackermann_robot gazebo_ekf.launch.py
ros2 launch ackermann_navigation2 nav2_ekf.launch.py

#nav2未知环境导航建图(2D)
ros2 launch ackermann_robot gazebo_ekf.launch.py
ros2 launch ackermann_navigation2 nav2_slam.2d.launch.py

# 3D 雷达建图与导航仿真
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch ackermann_navigation2 nav2_slam_3d.launch.py simulation:=true

# 等待 Cartographer 发布地图，再在 RViz 使用 Nav2 Goal 发送可达目标。
# 如需查看 3D 点云，在 RViz 添加 PointCloud2 显示并选择 /points_raw。
# 无图形界面时可加 gui:=false rviz:=false。
# 也可用命令发送目标。以下坐标适用于默认 mini.world 起点附近：
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{pose: {header: {frame_id: map}, pose: {position: {x: 1.4, y: 0.09}, orientation: {w: 1.0}}}}'

# Cartographer 做 3D 建图和定位，Nav2 使用投影栅格图和局部点云体素层规划。
# 若已有 3D 传感器和底盘运行，省略 simulation:=true 仅启动 SLAM 与 Nav2。
ros2 bag record /points_raw /imu/data /odom_combined /tf /tf_static # 走完环境后 Ctrl+C 停止
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '/home/l/map_3d.pbstream', include_unfinished_submaps: true}"

source /opt/ros/humble/setup.bash #生成3D点云
source ~/ackermann/install/setup.bash
ros2 run cartographer_ros cartographer_assets_writer \
  -configuration_directory /home/l/ackermann \
  -configuration_basename assets_writer_ply.lua \
  -bag_filenames /home/l/rosbag2_2025_12_22-01_28_11 \
  -pose_graph_filename /home/l/map_3d.pbstream \
  -output_file_prefix /home/l/ackermann/

/usr/bin/CloudCompare /home/l/ackermann/map_3d_assets_points.ply #查看3D点云



# 双层停车场仿真、Cartographer 3D 与 PCT 路径规划
cd ~/ackermann/src/parking_garage
./view.sh  # 查看已有点云和路径
# 可单独执行 ./run.sh 启动停车场和小车，另一个终端在同目录执行 ./task.sh follow
# 重新建图及规划步骤见 src/parking_garage/README.md

# 从 B2 上坡到 B1，等待 READY 后用 RViz 的 Publish Point 点击 B1 地面
cd ~/ackermann/src/parking_garage
./uphill.sh
# 另一个终端可用 ~/ackermann/src/parking_garage/cancel.sh 停车，详见 UPHILL.md
