# Ackermann 小车三维跨层导航

在 RViz 中点选上层目标，让阿克曼小车从地下二层 **B2** 驶上坡道，绕开地图中没有的箱子，抵达地下一层 **B1**。仓库包含 Gazebo 双层停车场、Cartographer 3D 建图数据、PCT Planner 和车辆控制脚本。

[跨层导航操作指南](src/parking_garage/UPHILL.md) · [停车场建图与回放](src/parking_garage/README.md) · [测试日志](src/parking_garage/data/trial/rviz_run.log)

![RViz 中的小车从右侧 B2 出发，沿白色路径绕过坡道上的临时障碍物，驶向左侧 B1 的红色目标点](src/parking_garage/data/trial/detour.png)

## 运行跨层导航

已配置好工作区和 PCT 环境时，在终端执行以下命令。首次克隆请先完成下方的环境配置。

```bash
cd ~/ackermann/src/parking_garage
./uphill.sh
```

1. 等待 RViz 显示 **READY**。小车从右侧红色区域 B2 出发。
2. 点击工具栏的 **Publish Point**，在左侧 B1 字样下方的青绿色通道中央点一次。可参考[示例选点](src/parking_garage/data/trial/selected.png)，坐标约为 `(0.2, -0.6, 0.08)` 米。
3. 观察白色路径和绿色车身。小车自行搜索坡道，检测到临时箱子后尝试绕行。**BLOCKED** 表示停车等待，**ARRIVED** 表示[已到达目标](src/parking_garage/data/trial/arrived.png)。

要中止行驶，在另一终端执行 `~/ackermann/src/parking_garage/cancel.sh`。关闭 RViz 或在启动终端按 `Ctrl+C` 结束仿真。

| 在停车场目录执行 | 用途 |
| --- | --- |
| `./uphill.sh --gazebo` | 同时查看 Gazebo 场景与 RViz 路径 |
| `./uphill.sh --clear` | 取消临时箱子，观察原始规划路径 |
| `./task.sh check-uphill` | 离线检查路径曲率、绕行和通道封堵，不驱动车辆 |
| `./view.sh` | 回放已保存的 B1 到 B2 下坡地图和路径 |

## 首次配置

本项目在 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11、Python 3.10 和 NVIDIA GPU 上测试。以下步骤假定已安装 ROS 2 桌面环境、colcon、已初始化的 rosdep 和可用的 NVIDIA 驱动。仿真中的 GPU 雷达需要图形环境。

### 1. 获取源码并构建 ROS 2 工作区

```bash
git clone https://github.com/pazipazil/ackermann.git ~/ackermann
cd ~/ackermann
source /opt/ros/humble/setup.bash

sudo apt update
sudo apt install -y build-essential cmake libeigen3-dev libboost-all-dev \
  python3-dev python3-venv ros-humble-gazebo-ros-pkgs \
  ros-humble-cartographer-ros ros-humble-robot-localization
rosdep install --from-paths src/ackermann_robot src/ackermann_mapping \
  src/ackermann_navigation2 --ignore-src -r -y

colcon build
source install/setup.bash
```

### 2. 准备 PCT Planner

停车场脚本从 `~/.venvs/pct` 加载 Python 环境。保留系统包访问权限，以便使用 ROS 2 的 Python 模块。以下依赖组合适用于本项目使用的 CUDA 12 环境。

```bash
python3 -m venv --system-site-packages ~/.venvs/pct
source ~/.venvs/pct/bin/activate
python -m pip install numpy==1.26.4 scipy==1.13.1 open3d-cpu==0.19.0 \
  cupy-cuda12x==13.6.0 nvidia-cuda-nvrtc-cu12==12.8.93 \
  nvidia-cuda-runtime-cu12==12.8.90

cd ~/ackermann/src/PCT_planner/planner
bash -e build_thirdparty.sh
bash -e build.sh
```

### 3. 验证安装

```bash
cd ~/ackermann/src/parking_garage
./task.sh check-uphill
```

看到 `PASS` 后即可执行 `./uphill.sh`。仓库已提供点云和分层地图，首次演示无需重新采集。

## 地图、规划与控制

![Gazebo 双层停车场俯视图，可见车位、承重柱、护栏和坡道开口](src/parking_garage/data/gazebo.png)

停车场每层长 45 米、宽 24 米。两层高差 2.7 米，连接坡道水平长 18 米，坡度为 15%。

| 模块 | 在跨层导航中的作用 |
| --- | --- |
| [小车模型与控制](src/ackermann_robot/) | 提供底盘、转向关节、3D 雷达、IMU 和 ros2_control 控制器 |
| [建图](src/ackermann_mapping/) | 提供 Cartographer 配置，停车场专用参数见 [garage.lua](src/parking_garage/garage.lua) |
| [在线定位](src/parking_garage/localize.py) | 从已知 B2 起点出发，用轮速和 IMU 预测位姿，再将实时雷达点云与存档地图配准 |
| [PCT Planner](src/PCT_planner/) | 根据地面高度选择切片，通过 A* 搜索跨层路线并用 GPMP 优化轨迹 |
| [转向约束](src/parking_garage/steering.py) | 按车轮转角限制曲率，检查车身覆盖区域的地面和净空 |
| [导航与避障](src/parking_garage/navigate.py) | 根据实时回波调整局部路径，通过 Pure Pursuit 跟踪并发布速度指令 |

### 一次 B2 到 B1 仿真结果

| 指标 | 测量值 |
| --- | ---: |
| 初始规划路径长度 | 29.91 m |
| 车辆要求的最小转弯半径 | 1.29 m |
| 绕行后剩余路径的最小采样半径 | 2.11 m |
| 停车后后轴中心到目标的平面距离 | 约 7.9 cm |

本次上坡测试仅在停车后用 Gazebo 真值独立核对位置。可下载[估计轨迹](src/parking_garage/data/trial/rviz_run.csv)和[绕行路线](src/parking_garage/data/trial/rviz_route.csv)复查。下坡建图与跟踪实验使用不同的反馈方式，详见[下坡实验说明](src/parking_garage/README.md)。

**适用范围**为已扫描的坡道及两端通道。当前优化器要求路线沿 X 方向单调前进，尚未覆盖掉头、倒车、任意车位导航或快速移动障碍物。测试数据来自仿真，不能直接用于实车。

## 其他实验

以下命令独立于上坡演示。运行其他实验前请先关闭上坡仿真，并在每个新终端加载工作区。

```bash
source /opt/ros/humble/setup.bash
source ~/ackermann/install/setup.bash
```

<details>
<summary>小车预览、键盘控制与 Cartographer 建图</summary>

| 功能 | 命令 |
| --- | --- |
| RViz 预览车模 | `ros2 launch ackermann_robot review.launch.py` |
| Gazebo 启动车辆与 EKF | `ros2 launch ackermann_robot gazebo_ekf.launch.py` |
| 另开终端进行键盘控制 | `ros2 launch ackermann_robot keyboard_control.launch.py` |
| 2D 建图 | `ros2 launch ackermann_mapping gazebo_cartographer_2d.launch.py` |
| 3D 建图 | `ros2 launch ackermann_mapping gazebo_cartographer_3d.launch.py` |

轮式里程计发布到 `/odom_wheel`，EKF 输出为 `/odom_combined`。`cmd_vel_stamper.py` 将 `/cmd_vel` 的 `Twist` 转为带时间戳的 `TwistStamped`，发往 `/ackermann_steering_controller/reference`。

</details>

<details>
<summary>Nav2 平面导航与 3D 雷达建图</summary>

从下表选一行，在两个终端依次启动仿真和导航。

| 模式 | 终端一 | 终端二 |
| --- | --- | --- |
| 已知地图，轮式里程计 | `ros2 launch ackermann_robot gazebo.launch.py` | `ros2 launch ackermann_navigation2 nav2.launch.py` |
| 已知地图，融合 IMU | `ros2 launch ackermann_robot gazebo_ekf.launch.py` | `ros2 launch ackermann_navigation2 nav2_ekf.launch.py` |
| 2D SLAM 导航 | `ros2 launch ackermann_robot gazebo_ekf.launch.py` | `ros2 launch ackermann_navigation2 nav2_slam_2d.launch.py` |

若要单独体验 Cartographer 3D 建图与 Nav2 平面导航，在空闲终端执行以下命令。Cartographer 输出三维地图，Nav2 使用投影栅格和局部点云进行规划。

```bash
ros2 launch ackermann_navigation2 nav2_slam_3d.launch.py simulation:=true
```

等地图出现后，在 RViz 使用 **Nav2 Goal** 指定目标。添加 `PointCloud2` 并选择 `/points_raw` 可查看实时点云。

</details>

<details>
<summary>录制传感器数据并导出 PLY 点云</summary>

在上述 Cartographer 3D 实验运行期间，另开终端录制数据。以下命令会为每次录制创建独立目录。完成行驶后按 `Ctrl+C` 停止录制，保持 Cartographer 运行。

```bash
export RUN_DIR="$HOME/ackermann-maps/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$RUN_DIR"
ros2 bag record -o "$RUN_DIR/bag" /points_raw /imu/data /odom_combined /tf /tf_static
```

在同一终端保存状态并导出点云。

```bash
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$RUN_DIR/map.pbstream', include_unfinished_submaps: true}"

ros2 run cartographer_ros cartographer_assets_writer \
  -configuration_directory "$HOME/ackermann" \
  -configuration_basename assets_writer_ply.lua \
  -bag_filenames "$RUN_DIR/bag" \
  -pose_graph_filename "$RUN_DIR/map.pbstream" \
  -output_file_prefix "$RUN_DIR/"
```

用 CloudCompare 打开 `$RUN_DIR/map_3d_assets_points.ply` 查看结果。

</details>

## 第三方项目

本仓库使用 [PCT Planner ROS 2 移植版](https://github.com/rvxfahim/PCT_planner)。相关源码和第三方组件的许可信息见 [LICENSE](src/PCT_planner/LICENSE) 与 [NOTICE](src/PCT_planner/NOTICE)。
