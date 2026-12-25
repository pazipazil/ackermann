# Ackermann 小车三层停车场自主导航

小车从 **1F 中心**出发，沿坡道上到 **2F**，在二层连续掉头或横穿车库切换坡道，最后停在 **3F 中心**。起点和终点的平面坐标相同，高差为 4.70 米。仿真使用 Gazebo Classic、ROS 2 Humble 和 PCT Planner。

[三层停车场指南](src/parking_garage/three_floor/README.md) · [Gazebo 场景](src/parking_garage/three_floor/three.world) · [三维点云](src/parking_garage/three_floor/parking_garage.pcd) · [测试记录](src/parking_garage/three_floor/runs/)

## 跨层导航演示

[![点击查看完整视频。小车从一层起步，在二层连续掉头，沿第二条坡道驶上三层并停车。](src/parking_garage/three_floor/video/preview.gif)](https://raw.githubusercontent.com/pazipazil/ackermann/main/src/parking_garage/three_floor/video/ackermann-3d-web.mp4)

**[观看或下载完整 MP4](https://raw.githubusercontent.com/pazipazil/ackermann/main/src/parking_garage/three_floor/video/ackermann-3d-web.mp4)** · 1 分 15 秒 · 720p · 中文解说与可选字幕

上方动图为静音加速预览。完整视频根据 [Gazebo 实测轨迹](src/parking_garage/three_floor/runs/20261225-203557-turns/truth.csv) 重渲染，青线表示规划路线，右上角的橙色圆点表示车辆位置。若浏览器提示下载，保存后用本地播放器打开即可。

## 三组测试的分层轨迹

![三层停车场实测路线。每行是一组实验，从左至右为一层、二层和三层。蓝线表示楼层行驶，绿线表示上坡，橙色方块表示临时障碍。](src/parking_garage/three_floor/results.png)

## 运行三层仿真

首次使用请先完成下方的[环境配置](#首次配置)。

### 在 RViz 选择目的地

小车每次从一层中心出发，初始车头朝 +Y 方向。下面的命令打开二层俯视图。把末尾的 `2` 换成 `1` 或 `3` 即可选择其他楼层。

```bash
cd ~/ackermann/src/parking_garage/three_floor
GUI=true ./run.sh pick 2
```

1. 等待 RViz 显示所选楼层。白色代表有可用空间，黑色包括墙柱、楼板外区域和预留净空。红轴指向 +X，绿轴指向 +Y。
2. 选择 **2D Goal Pose**，在白色区域按住鼠标左键，沿希望的停车朝向拖动，松开确认。目标位置对应后轴中心。尽量选宽阔通道，给小车留出转弯空间。
3. 选点通过初步检查后，RViz 选点窗口自动关闭。规划成功后 Gazebo 启动，小车自动行驶。每次只接收一个目标，换目标需重新运行。选点前关闭 RViz 可取消，行驶中按 `Ctrl+C` 可结束仿真。

### 从命令行指定目的地

```bash
cd ~/ackermann/src/parking_garage/three_floor
GUI=true ./run.sh goal 2 4 5 180
```

参数依次为 **楼层、X（米）、Y（米）、停车朝向（度）**。上例驶向二层 (4, 5)，车头朝 −X。0° 朝 +X，90° 朝 +Y，逆时针为正。楼层决定高度，无需输入 Z。规划失败时车辆不会启动，可调整位置或朝向后重试。

### 运行固定场景

以下命令演示小车连续两次掉头并驶上三层。

```bash
cd ~/ackermann/src/parking_garage/three_floor
GUI=true ./run.sh turns
```

每次选择一个场景。脚本会规划路线、启动车辆、记录轨迹，并在停车后自动验收。去掉 `GUI=true` 可关闭 Gazebo 窗口，GPU 雷达仍需图形环境。

| 场景 | 在三层车库目录执行 | 观察重点 |
| --- | --- | --- |
| 同侧折返 | `GUI=true ./run.sh turns` | 二层连续两次约 180° 掉头，衔接两条北侧坡道 |
| 对侧换坡 | `GUI=true ./run.sh cross` | 限制部分坡道通行后，从北侧上二层，改走南侧坡道上三层 |
| 临时障碍 | `GUI=true ./run.sh crate` | 出发前用雷达发现地图外的箱子，重新规划后绕行 |

**在 RViz 中查看轨迹**时，另开终端进入同一目录，执行运行脚本打印的 `./preview.sh runs/目录名` 命令。白线是规划路线，橙线是 Gazebo 记录的实测路线。也可以直接查看仓库保存的换坡结果，无需启动车辆。

```bash
cd ~/ackermann/src/parking_garage/three_floor
./preview.sh runs/20261225-203649-cross
```

## 地图与导航方法

三层楼面高度约为 0、2.35 和 4.70 米，相邻两层之间各有南北两条坡道。场景复用 EasyNav 的车库网格和激光点云，无需先运行 Cartographer 建图。地图来源与许可见[场景说明](src/parking_garage/three_floor/README.md#场景来源)。

| 步骤 | 实现 |
| --- | --- |
| [跨层搜索](src/parking_garage/three_floor/validate.py) | PCT Planner 从三维点云构建分层代价图，搜索连接起点和目标楼层的坡道 |
| [楼层规划](src/parking_garage/three_floor/hybrid.py) | Hybrid A* 按位置和航向搜索前进路线，将车身净空和转弯半径纳入约束 |
| [轨迹优化](src/parking_garage/three_floor/route.py) | 拼接坡道与楼层路线，平滑后复查曲率、可通行空间和坡道支撑 |
| [定位与跟踪](src/parking_garage/three_floor/drive.py) | 融合 IMU、轮速与雷达点云配准结果，用 Pure Pursuit 控制转向并在弯道降速 |
| [独立验收](src/parking_garage/three_floor/verify.py) | 用 Gazebo 记录核对坡道、转向、到达位置和停车稳定性，仿真真值仅用于评估 |

## 仿真结果

下表与上方轨迹图对应。终点误差按后轴中心与目标的平面距离计算，验收上限为 25 厘米。

| 场景 | 实测里程 | 终点误差 | 验收记录 |
| --- | ---: | ---: | --- |
| 同侧折返 | 106.24 m | 11.6 cm | [通过](src/parking_garage/three_floor/runs/20261225-203557-turns/report.json) |
| 对侧换坡 | 101.85 m | 9.9 cm | [通过](src/parking_garage/three_floor/runs/20261225-203649-cross/report.json) |
| 临时障碍 | 107.52 m | 11.2 cm | [通过](src/parking_garage/three_floor/runs/crate/report.json) |

[换坡首轮](src/parking_garage/three_floor/runs/cross/report.json)在三层开阔区出现定位漂移，停车误差为 30.5 厘米。将三层雷达匹配范围从 8 米扩大到 22 米后，复测误差降至 9.9 厘米。

自选目标和固定实验都从一层中心出发，全程前进。绕行测试覆盖出发前发现的静态障碍，行驶中遇到突发障碍会停车等待。选点不保证每个车位都能到达，当前不支持倒车或移动障碍物绕行。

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
cd ~/ackermann/src/parking_garage/three_floor
source env.sh
python test_route.py
./test.sh
python route.py
```

第一项测试检查随附轨迹，后两条命令依次重新生成 PCT 候选路线和可跟踪轨迹。以上步骤不会发出车辆控制指令。完成后执行 `GUI=true ./run.sh turns` 运行完整仿真。

## 其他实验

原双层地下停车场仍可用于 [RViz 点选 B1 目标并从 B2 上坡](src/parking_garage/UPHILL.md)，也可用于 [Cartographer 3D 建图与下坡回放](src/parking_garage/README.md)。

运行下列独立实验前请先关闭停车场仿真，并在每个新终端加载工作区。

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
