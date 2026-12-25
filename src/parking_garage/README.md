# 双层停车场 B1 → B2
三层车库的同侧折返、对侧换坡与临时障碍测试见 [三层自主导航](three_floor/README.md)。

上坡交互导航请看 [B2 到 B1 自主导航](UPHILL.md)，在本目录执行 `./uphill.sh`。下方为原有下坡建图和跟踪实验。

本目录直接使用现有 `ackermann_robot` 和相邻的 `PCT_planner`。需要本机 ROS 2 Humble、Gazebo Classic 11、Cartographer、已有工作区 install、PCT 原生库和 ~/.venvs/pct。默认 ROS_DOMAIN_ID 为 87，Gazebo 端口为 11487。只在仿真中执行采集和跟踪，避免同时运行键盘、Nav2 或其他速度发布者。

## 回放已保存的结果

```bash
cd ~/ackermann/src/parking_garage
./task.sh check
./view.sh
```

RViz 在 garage_map 坐标系显示点云、B1/B2 和白色最终轨迹。勾选 PCT GPMP 对照优化前的轨迹。查看 [Gazebo 场景](data/gazebo.png) 和 [RViz 截图](data/rviz.png)。离线查看无需启动 Gazebo。

## 用已有路线行驶

终端一执行以下命令。默认带界面，使用 ./run.sh false 可只启动仿真服务器，GPU 雷达仍需本机图形环境。

```bash
cd ~/ackermann/src/parking_garage
./run.sh
```

看到 ackermann_steering_controller 已激活后，在终端二执行以下命令。

```bash
cd ~/ackermann/src/parking_garage
./task.sh follow
```

起点为车辆初始后轴中心附近 (-0.30, 0, 0)，目标为 (29, 3.4, -2.7) 米。脚本使用 Gazebo 的 /garage/model_states 和 Pure Pursuit 计算 /cmd_vel，经现有 cmd_vel_stamper 和阿克曼控制器驱动车轮。终点距离小于 0.10 米且车身已到 B2 时发零速。测试以仿真位姿反馈，未验证只靠 SLAM 的定位跟踪或动态避障。停止仿真请在终端一按 Ctrl+C。

## 重新采集和建图

新的采集、规划及跟踪会更新 data 中的对应文件。保留原始结果可先备份 data。每次行驶均需从 B1 初始位置启动。重新启动终端一的仿真，等待 Cartographer 输出 Inserted submap，在终端二执行以下命令。

```bash
cd ~/ackermann/src/parking_garage
./task.sh survey
./task.sh plan
./task.sh check
./view.sh
```

采集车辆沿中心通道驶到 B2。之后如要跟踪新路线，先关闭原仿真再重新启动。已有 survey.npz 时可以仅执行 plan 及 check。

- world.py 生成 garage.world。每层 45 × 24 米，12 根柱、14 辆停放车辆、6 个橙色障碍物。B1 地面为 0 米，B2 为 -2.7 米，坡道从 x=5 延伸至 23 米，坡度 15%。上层楼板留出坡道开口。为方便俯视未封 B1 顶部。修改布局后执行 python3 world.py 和 gz sdf -k garage.world，并重新采集。
- garage.launch.py 调用原车 gazebo_3d.launch.py，给它增加可选 world 和 gui 参数，原有默认地图不变。garage.lua 使用 3D 激光和 IMU，关闭二维里程计约束及本次单程采集的周期性全局回环优化。
- survey.py 通过 /trajectory_query 获取 Cartographer 3D 位姿，通过 /write_state 保存 garage.pbstream。survey.npz 存储抽样雷达回波、时间戳、IMU 和轨迹。survey.csv 是仿真状态日志，不参与地图生成。
- reconstruct.py 以初始车辆前向为 X 轴，用 IMU 横滚、俯仰校正相邻 SLAM 位姿增量，保留 Cartographer 航向变化。根据 xacro 中的传感器外参重投影量程 9 米内的回波，生成 4 厘米体素的 garage.pcd。garage_map 是这次离线校正后的局部坐标系，不与在线 map 直接混用。该地图覆盖坡道和两端通道，未遍历所有车位。
- plan.py 对重复回波分组去噪，调用 PCT 原生 CUDA 分层、A* 和 GPMP，输出 garage.pickle 与 pct.csv。PCT 高度优化有 -1 米下界，内部统一加 4 米，导出时扣回并移除原示例的高度偏置。
- steering.py 从控制器配置读取轴距 L 和前轮轮距 T，从转向关节读取最大角度 δ。后轴中心最小半径按 L/tan(δ)+T/2 计算。对本场景沿 X 正向的路线，以三次样条拟合横向位置，限制二阶导数和可通行区间，检查膨胀后车身采样点的地面与净空。当前方法不支持折返、倒车或任意方向的泊车。route.csv 各列为 x、y、z、航向弧度、曲率。display.py 将其发布到 /pct_path，跟踪脚本读取同一 CSV。
- 验证结果为 348 帧、667999 个下采样点、4 个简化切片。实测路线长 30.037 米，按采样点计算最小半径 2.259 米，推算最大内轮转角 0.288 弧度。tracking.csv 保存此次跟踪过程，后轴至最近路径采样点的平面距离峰值 0.041 米。此指标与触发停车时的目标点距离 0.097 米含义不同。
