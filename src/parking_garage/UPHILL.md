# 从下层 B2 自主上坡到上层 B1

沿用地下车库的楼层命名。B2 地面为 −2.7 米，B1 为 0 米。适用于本机 Gazebo Classic 11、ROS 2 Humble、已有小车工作区和 PCT 环境。地图来自之前 Cartographer 3D 采集的跨层通道。

## 使用

```bash
cd ~/ackermann/src/parking_garage
./uphill.sh
```

1. 等到 RViz 显示 READY。右边红色区域是 B2，绿色小车从这里出发。左边青绿色区域是 B1。
2. 点击工具栏 **Publish Point**，在左侧 B1 的开阔地面点一次。建议选 B1 字样下方靠近通道中心的位置，约 (0.2, -0.6, 0.08) 米。无需选起点或坡道。也可用 2D Goal Pose 选 B1 平面位置，终点朝向由当前通道优化器决定。
3. 白线是当前可执行路径，绿色方块代表估计车位，红球是目标。TRACKING 表示跟踪，DETOUR 表示已调整绕行路线，BLOCKED 表示停车等待，ARRIVED 表示达到位置容差。若出现 REJECTED，请在已扫描的开阔路面重选。
4. 要中止行驶，在另一终端执行 `~/ackermann/src/parking_garage/cancel.sh`。关闭 RViz 或在启动终端按 Ctrl+C 结束仿真。再次从 B2 出发时重新启动。

默认会在坡道上添加一个未写入地图的箱子。用 `./uphill.sh --clear` 跳过箱子，`./uphill.sh --gazebo` 同时显示 Gazebo，`./uphill.sh --no-rviz` 只运行服务器和导航节点。GPU 雷达仍需要图形环境。默认隔离使用 ROS_DOMAIN_ID=88 和 Gazebo 端口 11488，无需运行旧的 run.sh、view.sh 或 follow.py。

## 数据流与边界

- 导航以已知 B2 出生位置初始化，使用 /odom_wheel、/imu/data 预测后轴位置，在 /points_raw 上做点到平面的局部配准，以存档 garage.pcd 订正三维平移。姿态取仿真 IMU。导航节点不订阅 Gazebo 模型真值。此定位需要已知初始位置和可用的 IMU 姿态。
- /clicked_point 或 /goal_pose 须在 garage_map 系。根据实测地面高度匹配起终切片，再运行 PCT A* 与 GPMP。未配置坡道中间航点。样条按后轴半径约束优化并采样检查足迹和净空，最终路径发布到 /pct_path。
- 实时雷达筛选路径前方高出预计路面的回波，发现通道内障碍先停车。对于距离足够、侧方仍有空间的障碍，在原路线横向可通行范围内重新求解。无解或过近则等待。该策略适用于本仿真中的静止箱体，未验证快速移动物体、低矮障碍或任意多障碍组合。
- 仅覆盖已扫描的上坡通道和两端区域。路线沿 X 方向单调前进，目前不处理掉头、倒车、任意车位及未扫描区域。不能直接用于实车。
- 状态发布至 /garage/status。data/uphill.csv 记录估计状态和控制量，data/uphill_route.csv 是最近一次成功规划的剩余路线，重新规划会覆盖。原 B1 到 B2 演示的 route.csv 保留。

## 测试记录

在 RViz 用 Publish Point 选择 (0.204, −0.575, 0.084) 米。初始规划 29.911 米，绕行后剩余路径最小采样半径 2.112 米，车辆要求至少 1.291 米。触发停车时估计平面误差 0.102 米。停车后独立读取 Gazebo 车体位置 (0.537, −0.497) 和偏航角 −3.127 弧度，按后轴偏移 −0.30449 米换算，后轴中心离目标约 0.079 米。真值只用于独立验收。

[目标选择](data/trial/selected.png) · [绕行](data/trial/detour.png) · [到达](data/trial/arrived.png) · [运行日志](data/trial/rviz_run.log) · [估计轨迹](data/trial/rviz_run.csv)

`./task.sh check-uphill` 在本次存档数据上复查轨迹、调用 PCT 并检查可绕行和完全封堵两种约束。该命令不驱动车辆。原下坡演示用 `./task.sh check` 验证。
