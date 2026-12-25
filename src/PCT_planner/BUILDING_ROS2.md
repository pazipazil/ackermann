# Building 一楼到二楼规划

本机使用 Ubuntu 22.04、ROS 2 Humble、Python 3.10 和 NVIDIA GPU。代码基于 [rvxfahim/PCT_planner](https://github.com/rvxfahim/PCT_planner/tree/152bfaba7042e6c0ef35f000ca8e341fb4701681)。虚拟环境位于 ~/.venvs/pct，启动脚本会加载 ROS 和 CUDA 运行库。

```bash
cd /home/l/ackermann/src/PCT_planner
./run_building.sh
```

脚本默认在 ROS_DOMAIN_ID=89 下启动一个规划节点，发送两个 /clicked_point，验证新收到的 /pct_path，随后打开 RViz。退出 RViz 会结束该节点。再次启动前先关闭旧实例，也可用 PCT_DOMAIN_ID=90 ./run_building.sh 单独运行。若首次加载没有缓存，节点会对 rsc/pcd/building2_9.pcd 计算分层地图。

手动选点用 `./run_building.sh --manual`。在 RViz 中旋转视角，分别用 Publish Point 点击一楼和二楼的浅蓝色地面。必要时取消勾选 Raw Point Cloud，避免选中遮挡物。每次选点都要重新点工具。绿色球是起点，红色球是终点。手动规划写入 rsc/building2_9_traj.npy，自动验证通过后另存 rsc/building_path.csv。

## 复查

```bash
cd /home/l/ackermann/src/PCT_planner
source pct_env.sh
export ROS_DOMAIN_ID=89
ros2 topic info /pct_path -v
ros2 topic echo /pct_path --once --field header --qos-durability transient_local
```

如需重新生成缓存，在规划节点关闭时执行以下命令。

```bash
cd /home/l/ackermann/src/PCT_planner
source pct_env.sh
cd tomography/scripts
python run_standalone.py --scene Building
```

## 本机验证结果

自动选点为 (-9, 4, 0) 和 (-6, -2, 4.5) 米，对应简化切片 0 和 2。沿 154 个路径点匹配最近的地面，观察到约 0.15 米一级的台阶和 2.25 米高的中间平台，最终到达 4.50 米高的二楼。三维路径长 20.549 米，相邻路径点最大高差 0.085 米，地面采样最大高差 0.152 米。

黄色路径是平滑后的 /pct_path。GPMP 参考高度为 0.1 米，坐标转换额外抬高 0.5 米，因此路径端点高度约为 0.60 米和 5.04 米，红绿球标记的是地面选点。截图见 [building_rviz.png](rsc/building_rviz.png)。

此结果仅验证静态地图跨层规划。Building 默认允许 0.17 米台阶，本路线经过楼梯，未验证阿克曼小车的转弯半径、通过能力或控制跟踪。
