# 三层停车场自主导航

可从一层中心出发，选择一至三层的停车目标。下图展示三个固定实验，均在二层转向并切换坡道，最后停在三层中心。起点和终点的平面坐标都是 (0, 0)，高度分别为 0 和 4.7032 米。路线跟踪、验收均以后轴中心为参考。三个场景都全程前进行驶，折返通过掉头完成。

![分层实测轨迹](results.png)

## 在本机运行

使用现有 ROS 2 Humble、Gazebo Classic 11、已安装的 ackermann_robot、PCT 原生库、CUDA 和 ~/.venvs/pct。使用 GPU 激光雷达，需要可用的图形环境。默认 ROS 域为 94，Gazebo 端口为 11694。每条命令都会重新规划、启动一台小车、记录轨迹并验收，结束后关闭本次仿真。可单独运行任一场景。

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

自选目标保存在本次运行目录的 `goal.json`。一层目标直接用 Hybrid A* 搜索，二层和三层目标先用 PCT 选择坡道。如果跨层候选路线高度异常，程序会尝试用目标楼层中心重新选坡，最终停车点和朝向仍使用你的输入。自选模式按所选楼层检查坡道数量、终点和停车朝向，不要求完成固定测试中的折返动作。

### 运行固定场景

```bash
cd ~/ackermann/src/parking_garage/three_floor
./run.sh turns
./run.sh cross
./run.sh crate
```

- **turns** 让 PCT 在 0.25 米栅格上从一层搜索到三层。本机选中两条北侧坡道，在二层先掉头向西，再掉头向东。
- **cross** 使用 0.30 米栅格，在 PCT 代价图中关闭南侧坡道（1F–2F）和北侧坡道（2F–3F）的中段，测试指定通行限制下的换坡。小车由北侧上二层，横穿车库，从南侧上三层。限制只施加于规划器，场景网格保持原样。
- **crate** 沿用 turns 的规划，在 Gazebo 一层加入未写入地图的 0.55 × 0.62 × 0.76 米箱子。出发前扫描前方约 6.7 米的路线，识别地图外的点簇并重新搜索。箱子坐标只供仿真布置和独立验收使用，控制端从雷达估计位置。

加上 `GUI=true` 可查看 Gazebo，例如 `GUI=true ./run.sh cross`。终端会打印运行目录。另开终端进入本目录，用 `./preview.sh runs/目录名` 查看白色规划轨迹和橙色实测轨迹。该命令在实验完成后也能显示整条轨迹，使用独立 ROS 域 92。只执行 `./preview.sh` 查看默认 PCT 原始候选线。

## 规划、控制和验收

1. `validate.py` 从 EasyNav 的 697553 点地图构建 PCT 分层代价图。`terrain.py` 从 DAE 三角面提取四个坡道，再根据 PCT 路径的位置和高度核对坡道及楼层顺序。原始 PCT 路径只用于选择跨层通道。
2. `hybrid.py` 在各层按位置和航向搜索，以前进圆弧、直线和 Dubins 切线连接坡道。楼层栅格分辨率 5 厘米，三个圆覆盖车身。`route.py` 拼接坡道、平滑并复查曲率、楼层净空和坡道支撑。车辆理论最小半径约 1.29 米。仿真急弯有转向不足，搜索半径取 2.32 米，平滑后实测规划最小半径约 2.28 米。
3. `drive.py` 从已知起点出发，以 IMU、轮速和点到平面 ICP 定位。通常采用 8 米内点云，三层开阔区扩大到 22 米。Pure Pursuit 在局部进度窗口内选目标，前视约 0.75 米，弯道降速，转向补偿后按车辆极限限幅。行驶中前方被挡会停车，短时清空可继续，停滞超过 10 秒退出。暂未实现行驶中动态绕行、倒车或途中切换目标。
4. `audit.py` 单独读取 Gazebo 模型位姿。`verify.py` 核对起点、位姿连续性、两条坡道、二层航向变化、终点和停车稳定性。平面误差须小于 25 厘米，高度误差小于 10 厘米，航向误差小于 20 度。箱子间距通过圆形包络估算。模型位姿不参与控制。

每次运行保留 `drive.csv`、`tracking.csv`、`truth.csv` 和 `report.json`。CSV 中时间为主机单调时钟。重规划时另存 `original.csv`。验证失败会返回非零状态。

```bash
source env.sh
python test_route.py
python verify.py runs/turns
```

`./scene.sh` 仅查看车库。`./test.sh` 和 `./test.sh --cross` 仅执行 PCT 搜索。不要把原始候选线直接交给控制器。

## 场景来源

[原始模型](https://github.com/juanscelyg/parking-garage-world)由 Juan Sebastián Cely Gutierrez 基于 michaelwjl 的模型制作，许可见 parking_garage/LICENSE。[网格和点云](https://github.com/EasyNavigation/easynav_playgrounds/tree/e50bde2df22004f6eb231932fc6b5d4c321b8818/playground_summit/easynav_playground_summit_worlds)来自 EasyNav。three.world 使用 ODE，步长 1 毫秒，网格下移 0.078 米与点云对齐。三层实验复用已有点云，没有重新运行 Cartographer 建图。

## 本机验收记录

| 场景 | 实测里程 | 终点平面误差 | 航向误差 | 记录 |
| --- | ---: | ---: | ---: | --- |
| 同侧折返 | 106.25 m | 11.3 cm | +9.4° | [首次通过](runs/turns/report.json) |
| 同侧折返复测 | 106.24 m | 11.6 cm | +9.4° | [复测](runs/20261225-203557-turns/report.json) |
| 同侧折返追加测试 | 106.26 m | 10.1 cm | +9.7° | [追加记录](runs/20261225-205538-turns/report.json) |
| 对侧换坡 | 101.85 m | 9.9 cm | −11.9° | [复测](runs/20261225-203649-cross/report.json) |
| 临时障碍 | 107.52 m | 11.2 cm | +9.5° | [绕行](runs/crate/report.json) |

早期 1.83 米搜索半径在二层弯道触发偏差保护。加大半径并补偿转向后，同侧路线三次通过。换坡首轮在三层空旷区出现定位漂移，[停车偏差 30.5 厘米](runs/cross/report.json)，未通过。扩展三层点云匹配范围后换坡复测通过。图中的同侧与箱子组记录采集于扩大匹配范围之前。箱子组估算最小间距为 0.69 米。图表按下列命令生成。

```bash
source env.sh
python plot_runs.py runs/20261225-203557-turns runs/20261225-203649-cross runs/crate
```
