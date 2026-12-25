# Gazebo 阿克曼小车的 LightNav-0.5 导航

Gazebo 发布 RGB 帧。LightNav-0.5 根据画面和指令返回相对航点。ROS 2 桥接节点使用图像时间戳对应的 TF，将航点转成地图坐标。Nav2 的 Smac Hybrid-A* 和 MPPI Ackermann 负责规划、避障和底盘控制。

## 启动模型服务

在有可用 CUDA 的主机上安装 LightNav-0.5。模型服务可以和仿真运行在同一台机器，也可以在局域网的另一台机器运行。模型权重与服务安装在独立 Python 环境中。 [官方代码和运行要求](https://github.com/lightorigins/LightNav-0.5) · [模型权重](https://huggingface.co/LightOriginsHQ/LightNav-0.5)

```bash
git clone https://github.com/lightorigins/LightNav-0.5.git
cd LightNav-0.5
python3.11 -m venv .venv
source .venv/bin/activate
pip install -e '.[vllm,video]' huggingface_hub
hf download LightOriginsHQ/LightNav-0.5 --local-dir checkpoints/LightNav-0.5
PORT=8050 lightnav-serve --task vlnce --model_path checkpoints/LightNav-0.5
```

## 启动仿真并发送指令

在 ROS 2 Humble 主机的系统 Python 环境中运行。桥接节点依赖 `python3-websocket`。

```bash
sudo apt install python3-websocket
cd /home/l/ackermann
source /opt/ros/humble/setup.bash
colcon build --packages-select ackermann_robot ackermann_navigation2
source install/setup.bash
ros2 launch ackermann_navigation2 lightnav_sim.launch.py
```

另一个终端加载同一工作空间，在 Gazebo 和 Nav2 启动后发送指令。

```bash
source /home/l/ackermann/install/setup.bash
ros2 topic pub --once /lightnav/instruction std_msgs/msg/String '{data: "Go to the red door and stop in front of it."}'
```

在 Gazebo 观察小车，也可以用 `ros2 topic echo /lightnav/status` 查看分段完成、模型停车和失败信息。指令改成 `Go to the blue door and stop in front of it.` 可以测试另一扇门。向同一话题发布空字符串可取消当前任务。模型要求停车后，仍需用仿真中的实际停车位置判断是否到达正确的门。

跨主机运行时，启动参数可设为 `server_url:=ws://<GPU主机地址>:8050`。默认 RGB 话题为 `/depth_camera/image_raw`，可通过 `camera_topic` 覆盖。若换用自定义场景，同时指定 `world` 和对应的 `map`，并将定位初始位姿设为场景中的小车出生位姿。

首版按段推进，每完成一个 Nav2 目标后读取新画面并再次推理。模型输出只有原地旋转、没有可用位移时，桥接节点会报告失败，阿克曼底盘需要带位移的转弯。
