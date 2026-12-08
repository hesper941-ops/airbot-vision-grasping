# AIRBOT Play 与 Orbbec RGB-D 视觉抓取

面向 AIRBOT Play 的 ROS 2 Humble 视觉抓取工程。Orbbec 相机提供彩色图与深度图，OpenCV 检测节点将目标像素反投影为三维点。抓取任务使用手眼变换后的目标，在机械臂基座坐标系中组织分阶段动作。

## 系统架构

```text
Orbbec RGB-D → duck_detector_node → /duck_position
             → camera_to_base_transform.py → /visual_target_base
             → grasp_task_open_loop → arm_executor_node → AIRBOT Play
```

| 模块 | 职责 |
| --- | --- |
| [视觉检测](Orbbec_ws/src/detector) | C++ / OpenCV 检测与深度反投影。主链路使用鸭子检测节点，另有苹果和盒子检测入口。 |
| [手眼标定与坐标变换](hand_to_eye) | 提供采集、求解与验证脚本。运行时结合相机到末端的标定和实时末端位姿，把目标转换至 `base_link`。 |
| [任务与执行](robot_ws/src) | 开环抓取状态机组织预抓取、下降、夹取、抬升与异常恢复。执行器统一持有 SDK 连接，发布状态并检查指令。 |

主启动入口为 `open_loop_grasp.launch.py`。仓库另有 [视觉伺服试验入口](robot_ws/src/robot_bringup/launch/visual_servo_grasp.launch.py)。抓取效果需结合相机对齐、手眼外参和机械臂工作空间进行实机验证。

## 构建与运行

准备 Ubuntu、ROS 2 Humble、colcon、OpenCV/CvBridge、Orbbec ROS 2 驱动（`orbbec_camera`）以及 AIRBOT Python SDK（`airbot_py`）和 AIRBOT 服务。从仓库根目录执行。

```bash
source /opt/ros/humble/setup.bash
(cd Orbbec_ws && colcon build --symlink-install --packages-select detector)
(cd robot_ws && colcon build --symlink-install)
```

按下列顺序在各终端启动。Orbbec 驱动安装在独立工作区时，先加载该工作区。检查颜色与深度图的像素对齐，并为本机部署配置相机外参、机械臂工作空间和 CAN 接口。

1. 按设备配置启动 AIRBOT 服务。仓库示例为 `sudo airbot_server -i can1 -p 50001`。
2. 加载 `Orbbec_ws/install/setup.bash`，在不同终端分别运行 `ros2 launch orbbec_camera gemini2.launch.py` 和 `ros2 run detector duck_detector_node`。
3. 加载 `robot_ws/install/setup.bash`，运行 `ros2 launch robot_bringup open_loop_grasp.launch.py`。
4. 在另一个终端加载 `robot_ws/install/setup.bash`，从仓库根目录运行 `python3 hand_to_eye/camera_to_base_transform.py`。任务收到有效目标后可触发机械臂动作。

抓取运行期间由 `arm_executor_node` 独占 SDK 连接。联调时依次检查 `/duck_position`、`/robot_arm/end_pose`、`/visual_target_base`、`/robot_arm/joint_state` 和 `/robot_arm/executor_status`。

详见 [相机与话题](Orbbec_ws/README.md)、[手眼配置](hand_to_eye/README.md) 和 [执行器与故障定位](robot_ws/README.md)。
