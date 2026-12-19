# ROS 2 仿真与采集

[项目首页](../README.zh-CN.md) · [仿真包](../ros2_ws/src/wall_sim) · [点云算法](../wall_point_cloud/readme.md)

在 Gazebo 中启动配有 UR3、夹爪和 Livox Avia 的 Husky，面对一扇门和两扇窗。RViz2 显示机器人和实时点云。静止采集后，离线规划器从 PCD 提取墙面并输出二维路径。

| Gazebo · 原房间模型 | RViz2 · `/scan/livox` |
| :---: | :---: |
| ![机器人面向门窗](media/ros2-gazebo.png) | ![实时 Livox 点云](media/ros2-rviz.png) |

## 安装与构建

本机已构建时可直接跳到[启动与验证](#启动与验证)。所有命令从仓库根目录执行。ROS 节点使用系统 Python，点云规划器使用[单独的虚拟环境](../README.zh-CN.md#快速开始)。只支持 ROS 2 Humble。

新机器建议使用 **Ubuntu 22.04 x86-64 + ROS 2 Humble**。先按 [ROS 官方二进制包安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)启用 Universe 和 ROS 2 软件源，再安装以下包。为复用原房间、ODE 多射线实现和扫描表，使用已停止维护的 Gazebo Classic 11。新版 Gazebo Sim 无法直接加载这个插件。

```bash
sudo apt-get update
sudo apt-get install build-essential cmake python3-colcon-common-extensions \
  python3-numpy python3-dev python3-yaml gazebo libgazebo-dev ros-humble-rosidl-default-generators \
  ros-humble-ros-base ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-joint-state-broadcaster ros-humble-joint-trajectory-controller \
  ros-humble-diff-drive-controller ros-humble-position-controllers ros-humble-ros2controlcli \
  ros-humble-robot-state-publisher ros-humble-xacro ros-humble-rviz2 \
  ros-humble-sensor-msgs-py ros-humble-tf2-ros-py ros-humble-moveit-ros-move-group \
  ros-humble-moveit-kinematics ros-humble-moveit-planners-ompl \
  ros-humble-moveit-simple-controller-manager ros-humble-moveit-ros-perception \
  ros-humble-moveit-ros-visualization
./scripts/ros2 build
```

模型、SRDF、场景、Avia 数据和插件源码均在 `ros2_ws/src/wall_sim` 内。修改插件、启动文件或配置后重新构建，内存不足时用 `JOBS=1 ./scripts/ros2 build`。

入口加载系统的 `/opt/ros/humble` 和本仓库的 colcon 工作区。安装完 Python 规划器后，可以直接运行以下命令做端到端测试。它使用 ROS 域 79 和 Gazebo 端口 11479，请勿同时启动多个测试实例。

```bash
.venv/bin/python scripts/check_ros2.py
```

输出位于 `outputs/ros2/check-*/`，包含启动日志、验证 JSON、原始 PCD、路径 CSV 和动图。脚本自动关闭仿真。下文说明如何分步运行、观察图形界面和手动控制。

## 启动与验证

**终端一** 启动 Gazebo、控制器、MoveIt 2 和 RViz2。

```bash
./scripts/ros2 launch wall_sim room.launch.py
```

**终端二** 等待 `gripper_controller` 激活后执行检查。

```bash
./scripts/ros2 control list_controllers
./scripts/ros2 run wall_sim verify --camera
```

成功时 `verify` 输出 JSON。它检查仿真时钟、14 个关节位置、四个控制器、传感器、里程计和 `odom → livox_base` 变换，再调用 `/plan_kinematic_path`，请求将 `wrist_3_joint` 减小 0.2 rad。测试不发送运动命令，`arm_execution` 应为 `false`。停止时在终端一按 **Ctrl+C**。

没有图形桌面时，改用下列命令分别在两个终端运行。Gazebo Classic 可能提示无法打开显示器并停用渲染，ODE 射线、仿真时钟和运动规划仍能工作。

```bash
# 终端一
./scripts/ros2 launch wall_sim room.launch.py gui:=false rviz:=false camera:=false

# 终端二
./scripts/ros2 run wall_sim verify
```

四个开关默认均为 `true`。`gui` 控制 Gazebo 客户端，`rviz` 控制 RViz2，`camera` 控制 RGB-D 渲染，`moveit` 控制后台规划服务。只采集时可再加 `moveit:=false`，完整的 `verify` 需要此服务。

## 静止采集与规划

在仿真运行期间保持底盘和机械臂静止。采集器把同一坐标系下时间戳递增的非空帧直接拼接成二进制 XYZ PCD，单位为米，不做运动补偿。默认超时 90 秒，遇到已存在的 PCD 会拒绝覆盖。

```bash
out="outputs/ros2/$(date +%Y%m%d-%H%M%S)"
./scripts/ros2 run wall_sim capture --frames 30 --output "$out/room.pcd" &&
  OMP_NUM_THREADS=1 .venv/bin/wall-plan run --input "$out/room.pcd" -o "$out/plan" --gif
```

打开该目录的 `plan/coverage.gif` 查看访问顺序，`plan/path.csv` 保存二维路径，`plan/summary.json` 记录点数和参数。采集结束后可以关闭仿真再做规划。

实时点云直接使用 `sensor_msgs/msg/PointCloud2`。两个话题 `/scan/livox` 和 `/scan/livox2` 提供相同的 XYZ 数据。为兼容纯文本工具，可在采集命令后加 `--ascii`。用其他点云源时可指定 `--topic`，输入必须包含 XYZ 字段。

## 底盘和夹爪

以下命令仅在本地隔离的 Gazebo 仿真中使用。保持场地空旷，先完成静止采集，再测试运动。移动后需回到原姿态或重新启动仿真才能复现默认扫描。

```bash
# 查看当前位姿、线速度与角速度
./scripts/ros2 topic echo /husky_velocity_controller/odom --once

# 相对于起始车体方向前进 8 cm
./scripts/ros2 service call /relative_move wall_sim/srv/RobotMoveServerOrder "{mode: x, value: 0.08}"

# 夹爪开合，单位为弧度
./scripts/ros2 topic pub --once /rh_p12_rn_position/command std_msgs/msg/Float64 "{data: 0.22}"
./scripts/ros2 topic pub --once /rh_p12_rn_position/command std_msgs/msg/Float64 "{data: 0.0}"
```

| 服务模式 | 单位与动作 |
| --- | --- |
| `x` | 米，正值前进，负值后退 |
| `y` | 米，正值向左。差速底盘通过转向、斜退、回正和前进完成，需预留转向空间 |
| `yaw` | 弧度，正值逆时针，沿最短方向旋转 |

服务用里程计做反馈，返回 `success` 或 `fail`。参数无效、已有任务、数据中断或超时时失败。此接口没有避障能力。夹爪控制范围为 0–1.05 rad。要直接控制速度，可向 `/husky_velocity_controller/cmd_vel_unstamped` 发布 `geometry_msgs/msg/Twist`，不可与相对移动服务同时使用。停止发送后控制器按 0.25 秒超时停车。

## 本机验证记录

实测版本为 Ubuntu 22.04.5、Humble、Gazebo Classic 11.10.2 和 MoveIt 2.5.10。图形模式在 Xvfb 虚拟显示器上使用软件渲染，同时验证了不设置 `DISPLAY` 的无桌面模式。

| 检查 | 观测结果 |
| --- | --- |
| 控制器 | 关节状态广播器、底盘、机械臂、夹爪均为 `active` |
| 运动响应 | 分别请求前进 8 cm、横移 4 cm、转向 0.15 rad，夹爪主关节到达 0.22 rad 后复位 |
| 传感器 | `/scan/livox`、`/scan`、`/imu/data`、`/navsat/fix` 和底盘里程计均收到数据 |
| 相机 | `/h_d435/image_raw` 为 640 × 480 RGB8，`/h_d435/depth/image_raw` 为 640 × 480 32FC1 |
| MoveIt | RRTConnect 多次返回含 10 或 11 个点的关节轨迹，未执行 |
| 本次动图 | 30 帧，673,239 个点，13,988 个墙面点，342 个目标格，3 次跨区转移 |

![从这次 ROS 2 静止扫描生成的墙面覆盖动画](media/ros2-coverage.gif)

Avia 使用原始扫描表的 960,000 个方向，每帧发射 24,000 条射线，只发布量程内的命中点。开始采集时刻不同会影响点数和边缘格。动图记录了离线规划结果，MoveIt 的腕关节测试与这条路径相互独立。

## 运行提示与限制

- 两个终端都使用 `./scripts/ros2`。默认仅在本机通信，`ROS_DOMAIN_ID=78`，Gazebo 主服务为 `http://127.0.0.1:11478`。若手动覆盖环境变量，两个终端需一致。避免与真机共用 ROS 域。
- RViz2 默认显示机器人、地面网格和点云。测试中额外加载 MotionPlanning 面板时 RViz2 退出异常，因此默认关闭该面板。后台 MoveIt 规划服务保持开启，默认配置已验证可正常退出。
- 模型沿用原有 UR3 和夹爪，部分保险杠、机架和导轨缺少碰撞几何。当前结果不能用于判定真机碰撞安全。没有实现喷枪姿态规划、轨迹下发或自动喷涂。
- 当前支持本项目的房间仿真、底盘控制、夹爪、传感器、关节运动规划、点云采集和二维覆盖规划。未集成 Nav2、AR 标记识别、实体 Livox / RealSense 驱动及其他型号的独立雷达仿真。
