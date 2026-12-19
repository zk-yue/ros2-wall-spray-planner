<div align="center">

# 移动机械臂墙面喷涂路径规划

[English](README.md) · **简体中文**

**从 Livox 房间点云提取目标墙面，为喷涂与打磨生成二维覆盖路径**

![Python 3.10–3.12](https://img.shields.io/badge/Python-3.10%E2%80%933.12-285782?logo=python&logoColor=white)
![Open3D 0.19](https://img.shields.io/badge/Open3D-0.19-167567)
![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-263750?logo=ros)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo_Classic-11-b65d1b)

[快速开始](#快速开始) · [算法与参数](wall_point_cloud/readme.md) · [ROS 2 仿真](docs/ros2.md) · [开发指南](CONTRIBUTING.md)

<img src="docs/media/coverage.gif" width="900" alt="纵向优先的覆盖规划，依次访问墙面上的 352 个目标格，橙色虚线标出 3 次跨区转移">

**352 个目标格 · 3 次跨区转移 · 15 × 15 像素 / 格**

</div>

青色实线表示相邻目标格之间的路径，橙色虚线表示转移到另一段的起点。门窗位置的深色格不列为喷涂目标。上图由仓库中保存的墙面点云直接生成，进度按已访问目标格计算。

> **使用范围**　输出为图像坐标下的栅格访问顺序。跨区转移只给出两个端点，可能穿过空洞。接入机械臂之前，还需完成坐标标定、喷枪姿态与距离规划、可达性和碰撞检查。项目不会把 CSV 自动发送给机器人。

## 快速开始

离线示例自带点云，无需 ROS、显卡或图形桌面。建议使用 Linux x86-64 和 Python 3.10–3.12。在仓库根目录执行以下命令。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e .
wall-plan plan --gif
```

打开 `outputs/plan/coverage.gif` 查看回放，或用表格软件打开 `outputs/plan/path.csv` 检查每个路径点。也可用 `python -m wall_point_cloud` 替代 `wall-plan`。

<details>
<summary>Ubuntu 缺少 venv、libGL 或 libgomp 时</summary>

```bash
sudo apt-get update
sudo apt-get install python3-venv libgl1 libglib2.0-0 libgomp1
```

</details>

## 从房间点云开始

<div align="center">
<img src="docs/media/extraction.gif" width="900" alt="房间点云旋转至正视图，青色为拟合出的目标墙面，橙色勾勒墙体、门洞和窗洞的边界">
</div>

Livox 采集的 **677,006** 个点先经过 X 方向直通滤波和体素采样，再用 RANSAC 拟合多个平面。算法选择法向与传感器 X 轴最接近平行的平面，投影后提取边界。上图展示了这次拟合得到的墙面和边界。

```bash
# 完整流程，结果写入 outputs/run/
OMP_NUM_THREADS=1 wall-plan run --gif

# 对自己的房间扫描进行规划
wall-plan run --input room.pcd --output outputs/room --gif

# 复用刚提取的墙面，改用横向优先
wall-plan plan --input outputs/run/inlier_cloudToPlane.pcd \
  --direction horizontal --cell-size 12 -o outputs/horizontal --gif
```

| 入口 | 输入 | 本机样例结果 |
| --- | --- | --- |
| `wall-plan plan --gif` | 仓库保存的 13,458 个墙面点 | 352 个目标格，3 次转移 |
| `OMP_NUM_THREADS=1 wall-plan run --gif` | 重新拟合原始房间点云 | 13,485 个墙面点，344 个目标格，3 次转移 |
| `wall-plan extract` | 原始房间点云 | 输出滤波、投影、边界三份 PCD |

两张动图均来自仓库中的仿真数据。历史投影点云和重新拟合的墙面包含不同的点，少量边缘格会随之变化。做回归比较时请使用固定输入的 `plan`。查看每一步的中间结果可在桌面环境加 `--show`。

额外的两份历史房间扫描位于 [data/room.pcd](data/room.pcd) 和 [data/room_1.pcd](data/room_1.pcd)，可用 `wall-plan run --input data/room_1.pcd -o outputs/room_1 --gif` 处理。

## 输出文件

| 文件 | 内容 |
| --- | --- |
| `coverage.png` · `coverage.gif` | 路径预览与可选动画，GIF 需加 `--gif` |
| `path.csv` | 序号、行列、中心像素 `u,v`、转移标记 `transfer` |
| `projection.png` · `mask.png` · `grid.png` | 原始投影、三值掩码、逐格分类结果 |
| `summary.json` | 本次输入、参数、点数或路径统计 |
| `inlier_cloudToPlane.pcd` | 可供下一次 `plan` 直接读取的墙面投影 |

## ROS 2 仿真与点云采集

| Gazebo Classic 11 · Husky + UR3 + Livox Avia | RViz2 · 实时扫描房间与门窗 |
| :---: | :---: |
| ![Gazebo 中的移动机械臂朝向门窗墙](docs/media/ros2-gazebo.png) | ![RViz2 中的机器人和实时 Livox 点云](docs/media/ros2-rviz.png) |

以上截图来自本项目的 **ROS 2 Humble** 仿真。一次静止扫描采集 30 帧，共 673,239 个点。离线算法提取出 13,988 个墙面点，规划出 **342 个目标格、3 次跨区转移**。[查看这次扫描生成的路径动图](docs/media/ros2-coverage.gif)。

按[安装与运行指南](docs/ros2.md)装好依赖后，在仓库根目录打开两个终端。

```bash
# 终端一，首次使用或修改 ROS 2 源码后构建
./scripts/ros2 build
./scripts/ros2 launch wall_sim room.launch.py
```

```bash
# 终端二，等待四个控制器启动后检查实时数据与 MoveIt 规划
./scripts/ros2 run wall_sim verify --camera

# 保持机器人静止，采集新点云并使用快速开始中安装的规划器
out="outputs/ros2/$(date +%Y%m%d-%H%M%S)"
./scripts/ros2 run wall_sim capture --frames 30 --output "$out/room.pcd" &&
  OMP_NUM_THREADS=1 .venv/bin/wall-plan run --input "$out/room.pcd" -o "$out/plan" --gif
```

### 一条命令复现完整流程

装好 [Humble 依赖](docs/ros2.md#安装与构建)和[规划器](#快速开始)后，可跳过上面的手动操作。

```bash
.venv/bin/python scripts/check_ros2.py
```

脚本从源码构建，启动无桌面仿真，检查控制器、传感器和 MoveIt，采集 30 帧点云，关闭仿真并生成路径与动图。每次运行在 `outputs/ros2/check-*/` 保存独立结果。采集开始时间不同，边缘格数可能略有变化。

**支持范围**　机器人环境只支持 ROS 2 Humble。仓库包含房间、机器人模型、Avia 扫描表、插件源码及三份不同的房间扫描。底盘相对移动、里程计、夹爪和雷达接口见[操作示例](docs/ros2.md#底盘和夹爪)。MoveIt 验证只请求一次腕关节运动规划，仿真不会执行喷涂。

## 开发与许可

- [算法参数和旧脚本兼容说明](wall_point_cloud/readme.md) · [测试、动图生成和贡献指南](CONTRIBUTING.md)
- 项目包含第三方模型与插件源码，详见[第三方来源与许可](THIRD_PARTY.md)。仓库自有代码尚未指定统一许可证。
