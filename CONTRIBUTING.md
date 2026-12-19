# 贡献指南

从仓库根目录建立 Python 3.10–3.12 虚拟环境。开发依赖包含 Ruff、pytest 和检查 ROS 模型所需的 Python 工具。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[dev]'
python -m pip check
ruff check .
ruff format --check .
bash -n scripts/ros2
OMP_NUM_THREADS=1 python -m pytest -q
```

测试包含投影方向、阈值边界、对角并列、稀疏邻域、跨区转移、样例回归、完整 PCD 流程和机器人模型引用。投影样例的掩码、栅格和有序像素坐标与原版本 `d29ce8d` 对照，忽略原绘图循环中长度为零的连线。算法变更如需更新基准，请说明新旧样例差异及原因。

## 提交前检查

1. 改动放在对应模块。点云算法位于 `wall_point_cloud/extraction.py`，规划逻辑位于 `planning.py`，显示与导出分别位于 `render.py` 和 `cli.py`。
2. 为新行为加入回归测试。改动 ROS 节点时，请按 [ROS 2 指南](docs/ros2.md)检查编译、话题类型、帧数和 PCD 输出。模型解析测试不能代替 Gazebo 联调。
3. 新实验结果放入 `outputs/`。避免提交个人路径、虚拟环境、colcon 生成目录、录制包或大体积重复数据。
4. 变更第三方包时保留上游版权说明，记录来源、版本和必要的本地改动。

## 更新首页动图

```bash
OMP_NUM_THREADS=1 python scripts/render_demo.py
```

此命令重建 `docs/media/extraction.gif` 和 `docs/media/coverage.gif`。前者从原始房间点云拟合并以正交视图展示，后者使用保存的历史投影点云。请检查第一帧、最终帧、图例和首页数字是否一致。

修改 ROS 2 仿真后，执行 `.venv/bin/python scripts/check_ros2.py` 和[带相机验证](docs/ros2.md)，检查退出日志。用新采集的点云运行完整流程，核对目标格数、跨区转移次数和门窗位置。若更新 `docs/media/ros2-coverage.gif`，请同步更新两份文档中的实测统计。
