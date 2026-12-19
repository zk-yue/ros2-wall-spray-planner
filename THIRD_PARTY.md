# 第三方来源与许可

ROS 2 包中的模型、描述文件和插件来自下列项目。模型保留原有版权声明，具体范围以各文件和上游许可为准。

| 组件 | 来源 | 本地许可 |
| --- | --- | --- |
| Husky、UR3、夹爪、SRDF | [QualiaT/husky_ur3_simulator](https://github.com/QualiaT/husky_ur3_simulator) | [MIT 与各文件头](ros2_ws/src/wall_sim/assets/licenses/husky_ur3_simulator/LICENSE) |
| Livox Avia 扫描表、多射线计算及网格 | [Livox-SDK/livox_laser_simulation](https://github.com/Livox-SDK/livox_laser_simulation) | [MIT](ros2_ws/src/wall_sim/assets/licenses/livox_laser_simulation-main/LICENSE) |
| D435 描述与网格 | [realsense-ros](https://github.com/IntelRealSense/realsense-ros) | [Apache 2.0](ros2_ws/src/wall_sim/assets/licenses/realsense-ros/LICENSE) |

[仿真包](ros2_ws/src/wall_sim)将引用路径改为包内路径，使用 Gazebo Classic 的 ROS 2 插件和 ros2_control，按原关节比例控制夹爪。Livox 的 [ODE 多射线实现](ros2_ws/src/wall_sim/vendor/livox)与本地 ROS 2 发布器共同构建为 `libwall_livox.so`。房间场景调整了初始相机视角和仿真起始时间。

外部依赖见 [package.xml](ros2_ws/src/wall_sim/package.xml) 与 [pyproject.toml](pyproject.toml)。项目自有代码、点云和没有明确授权的资产尚未指定统一许可证，正式发布前需由权利人确认。
