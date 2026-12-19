<div align="center">

# ROS 2 Wall Spray Planner

**English** · [简体中文](README.zh-CN.md)

**Turn a Livox room scan into a 2D coverage path for wall spraying or sanding.**

![Python 3.10–3.12](https://img.shields.io/badge/Python-3.10%E2%80%933.12-285782?logo=python&logoColor=white)
![Open3D 0.19](https://img.shields.io/badge/Open3D-0.19-167567)
![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-263750?logo=ros)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo_Classic-11-b65d1b)

[Quick start](#quick-start) · [Wall extraction](#extract-a-wall-from-a-room-scan) · [ROS 2 simulation](#ros-2-simulation) · [Output files](#output-files)

<img src="docs/media/coverage.gif" width="900" alt="A vertical sweep visits 352 wall cells around a doorway and two windows. Orange dashed lines mark three transfers.">

**352 target cells · 3 transfers · 15 × 15 pixels per cell**

</div>

The planner visits the wall cells in cyan, leaving door and window openings out of the target area. Orange dashed lines connect the end of one sweep to the start of the next. The animation uses the bundled wall projection and shows progress as a fraction of target cells visited.

> **Before using a robot**
> The CSV gives the visit order in image coordinates. A transfer specifies only its endpoints and may cross an opening. Robot execution still requires calibration, tool orientation and standoff planning, reachability checks, and collision checks. The planner never sends the CSV to a robot.

## Quick start

The offline demo includes sample point clouds and runs without ROS, a GPU, or a graphical desktop. Use Python 3.10–3.12 on Linux x86-64. Run these commands from the repository root.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e .
wall-plan plan --gif
```

Open `outputs/plan/coverage.gif` to watch the sweep or inspect each waypoint in `outputs/plan/path.csv`. You can also invoke the CLI with `python -m wall_point_cloud`.

<details>
<summary>Ubuntu dependencies for venv, libGL, and libgomp</summary>

```bash
sudo apt-get update
sudo apt-get install python3-venv libgl1 libglib2.0-0 libgomp1
```

</details>

## Extract a wall from a room scan

<div align="center">
<img src="docs/media/extraction.gif" width="900" alt="A room scan rotates to a front view. Cyan highlights the fitted wall and orange traces its edges and openings.">
</div>

The bundled Livox scan contains **677,006 points**. The pipeline filters points along the sensor’s X axis, downsamples them on a voxel grid, and fits planes with RANSAC. It selects the plane whose normal is most closely aligned with the X axis, projects the wall points onto that plane, and traces the boundaries.

```bash
# Extract the wall and plan a path from the bundled room scan
OMP_NUM_THREADS=1 wall-plan run --gif

# Process your own room scan
wall-plan run --input room.pcd --output outputs/room --gif

# Reuse the extracted wall for a horizontal sweep with smaller cells
wall-plan plan --input outputs/run/inlier_cloudToPlane.pcd \
  --direction horizontal --cell-size 12 -o outputs/horizontal --gif
```

| Command | Input | Sample result |
| --- | --- | --- |
| `wall-plan plan --gif` | Bundled projection of 13,458 wall points | 352 target cells, 3 transfers |
| `OMP_NUM_THREADS=1 wall-plan run --gif` | Bundled room scan | 13,485 wall points, 344 target cells, 3 transfers |
| `wall-plan extract` | Bundled room scan | Filtered, projected, and boundary point clouds in PCD format |

Both animations use simulated data in this repository. Refitting the wall can change which points fall near its edges and which cells count as targets. For regression checks, use `plan` with the fixed projection. On a graphical desktop, add `--show` to inspect intermediate results.

Two more scans are available in [data/room.pcd](data/room.pcd) and [data/room_1.pcd](data/room_1.pcd). Try `wall-plan run --input data/room_1.pcd -o outputs/room_1 --gif`.

## Output files

| File | Contents |
| --- | --- |
| `coverage.png` · `coverage.gif` | Path preview and optional animation generated with `--gif` |
| `path.csv` | Visit index, row, column, center pixel `u,v`, and `transfer` flag |
| `projection.png` · `mask.png` · `grid.png` | Wall projection, three-level mask, and cell classifications |
| `summary.json` | Input, parameters, point counts, and path statistics for the selected command |
| `inlier_cloudToPlane.pcd` | Projected wall points for reuse with `plan` |

## ROS 2 simulation

| Gazebo Classic 11 · Husky + UR3 + Livox Avia | RViz2 · Live room scan |
| :---: | :---: |
| ![Husky and UR3 facing a wall with a door and two windows in Gazebo](docs/media/ros2-gazebo.png) | ![Robot model and live Livox point cloud in RViz2](docs/media/ros2-rviz.png) |

In the **ROS 2 Humble** simulation shown above, the stationary robot collected 673,239 points over 30 frames. The planner extracted 13,988 wall points and generated a path with **342 target cells and 3 transfers**. [Watch the resulting coverage animation](docs/media/ros2-coverage.gif).

### Install the simulation dependencies

Use Ubuntu 22.04 x86-64 and follow the [ROS 2 Humble installation guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) to enable the Ubuntu Universe and ROS 2 repositories. The Livox plugin uses Gazebo Classic 11, which has reached end of life and is incompatible with Gazebo Sim.

<details>
<summary>Show Ubuntu packages for Gazebo, ros2_control, MoveIt 2, and RViz2</summary>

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
```

</details>

### Run the full pipeline with one command

After installing the simulation dependencies and the [Python planner](#quick-start), run the following command from the repository root.

```bash
.venv/bin/python scripts/check_ros2.py
```

The script builds the ROS 2 package, launches a headless simulation, checks the controllers, sensors, and MoveIt, and captures 30 frames. It then shuts down the simulation, plans the path, and saves the results in a new `outputs/ros2/check-*/` directory. Scan timing can slightly change the cells along wall edges.

### Inspect the simulation interactively

Open two terminals in the repository root. In the first, build the package on first use and after changing the ROS 2 source or configuration, then launch Gazebo and RViz2.

```bash
./scripts/ros2 build
./scripts/ros2 launch wall_sim room.launch.py
```

In the second terminal, wait for all four controllers to become active. Check the live data and MoveIt planning service, then keep the robot stationary during capture.

```bash
./scripts/ros2 run wall_sim verify --camera

out="outputs/ros2/$(date +%Y%m%d-%H%M%S)"
./scripts/ros2 run wall_sim capture --frames 30 --output "$out/room.pcd" &&
  OMP_NUM_THREADS=1 .venv/bin/wall-plan run --input "$out/room.pcd" -o "$out/plan" --gif
```

Press **Ctrl+C** in the first terminal to stop the simulation. The MoveIt check requests a wrist motion plan without executing it. The simulation does not perform automatic spraying.

The simulation supports ROS 2 Humble only. This repository includes the room, robot models, Avia scan pattern, plugin source, and three distinct room scans.

## Documentation and licensing

The detailed guides are available in Simplified Chinese.

- [Algorithms, parameters, and compatibility with the original scripts](wall_point_cloud/readme.md)
- [ROS 2 setup, LiDAR capture, odometry, base motion, and gripper control](docs/ros2.md)
- [Tests, demo generation, and contribution guidelines](CONTRIBUTING.md)

See [third-party credits and licenses](THIRD_PARTY.md) for the bundled models and plugin source. The project’s own code has no repository-wide license yet.
