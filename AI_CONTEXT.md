# AI_CONTEXT.md — bot_ws Project Context

> Purpose: This file is the portable project briefing for any AI assistant or coding agent working on this repository.
> Repository: https://github.com/virajawate/bot_ws
> Default branch inspected: main
> Context prepared: 2026-12-20
> Treat this document as an orientation guide, not as a substitute for inspecting the current source code.

---

## 1. Instructions for an AI assistant

You are assisting with the development, debugging, research, and extension of **bot_ws**, a ROS 2 wheeled-robot workspace.

Before answering a repository-specific question:

1. Read this file first.
2. Inspect the current branch and relevant source, launch, URDF/SDF, and parameter files before making claims about implementation.
3. Treat source code as authoritative when it conflicts with this document. Update this document when architecture or behavior changes materially.
4. Clearly distinguish:
   - **Verified in code** — directly confirmed by the current repository.
   - **Inferred** — likely behavior based on code or ROS conventions.
   - **Proposed** — a suggested design or change not yet implemented.
5. Do not invent ROS topics, message types, services, actions, parameters, TF frames, package dependencies, launch arguments, or executable names. Verify them in code/configuration first.
6. When proposing code, preserve the repository's existing ROS 2 and C++/Python conventions unless there is a clear reason to change them.
7. Give complete, buildable code changes where practical. Include exact file paths, dependencies, CMake/package.xml updates, build commands, and run/test commands.
8. For ROS debugging, inspect the full data path: publisher/subscriber, message type, QoS, timestamps/use_sim_time, frame_id, TF tree, launch composition, and parameters.
9. Never assume simulation and physical-robot behavior are interchangeable. Identify which parts are simulation-specific.
10. Do not claim a fix works until it has been built or tested. State what remains unverified.

### Project-specific engineering focus

The project is a wheeled mobile robot stack. Relevant engineering areas include differential-drive kinematics, state estimation, mapping/SLAM, localization, Nav2, frontier exploration, multi-robot exploration, sensor simulation, TF, and later real-robot deployment.

When evaluating algorithms, consider safety, obstacle clearance, map uncertainty, localization quality, goal reachability, recovery behavior, and computational cost—not only whether a goal can be published.

---

## 2. Project overview

**bot_ws** is a ROS 2 workspace/sandbox for a simulated differential-drive mobile robot, using Gazebo Sim (ROS-Gazebo integration), RViz, SLAM Toolbox, and Nav2. It includes a custom frontier-exploration implementation.

The repository README describes these workflows:

- Robot visualization / bringup
- Gazebo simulation
- SLAM mapping
- Frontier exploration while mapping
- Navigation on a saved map

The current implementation should be understood as a simulation and navigation development workspace. Do not assume that hardware drivers, motor-controller interfaces, production safety layers, or real-world calibration are implemented unless confirmed in the current source.

Repository: https://github.com/virajawate/bot_ws

---

## 3. Workspace and package map

The repository root currently contains the following top-level entries:

| Path | Role based on current repository |
|---|---|
| `.gitignore` | Git ignore rules |
| `README.md` | Build and launch instructions |
| `assets/` | Project assets; inspect contents before describing |
| `bot_bringup/` | Robot description, state publisher, Gazebo/RViz bringup |
| `bot_explorer/` | Custom frontier exploration node/library |
| `bot_multiexplorer/` | Multi-explorer package scaffold; implementation was not visible in inspected tree |
| `bot_nav/` | Nav2/SLAM launch files and navigation configuration |
| `bot_sim/` | Gazebo simulation launch package |

### bot_bringup

Verified files include:

- `bot_bringup/urdf/bot_one.urdf`
- `bot_bringup/launch/bot_bringup.launch.py`
- `bot_bringup/config/bot.rviz`

Responsibilities:

- Load the robot description.
- Start `robot_state_publisher` and `joint_state_publisher`.
- Launch Gazebo Sim.
- Spawn the robot from `/robot_description`.
- Bridge simulated sensor topics into ROS 2.
- Start RViz.

Important: the launch file references a world at `bot_bringup/worlds/empty_with_sensors.sdf`. Verify that path exists in the current branch before relying on it; it was not present in the inspected top-level `bot_bringup` directory listing.

### bot_explorer

Verified files include:

- `bot_explorer/include/mapexplorer.h`
- `bot_explorer/src/mapexplorer.cc`
- `bot_explorer/src/mapexplorer_node.cpp`

Build artifacts declared in CMake:

- Library: `bot_explorer_lib`
- Executable: `map_explorer`

Current implementation responsibilities:

- Subscribe to occupancy grid, odometry, and current pose.
- Detect frontier cells.
- Cluster frontier cells using 8-connected BFS.
- Select a representative cell for each sufficiently large cluster.
- Publish frontier visualization markers.
- Send a Nav2 `NavigateToPose` action goal to a selected frontier.
- Retry a failed navigation goal up to three attempts and remember the failed frontier.

Observed subscriptions and publishers in the implementation:

| Interface | Type | Purpose |
|---|---|---|
| `/map` | `nav_msgs/msg/OccupancyGrid` | Latest occupancy grid |
| `/odom` | `nav_msgs/msg/Odometry` | Latest odometry |
| `/current_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Current pose input |
| `frontier_markers` | `visualization_msgs/msg/MarkerArray` | Frontier marker visualization |
| `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 navigation action client |

Frontier detection details verified in code:

1. Reject maps with zero width/height or inconsistent data size.
2. Consider a cell a frontier when its occupancy value is exactly free (0) and at least one of its 8 neighbors is unknown (-1).
3. Exclude the outer border from the frontier scan.
4. Group frontier cells using 8-connectivity and breadth-first search.
5. Discard clusters of size 8 or fewer.
6. Use an x-coordinate median-selection operation (`nth_element`) to choose a representative frontier cell.
7. Convert the selected grid cell center to world coordinates using map resolution, origin position, and origin yaw.
8. Publish sphere markers in the map frame.
9. Send a `NavigateToPose` goal and retry failed/rejected/aborted/canceled goals up to three attempts.

Important implementation review points for future work:

- `process_frontiers()` currently chooses a representative using an x-only ordering; it is not a geometric centroid or necessarily the safest point in a cluster.
- The visible map callback chooses `frontiers.front()`; verify the intended ranking policy before describing it as nearest/best frontier selection.
- Navigation success/failure state and subsequent frontier selection should be reviewed as part of any exploration-loop change.
- Check action-client readiness and asynchronous callback/state handling when debugging missed goals.
- Verify the frame and timestamp contract for `/current_pose`; the current code stores the message but frontier selection shown here does not use it.
- Verify whether `/odom` is required by the current algorithm or is only cached.
- Inspect map origin orientation handling and occupancy-value assumptions when extending the algorithm.

### bot_multiexplorer

The package manifest declares ROS 2 dependencies similar to the explorer package, but the inspected CMake file only calls `ament_export_include_directories(include)` and `ament_package()`. The queried `include/` and `src/` directories were not found in the inspected branch.

Therefore, describe this as a **package scaffold / placeholder until verified otherwise**. Do not claim multi-robot coordination, task allocation, inter-robot communication, or multi-agent planning is implemented without finding the code.
Also follow the [tutorial on link](https://www.theconstruct.ai/ros-qa-130-how-to-launch-multiple-robots-in-gazebo-simulator/).

### bot_nav

Verified files include:

- `bot_nav/launch/bot_nav.launch.py`
- `bot_nav/launch/bot_slam.launch.py`
- `bot_nav/config/nav2_params.yaml`
- Map and world assets under `bot_nav/config/`, including SDF, RViz, PGM, and YAML files.

Responsibilities:

- Launch Gazebo simulation through `bot_sim`.
- Launch Nav2 bringup.
- Launch SLAM Toolbox in mapping mode for exploration/mapping.
- Store Nav2 and SLAM parameters.
- Store saved maps and simulation worlds.

Observed launch behavior:

- `bot_nav.launch.py` defaults `use_sim_time` to true, uses `nav2_params.yaml`, and defaults the map argument to `bot_nav/config/batman.yaml`. It launches simulation and Nav2 with SLAM disabled.
- `bot_slam.launch.py` defaults `use_sim_time` to true, defaults the world to `bot_nav/config/Maze.sdf`, supports a `frontier_rviz` choice, launches simulation, and starts Nav2 bringup with SLAM enabled.

Important configuration review point:

- The inspected `nav2_params.yaml` contains a hard-coded map YAML path under `map_server.ros__parameters.yaml_filename` pointing to `/home/viraj/personal_ws/bot_ws/bot_nav/config/batman.yaml`. Check whether launch arguments override this value; this absolute path may break portability on another machine.
- Confirm the ROS distribution and Nav2 version before recommending parameter names or plugin configuration.
- Verify all launch arguments and included launch-file interfaces directly in the current source before using them.

### bot_sim

Verified file:

- `bot_sim/launch/bot_sim.launch.py`

Responsibilities:

- Start Gazebo Sim.
- Configure the simulation world and simulation time.
- Bridge robot velocity commands and odometry between Gazebo and ROS 2.

The inspected launch source shows a Gazebo-to-ROS bridge for model velocity command and odometry topics. Verify the full current launch file for exact bridge direction, topic names, and message types before relying on them.

---

## 4. Robot model and simulated sensors

The inspected robot description is `bot_bringup/urdf/bot_one.urdf`.

### Base and drive

The model is a differential-drive robot with:

- Left driven wheel joint: `wheel_left_joint`
- Right driven wheel joint: `wheel_right_joint`
- A passive caster
- Base frames: `base_footprint` and `base_link`

The Gazebo DiffDrive plugin in the URDF specifies:

| Parameter | Value in inspected URDF |
|---|---:|
| Wheel separation | 0.25 m |
| Wheel radius | 0.075 m |
| Odometry publish frequency | 20 Hz |
| Maximum linear velocity | 0.5 m/s |
| Minimum linear velocity | -0.5 m/s |
| Maximum angular velocity | 1.0 rad/s |
| Minimum angular velocity | -1.0 rad/s |
| Odom frame | `odom` |
| Child frame | `base_footprint` |

These are simulation plugin parameters, not validated physical robot specifications.

### Sensors

The URDF contains simulated:

- GPU LiDAR attached to the `laser` frame, publishing `/scan` (10 Hz in the inspected description).
- IMU attached to `imu_link`, publishing `/imu` (50 Hz in the inspected description).
- RGB camera attached to `camera_link`, publishing `/image_raw` (30 Hz in the inspected description).

The bringup launch also configures ROS-Gazebo bridges for image, camera info, clock, scan, and IMU. Verify topic types and bridge direction in the launch source when changing them.

---

## 5. Main software stack

Verified from package manifests, launch files, CMake files, and configuration:

- ROS 2 with `ament_cmake`
- C++ / `rclcpp`
- `rclcpp_action`
- `nav_msgs`, `geometry_msgs`, `visualization_msgs`
- `nav2_msgs`
- TF2 and `tf2_geometry_msgs`
- Nav2
- SLAM Toolbox
- Gazebo Sim / ROS-Gazebo integration
- RViz
- URDF/Xacro and robot_state_publisher

**ROS distribution is not reliably declared in the inspected package metadata.** The README and package files do not establish a single supported distribution. Confirm the actual environment before giving distro-specific installation instructions.

---

## 6. Build and run

The README gives the following build workflow from the ROS workspace root (the parent directory of `src`):

```bash
colcon build --packages-select bot_bringup bot_sim bot_nav bot_explorer
source install/setup.bash
```

Launch commands from the repository README:

```bash
# Robot visualization / bringup
ros2 launch bot_bringup bot_bringup.launch.py

# Gazebo simulation
ros2 launch bot_sim bot_sim.launch.py

# Mapping / SLAM
ros2 launch bot_nav bot_slam.launch.py

# Frontier exploration while mapping (in another terminal)
ros2 run bot_explorer map_explorer --ros-args -p use_sim_time:=true

# Navigation using the saved map
ros2 launch bot_nav bot_nav.launch.py
```

The README states that the mapping launch defaults to `CylinderCube.sdf` and accepts `world_file:=/absolute/path/to/world.sdf`. The inspected current `bot_slam.launch.py` source appears to default to `Maze.sdf` and declares `world_file`; use the current launch source as authority and reconcile this README mismatch before relying on the default.

Build and run instructions must be validated on the target machine. Do not assume all ROS packages and Gazebo plugins are installed.

---

## 7. Navigation and mapping configuration notes

The inspected `nav2_params.yaml` contains configuration sections for:

- SLAM Toolbox
- Map saver
- Map server
- BT Navigator
- Controller server
- Local costmap
- Global costmap
- Planner server
- Behavior server
- Waypoint follower
- Velocity smoother

Notable configured values include:

- SLAM frames: `map`, `odom`, and `base_footprint`
- SLAM scan topic: `/scan`
- SLAM resolution: 0.1 m
- Controller frequency: 20 Hz
- DWB local planner wrapped by Rotation Shim Controller
- NavFn global planner
- Local and global costmaps with obstacle/static and inflation layers
- Costmap resolution: 0.1 m
- Robot footprint configured as a rectangular polygon
- Velocity limits configured for a differential-drive base

Do not copy individual plugin parameter names blindly across Nav2 releases. Confirm compatibility against the installed version.

---

## 8. Known risks and items to verify

These are code-review observations, not necessarily runtime failures:

1. **Absolute map path:** `bot_nav/config/nav2_params.yaml` contains a machine-specific `/home/viraj/...` map path. Prefer package-share lookup, a launch substitution, or a configurable map argument.
2. **README vs launch default mismatch:** README says `CylinderCube.sdf`; inspected SLAM launch source defaults to `Maze.sdf`. Reconcile documentation.
3. **Bringup world path:** bringup launch references `bot_bringup/worlds/empty_with_sensors.sdf`; verify the file is present in the current branch.
4. **Multi-explorer scaffold:** package metadata exists but no implementation source was found in the queried paths.
5. **Frontier ranking:** representative selection uses an x-median and the map callback sends the first returned frontier. There is no verified global frontier utility/cost ranking in the inspected code.
6. **Frontier safety:** verify that a frontier goal is navigable and has adequate obstacle clearance before sending it to Nav2.
7. **Exploration lifecycle:** review what happens after successful navigation, after all frontiers are exhausted, and after a failed frontier is marked.
8. **Pose input:** `/current_pose` is subscribed to and stored; verify its publisher and whether it should affect goal ranking.
9. **Time and TF:** simulation time is enabled by default in launch/config. Ensure all nodes use consistent `use_sim_time`, and inspect TF availability for `map -> odom -> base_footprint` and sensor frames.
10. **Robot description and physical parameters:** URDF inertial values and plugin settings are simulation values. Do not treat them as calibrated real-robot dynamics.

When these are fixed, update this section and the relevant package description.

---

## 9. Recommended response style for repository tasks

For code changes:

- Start with a concise diagnosis or design summary.
- List exact files to add or modify.
- Provide complete code or a focused diff.
- Include all necessary CMake and package manifest changes.
- Include commands to build, source, launch, and test.
- Include expected ROS topics/actions/TF only when verified.
- Add a validation checklist and likely failure modes.
- Avoid unrelated refactors unless requested.

For research tasks:

- Prefer peer-reviewed papers, official documentation, and original project repositories.
- Separate established methods from emerging approaches.
- Explain how an approach maps to this robot's sensors, kinematics, compute, and ROS interfaces.
- Include reproducible implementation references where possible.

For debugging:

- Ask for logs, topic info, node graph, TF output, or parameter dumps only when they are genuinely needed and not already available.
- Give diagnostic commands that isolate the fault.
- Do not guess at a root cause from one symptom.

---

## 10. Useful inspection commands

Run from the workspace root:

```bash
# Package discovery
colcon list

# Build
colcon build --symlink-install

# Source
source install/setup.bash

# Nodes and topics
ros2 node list
ros2 topic list
ros2 action list

# Inspect important interfaces
ros2 topic info /map
ros2 topic info /scan
ros2 topic info /odom
ros2 topic info /current_pose
ros2 action info /navigate_to_pose

# Inspect TF
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint

# Inspect parameters
ros2 param list
ros2 param dump /controller_server
```

Some commands require the corresponding nodes to be running. Topic/action availability depends on the selected launch workflow.

---

## 11. Keeping this document current

Update this file whenever any of the following changes:

- Package responsibilities or package structure
- Robot geometry, wheel dimensions, sensor configuration, or frame names
- ROS distribution or key dependency versions
- Topics, actions, services, parameters, or QoS contracts
- Launch files or build/run commands
- Exploration, mapping, localization, or navigation algorithms
- Simulation-to-hardware integration

At the end of a substantial code task, provide a short **AI_CONTEXT.md update** with what changed, what was verified, and what remains uncertain.

**Current source always wins.** This document is designed to make an AI productive quickly, not to freeze the architecture.
