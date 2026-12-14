# 5-DOF Robotic Manipulator with Intelligent Pick-and-Place

Complete ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2 robotic manipulation system for the 5-DOF `fully_manipulator` with symmetric two-finger parallel gripper, live object tracking, dual-finger contact verification, and 5-DOF collision-aware circular transport.

### Live Simulation View (Gazebo Harmonic + RViz 2 + Control Panel)
| Contact-Verified Grasp (`VERIFY_GRASP`) | Circular Transport (`CIRCULAR_TRANSPORT`) |
|---|---|
| ![Contact-Verified Grasp](docs/images/demo_grasp.png) | ![Circular Transport](docs/images/demo_circular.png) |

---

## 1. Project Overview
This workspace integrates a CAD-derived 5-DOF robotic manipulator (`fully_description`), its MoveIt 2 motion-planning configuration (`fully_moveit_config`), and a modular Python manipulation stack (`fully_manipulation`) running in Gazebo Harmonic (`gz-sim 8.15.0`) and RViz 2. The system supports manual jogging, RViz interactive planning, obstacle avoidance in the MoveIt PlanningScene, symmetric gripper control, and repeatable 12-step pick-and-place of a 40 mm test cube.

## 2. Objectives
- Maintain an accurate, physics-stable URDF/Xacro robot model with upright kinematic alignment.
- Synchronize Gazebo Harmonic simulation time (`/clock`), `ros2_control`, MoveIt 2, and RViz 2.
- Engineer symmetric gripper actuation with collision geometry and realistic physics attachment.
- Plan collision-free trajectories around obstacles with OMPL and straight-line vertical Cartesian approaches.
- Automate repeatable pick-and-place with a vision-ready target interface and operator GUI.

## 3. Hardware Architecture
- **DOF:** 5 revolute arm joints (`joint_1`–`joint_5`) + 1 active gripper actuator (`gripper_gear_1_joint`).
- **Actuator layout:**
  - `motor_1_1` (`joint_1`, base waist yaw)
  - `motor_1_2` (`joint_2`, shoulder pitch)
  - `motor_1_3` (`joint_3`, elbow pitch)
  - `motor_4_1` (`joint_4`, forearm roll)
  - `motor_4_2` (`joint_5`, wrist pitch)
  - `motor_4_3` (`gripper_gear_1_joint`, dual-gear parallel gripper actuator)
- **Gripper linkage:** Active `gripper_gear_1_joint` coupled via 5 mimic joints (`gripper_gear_2_joint`, `connector_1_joint`, `connector_2_joint`, `finger_1_joint`, `finger_2_joint`).

## 4. Software Architecture
```text
~/arm_ws/
├── start_all.sh / stop_all.sh
├── start_simulation.sh / start_moveit.sh / start_rviz.sh / start_manipulation.sh
├── models/test_cube/model.sdf
└── src/
    ├── fully_description/        # URDF/Xacro, STL meshes, Gazebo Harmonic plugins & launch
    ├── fully_moveit_config/      # SRDF, kinematics, joint limits, MoveGroup & RViz2 bringup
    └── fully_manipulation/       # Modular Python pick-and-place, IK/FK, scene, gripper, GUI
```

```mermaid
flowchart LR
  UI["control_panel.py / CLI / Services"] --> PNP["PickAndPlaceNode (18-state)"]
  GZPOSE["Gazebo /world/empty/pose/info"] -->|gz.transport13| TRK["ObjectTrackerNode (/object_tracker/object_pose)"]
  CAM["Future RGB-D/OpenCV"] -.->|/camera/detected_pose| TRK
  TRK --> PNP
  FCON["/finger_1/contact & /finger_2/contact"] --> DET["GraspDetector"]
  DET --> PNP
  PNP --> GP["GraspPlanner & CircularTrajectoryPlanner"]
  GP --> MP["MotionPlanner & RobotController"]
  PNP --> GC["GripperController"]
  PNP --> PS["PlanningSceneManager"]
  MP --> MG["MoveIt 2 /move_group"]
  PS --> MG
  MG -->|/arm_controller & /gripper_controller| GZ["Gazebo Harmonic + gz_ros2_control"]
  GZ -->|/clock & /joint_states| RSP["robot_state_publisher + gripper_mimic_bridge"]
  RSP --> MG
  RSP --> RVIZ["RViz 2 MotionPlanning"]
```

## 5. Robot Specifications
| Joint | Type | Parent -> Child | Limits (rad) | Max Vel (rad/s) | Max Acc (rad/s²) |
|---|---|---|---|---|---|
| `joint_1` | Revolute | `base_link` -> `shoulder_link` | `[-3.14159, 3.14159]` | `3.14159` | `5.0` |
| `joint_2` | Revolute | `shoulder_link` -> `upper_arm_link` | `[-1.57079, 1.57079]` | `3.14159` | `5.0` |
| `joint_3` | Revolute | `upper_arm_link` -> `elbow_link` | `[-2.09440, 2.09440]` | `3.14159` | `5.0` |
| `joint_4` | Revolute | `elbow_link` -> `forearm_link` | `[-3.14159, 3.14159]` | `3.14159` | `5.0` |
| `joint_5` | Revolute | `forearm_link` -> `wrist_link` | `[-1.57079, 1.57079]` | `3.14159` | `5.0` |
| `gripper_gear_1_joint` | Revolute | `wrist_link` -> `gripper_gear_1` | `[-0.35, 0.785398]` | `1.57079` | `5.0` |

- **Vertical reach (`joint_2` to `tcp_link`):** `0.34825 m` (`upper_arm` `0.120 m` + `elbow` `0.08975 m` + `forearm` `0.0255 m` + `wrist/fingers` `0.113 m`).
- **Top-down vertical grasp envelope:** `R <= 0.235 m` (for `Z_tcp = [0, 0, -1]`), `R <= 0.318 m` with slight wrist tilt. Default cube position `(0.22, 0.00, 0.02)` sits inside the vertical top-down grasp workspace.

## 6. URDF Structure
Main modular model: `src/fully_description/urdf/robot.urdf.xacro` (includes `materials.xacro`, `ros2_control.xacro`, `gazebo.xacro`).
- Uses 1:1 binary STL visual meshes (`meshes/*.stl`) and primitive `<box>` collision geometries on `base_link`, `shoulder_link`, `upper_arm_link`, `elbow_link`, `forearm_link`, `wrist_link`, `finger_1`, and `finger_2` to guarantee Gazebo physics stability.
- `tcp_link` fixed at `[0.010, -0.014, 0.113]` in `wrist_link`.

## 7. TF Tree
```text
world
 └── base_link
      └── shoulder_link
           └── upper_arm_link
                ├── motor_1_2_link
                └── elbow_link
                     ├── motor_1_3_link
                     ├── motor_4_1_link
                     └── forearm_link
                          ├── motor_4_2_link
                          └── wrist_link
                               ├── motor_4_3_link
                               ├── gripper_gear_1 ── connector_1
                               ├── gripper_gear_2 ── connector_2
                               ├── finger_1
                               ├── finger_2
                               └── tcp_link
```
*(Note: MoveIt planning group `arm` uses chain `base_link` -> `wrist_link`; `tcp_link` and the finger grasp center `[0.00971, -0.01175, 0.11225]` in `wrist_link` are handled explicitly in `fully_manipulation/robot_controller.py`.)*

## 8. ROS 2 Node Architecture
- `/robot_state_publisher` (`use_sim_time:=true`)
- `/ros_gz_bridge` (`config/gz_bridge.yaml` bridging `/clock`, `/gazebo/world_poses`, `/finger_1/contact`, `/finger_2/contact`, 5 gripper mimic `/fully_manipulator/mimic/<joint>/cmd_pos`, and `/fully_manipulator/gripper/{attach,detach}`)
- `/gripper_mimic_bridge` (mirrors `gripper_gear_1_joint` to Gazebo mimic `JointPositionController`s and detaches on startup)
- `/gz_ros_control`, `/controller_manager`, `/joint_state_broadcaster`, `/arm_controller`, `/gripper_controller`
- `/move_group` (`use_sim_time:=true`, real controllers only)
- `/rviz` (`use_sim_time:=true`, optional)
- `/object_tracker`, `/pick_and_place_node`, `/manipulator_control_panel` (`fully_manipulation`)

## 9. ROS 2 Control Architecture
Configured in `src/fully_description/config/controllers.yaml` and `src/fully_description/urdf/ros2_control.xacro`:
- Hardware plugin: `gz_ros2_control/GazeboSimSystem` (`FullyManipulatorSystem`)
- Controllers (`update_rate: 100 Hz`):
  - `joint_state_broadcaster` (`joint_state_broadcaster/JointStateBroadcaster`)
  - `arm_controller` (`joint_trajectory_controller/JointTrajectoryController`, `joint_1`–`joint_5`)
  - `gripper_controller` (`joint_trajectory_controller/JointTrajectoryController`, `gripper_gear_1_joint`)
- `FakeSystem` in `fully_moveit_config/config/fully_manipulator.urdf.xacro` is disabled by default (`use_fake_hardware:=false`).

## 10. MoveIt Configuration
- Planning groups (`fully_manipulator.srdf`):
  - `arm`: `joint_1`–`joint_5` (`chain base_link="base_link" tip_link="wrist_link"`)
  - `gripper`: `gripper_gear_1_joint` (`end_effector` on `wrist_link`)
- Acceleration limits enabled (`5.0 rad/s²`) in `fully_moveit_config/config/joint_limits.yaml` for TOTG trajectory parameterization.
- `moveit_controllers.yaml` maps directly to `/arm_controller/follow_joint_trajectory` and `/gripper_controller/follow_joint_trajectory`.

## 11. Forward and Inverse Kinematics
- **MoveIt KDL (`kinematics.yaml`):** `KDLKinematicsPlugin` with `position_only_ik: true` and `kinematics_solver_timeout: 0.1` for 5-DOF reachability.
- **Exact 5-DOF Vertical-Grasp IK (`robot_controller.py`):** `RobotController.calculate_fk()` computes `world -> wrist_link` and `world -> grasp_center`; `RobotController.calculate_ik()` solves continuous multi-seed L-BFGS-B IK within joint limits enforcing downward tool orientation (`Z_grasp = [0, 0, -1]`) and branch continuity, falling back to MoveIt `/compute_ik` when unconstrained.

## 12. Motion Planning
- Configured pipelines: **OMPL** (default, `RRTConnect`), **Pilz Industrial Motion Planner**, **STOMP**, **CHOMP**.
- Free-space transfers (Home <-> Pre-Grasp, Lift <-> Pre-Place) use MoveIt `/move_action` (OMPL) with automatic retry/recovery.
- Vertical approach, lift, place, and retreat moves use straight-line Cartesian waypoints validated via `/check_state_validity` and executed via MoveIt `/execute_trajectory`.

## 13. Collision Detection
- **Self-collision matrix:** Configured in `fully_manipulator.srdf` (covers arm links and `finger_1`/`finger_2` adjacent pairs).
- **Environment:** `PlanningSceneManager` adds `ground_plane` (`z = -0.025`, top at `0.0`), `test_cube` (`0.04 m` box), and `barrier_wall` (`[0.04, 0.04, 0.15]` at `[0.13, 0.13, 0.075]`).
- **Selective grasp ACM:** During approach/grasp, only `GRIPPER_TOUCH_LINKS <-> test_cube` are allowed in the AllowedCollisionMatrix; on pick, `test_cube` is attached to `wrist_link` as an `AttachedCollisionObject` so transport trajectories avoid obstacles with the held cube.

## 14. Gripper Mechanism & Contact Sensing
- **Mesh (`finger.stl`):** `0.06518 m × 0.01787 m × 0.0045 m`.
- **Symmetry & Actuation:** `gripper_gear_2_joint` and `finger_2_joint` rotate around `0 0 1` opposite `gripper_gear_1_joint`/`finger_1_joint`. Gazebo `JointPositionController` plugins drive all 5 mimic joints via `config/gz_bridge.yaml` (`/fully_manipulator/mimic/<joint>/cmd_pos -> /model/fully_manipulator/joint/<joint>/0/cmd_pos`) with `p_gain=1.5` on both fingers.
- **Contact Sensors:** `finger_1_contact_sensor` and `finger_2_contact_sensor` (`gz::sim::systems::Contact`) publish live contacts on `/finger_1/contact` and `/finger_2/contact` (`ros_gz_interfaces/msg/Contacts`).
- **Opening widths:** Closed `-0.25 rad` (`8.66 mm`), Zero `0.00 rad` (`25.73 mm`), Grasp `0.14–0.16 rad` (firm physical squeeze on `40 mm` cube), Open `0.65 rad` (`~58 mm`), Max `0.7854 rad` (`63.15 mm`).
- **Grasp center in `wrist_link`:** `[0.00971, -0.01175, 0.11225]`.

## 15. 18-State Manipulation & 360° / Reachable-Arc Algorithm
Implemented in `fully_manipulation/pick_and_place.py`, `object_tracker.py`, `grasp_detector.py`, `grasp_planner.py`, and `circular_trajectory.py`:
1. `IDLE` -> `DETECT_OBJECT`: `ObjectTrackerNode` reads `test_cube` live from Gazebo `/world/empty/pose/info` via `gz.transport13` and publishes `/object_tracker/object_pose` (`PoseStamped`, with velocity estimation and future `/camera/detected_pose` hook).
2. `UPDATE_OBJECT_POSE` -> `CALCULATE_GRASP_POSE`: Computes reachable pre-grasp, grasp, lift, and IK poses dynamically from tracked coordinates.
3. `PLAN_PRE_GRASP` -> `APPROACH`: Opens gripper symmetrically, moves above cube, checks for dynamic target shifts (replanning if cube moved > 1.2 cm), and descends Cartesian vertically.
4. `CLOSE_GRIPPER` -> `VERIFY_GRASP`: Closes fingers (`0.14 rad`). `GraspDetector` verifies **simultaneous `finger_1` & `finger_2` contact with `test_cube`**, valid gear closure, and grasp-region distance. If verification fails, enters `RETRY_RECOVERY` without attaching.
5. `ATTACH_OBJECT` -> `LIFT`: Only after dual-finger contact verification, triggers Gazebo `DetachableJoint` attach and attaches `test_cube` to `wrist_link` in MoveIt PlanningScene using its live relative transform, lifts vertically, and verifies lift stability.
6. `CIRCULAR_TRANSPORT`: `CircularTrajectoryPlanner` validates IK, `ARM_BOUNDS` (`[-3.13, 3.13]` on `joint_1`), continuity, and MoveIt collisions along `0°..360°`, executing full 360° when reachable or the largest safe reachable arc (e.g. `260.0°` around base `[0, 0]` at `r=0.19 m, h=0.085 m`) while monitoring attachment and publishing `/pick_and_place/circular_progress`.
7. `PLACE_APPROACH` -> `LOWER_OBJECT` -> `RELEASE` -> `DETACH_OBJECT` -> `VERIFY_RELEASE` -> `RETURN_HOME` -> `COMPLETE`: Lowers to `place_position`, opens gripper before detaching Gazebo/PlanningScene, retreats, verifies `test_cube` stays on ground separated from wrist, and returns Home.

## 16. Gazebo Simulation
- World: `empty.sdf` under Gazebo Harmonic 8.15.0 (DART physics).
- `gz_ros_control` drives `joint_1`–`joint_5` and `gripper_gear_1_joint`.
- `config/gz_bridge.yaml` bridges `/clock`, `/gazebo/world_poses`, `/finger_1/contact`, `/finger_2/contact`, the 5 mimic `cmd_pos` topics, and `/fully_manipulator/gripper/{attach,detach}`.
- `DetachableJoint` (`wrist_link` <-> `test_cube/cube_link`) is detached at startup and only attached post-contact-verification.

## 17. RViz Visualization
`fully_moveit_config/config/moveit.rviz` displays `Grid`, `TF`, `RobotModel`, and `MotionPlanning` (`monitored_planning_scene`, `display_planned_path`, interactive markers, collision objects).

## 18. Installation Instructions
Prerequisites on Ubuntu 24.04 + ROS 2 Jazzy:
```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2 ros-jazzy-xacro ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
  ros-jazzy-moveit python3-numpy python3-scipy python3-tk
```

## 19. Build Instructions
```bash
cd ~/arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select fully_description fully_moveit_config fully_manipulation
source ~/arm_ws/install/setup.bash
```

## 20. Execution Commands
**Single-terminal simulation + MoveIt + RViz:**
```bash
cd ~/arm_ws
./start_all.sh
```
**Multi-terminal workflow:**
- Terminal 1: `./start_simulation.sh`
- Terminal 2: `./start_moveit.sh`
- Terminal 3 (optional): `./start_rviz.sh`

**Manipulation stack (`object_tracker` + 18-state `pick_and_place` + GUI):**
```bash
cd ~/arm_ws
./start_manipulation.sh gui:=true
```
**Clean shutdown:**
```bash
cd ~/arm_ws && ./stop_all.sh
```

## 21. Testing and Validation
Verified live in Gazebo Harmonic + MoveIt 2 (`ROS_DOMAIN_ID=66`, `GZ_PARTITION=test66`):
- **Test A (Gripper & False-Contact Check):** Open (`gear=0.644`, `F1:NONE | F2:NONE`) and empty-space close (`gear=0.154`, `F1:NONE | F2:NONE`) confirmed zero false contacts.
- **Test B (Live Object Tracking):** Relocating `test_cube` in Gazebo `(0.22, 0.00, 0.02) -> (0.17, 0.09, 0.02) -> (0.22, 0.00, 0.02)` updated `/object_tracker/object_pose` live within < 1 mm.
- **Test C (Real Dual-Finger Grasp & Lift):** Approach & close at `0.14 rad` verified both `finger_1_collision_1` and `finger_2_collision_1` contacting `test_cube` (`dist=4.0 mm, gear=0.153 rad`) before triggering attach, followed by stable lift (`z=0.0992 m`).
- **Tests D & E (Circular Transport & Verified Placement):** Executed the collision-checked `260.0°` safe reachable arc (`r=0.19 m, h=0.085 m`, reaching `100.0%` progress, stopping cleanly before 5-DOF `joint_1=3.130 rad` limit), placed at `(0.0013, 0.2201, 0.0200)`, verified ground release (`wrist sep=83.2 mm`), and returned Home.
- **Test F (Repeatability & Obstacle Avoidance):** Dynamically moved `test_cube` to `(0.19, -0.07, 0.02)` with `barrier_wall` (`[0.13, 0.13, 0.075]`) enabled; Cycle 2 re-tracked `(0.19, -0.07, 0.02)`, verified dual-finger grasp (`dist=4.1 mm`), dodged `barrier_wall`, placed cleanly at `(0.2220, 0.0002, 0.0200)`, verified release (`wrist sep=83.4 mm`), and returned Home.
- **Control Panel:** `ControlPanelNode` and `ManipulatorGUI` imported and verified cleanly.

## 22. Limitations
- Total arm reach from `joint_2` to `tcp_link` is `0.34825 m` (strict vertical top-down grasp max radius `~0.245 m`); `joint_1` is physically bounded to `[-3.14159, 3.14159]` rad, so base-centered circles spanning 360° without reversing hit the `joint_1` travel stop (e.g., `260°` continuous arc from `(0.22, 0)` CCW). Off-center workspace circles that do not enclose `(0, 0)` can complete 360° when within reach.
- `DetachableJoint` targets `test_cube::cube_link`; dynamically spawned arbitrary model names require updating `gazebo.xacro` or adding a dynamic attach plugin.
- `gz_ros2_control` uses default `position_proportional_gain = 0.1`, causing minor compliant tracking lag during fast trajectories.

## 23. Future Improvements
- Connect an RGB-D Gazebo camera sensor + OpenCV + `tf2_ros` publishing `/camera/detected_pose` into `ObjectTrackerNode` (`pose_source: "camera"`).
- Tune `ros2_control` joint PID gains for tighter multi-axis tracking.

