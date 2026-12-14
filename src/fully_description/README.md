# fully_description

ROS 2 Jazzy Robot Description Package for Robotic Manipulator (with Gazebo Harmonic, ros2_control, RViz2, and MoveIt 2 support).

---

## Package Structure

```
fully_description/
├── CMakeLists.txt                # ament_cmake build configuration
├── package.xml                   # ROS 2 format 3 dependencies
├── README.md                     # Documentation & usage guide
├── config/
│   ├── controllers.yaml          # ros2_control controller manager configuration
│   └── joint_limits.yaml         # MoveIt 2 / ros2_control joint limits
├── launch/
│   ├── view_robot.launch.py      # RViz2 visualization with Joint State GUI sliders
│   └── gazebo.launch.py          # Gazebo Harmonic (gz-sim) spawn with ros2_control
├── meshes/                       # 1:1 CAD-derived binary STL meshes
│   ├── base_link.stl
│   ├── shoulder_link.stl
│   ├── upper_arm_link.stl
│   ├── elbow_link.stl
│   ├── forearm_link.stl
│   ├── wrist_link.stl
│   ├── gripper_gear.stl
│   ├── connector.stl
│   ├── finger.stl
│   ├── motor_1.stl
│   └── motor_4.stl
├── rviz/
│   └── view_robot.rviz           # Preconfigured RViz2 layout
└── urdf/
    ├── materials.xacro           # Color and material definitions
    ├── gazebo.xacro              # Gazebo Harmonic plugins and surface physics
    ├── ros2_control.xacro        # ros2_control hardware system interface
    ├── robot.urdf.xacro          # Main modular Xacro model
    └── fully_manipulator.urdf    # Standalone, unrolled URDF model
```

---

## Prerequisites (Ubuntu 24.04 / ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2 \
  ros-jazzy-xacro \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros-gz-sim
```

---

## Build & Workspace Setup

Clone or place `fully_description` in your ROS 2 colcon workspace (e.g., `~/ros2_ws/src/`):

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select fully_description
source install/setup.bash
```

---

## Usage

### 1. View in RViz2 with Joint Sliders (Visual Verification)

```bash
ros2 launch fully_description view_robot.launch.py
```
This launches RViz2 with the `joint_state_publisher_gui` dialog so you can interactively jog:
- `joint_1` (Base Waist Pan)
- `joint_2` (Shoulder Pitch)
- `joint_3` (Elbow Pitch)
- `joint_4` (Forearm Roll/Pitch)
- `joint_5` (Wrist Pitch)
- `gripper_gear_1_joint` (Gripper - synchronously articulates fingers and linkages via mimic joints)

### 2. Spawn and Control in Gazebo Harmonic

```bash
ros2 launch fully_description gazebo.launch.py
```

### 3. MoveIt 2 Setup Assistant (Optional)

To generate the MoveIt 2 planning package:
```bash
ros2 launch moveit_setup_assistant setup_assistant.launch.py
```
Select `fully_description/urdf/robot.urdf.xacro` or `fully_description/urdf/fully_manipulator.urdf`.
