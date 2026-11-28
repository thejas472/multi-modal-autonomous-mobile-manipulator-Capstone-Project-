# 🤖 Multi-Modal Autonomous Mobile Manipulator

**Capstone robotics project:** a mobile robot with a 5-DOF arm that can map its surroundings, navigate autonomously, detect objects and pick them up. It combines ROS 2, Nav2, SLAM, MoveIt 2, YOLO-based vision, LiDAR, an ESP32 actuator controller and a Raspberry Pi 5.

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros) ![MoveIt 2](https://img.shields.io/badge/MoveIt-2-blue) ![Nav2](https://img.shields.io/badge/Nav2-planned-lightgrey) ![ESP32](https://img.shields.io/badge/ESP32-micro--ROS-E7352C?logo=espressif) ![Status](https://img.shields.io/badge/status-in%20progress-orange)

<p align="center">
  <img src="https://github.com/user-attachments/assets/14f3a37d-0a93-4444-87ae-3083547fe138" width="32%">
  <img src="https://github.com/user-attachments/assets/c9afa44a-a1d6-45f1-89c0-a21aa7ad3ff2" width="32%">
  <img src="https://github.com/user-attachments/assets/1ddf0196-409f-45e1-a833-d794ed7d34dd" width="32%">
</p>

---

## Contents

[Status](#-status-at-a-glance) · [Overview](#-project-overview) · [Architecture](#-system-architecture) ·
[Robotic arm](#-robotic-manipulator) · [Mobile base & navigation](#-mobile-platform-slam--navigation) ·
[Perception](#-computer-vision--object-detection) · [Getting started](#-getting-started) ·
[Repository structure](#-repository-structure) · [Roadmap](#-roadmap) · [Tech stack](#-tech-stack) ·
[Team](#-team--acknowledgments)

---

## 📊 Status at a glance

| Subsystem | Status | Notes |
|---|---|---|
| 5-DOF arm: URDF / Xacro model | ✅ Done | meshes, joint limits, RViz + Gazebo launch |
| MoveIt 2 configuration | ✅ Done | `arm`, `gripper`, `manipulator` groups, KDL kinematics, motion planning in RViz |
| Arm hardware assembly | ✅ Done | 3D-printed arm with servo actuation |
| ESP32 servo circuit | ✅ Prototyped | breadboard prototype built and tested |
| ROS 2 → ESP32 bridge node | ✅ Done | `joint_states_to_esp32`: joint angles → servo degrees on `/joint_commands` |
| Trajectory execution over micro-ROS | 🚧 In progress | servo calibration against URDF limits pending |
| Mobile base, LiDAR, SLAM, Nav2 | ⏳ Planned | |
| YOLO perception | ⏳ Planned | |
| Full pick-and-place integration | ⏳ Planned | |

---

## 🚀 Project Overview

The robot is designed to:

- 🗺️ **Map** its environment with a LiDAR and SLAM Toolbox
- 🧭 **Navigate** autonomously with ROS 2 Nav2
- 👁️ **Detect and locate** target objects with YOLO-based computer vision
- 🦾 **Plan and execute** arm motions with MoveIt 2
- 🔌 **Drive servos** through an ESP32 connected to ROS 2 over micro-ROS
- 💻 **Run** the full ROS 2 software stack on a Raspberry Pi 5

The end goal is one autonomous loop: **find the object → drive to it → grasp it → transport it → release it.**

---

## 🧱 System Architecture

Green = built · orange = in progress · grey = planned.

```mermaid
flowchart TB
    classDef done fill:#d4edda,stroke:#2e7d32,color:#111
    classDef wip fill:#ffe0b2,stroke:#e65100,color:#111
    classDef todo fill:#eeeeee,stroke:#9e9e9e,color:#111

    subgraph PI["Raspberry Pi 5: ROS 2"]
        direction TB
        SLAM["SLAM Toolbox<br/>/scan → /map"]:::todo
        NAV["Nav2<br/>autonomous navigation"]:::todo
        YOLO["Perception<br/>YOLO object detection"]:::todo
        MOVEIT["MoveIt 2<br/>motion planning (KDL, OMPL)"]:::done
        BRIDGE["joint_states_to_esp32<br/>rad → servo degrees"]:::done
        AGENT["micro-ROS agent<br/>serial"]:::wip
        SLAM --> NAV
        YOLO --> MOVEIT
        NAV --> MOVEIT
        MOVEIT -- "/joint_states" --> BRIDGE
        BRIDGE -- "/joint_commands" --> AGENT
    end

    LIDAR["YDLIDAR X2L<br/>laser scans"]:::todo
    CAM["Camera"]:::todo
    ESP["ESP32<br/>PWM servo control · motor control"]:::wip
    ARM["5-DOF robotic arm<br/>+ gripper"]:::done
    BASE["Mobile base<br/>drive wheels + casters"]:::todo

    LIDAR --> SLAM
    CAM --> YOLO
    AGENT -- "micro-ROS / serial" --> ESP
    ESP --> ARM
    ESP --> BASE
```

### Overall workflow (target system)

```mermaid
flowchart LR
    S["Sensors"] --> L["LiDAR → SLAM → map"]
    S --> C["Camera → YOLO → target object"]
    L --> N["Nav2: drive to target"]
    C --> N
    N --> M["MoveIt 2: plan arm motion"]
    M --> E["ESP32: servo control"]
    E --> G["Grasp → transport → release"]
```

---

## 🦾 Robotic Manipulator

The arm is modelled in URDF/Xacro (`src/Robotic_description`) and configured for MoveIt 2 (`src/Robotic_moveit_config`).

### Kinematic chain

| # | Joint | Type | Limits (rad) | MoveIt group |
|---|---|---|---|---|
| 1 | `base_joint` | revolute | −π … π | `arm` |
| 2 | `shoulder_joint` | revolute | −π/2 … π/2 | `arm` |
| 3 | `elbow_joint` | revolute | −1.20 … 2.356 | `arm` |
| 4 | `wrist_roll_joint` | revolute | −π … π | `arm` |
| 5 | `wrist_pitch_link` | revolute | −π … π | `arm` |
| 6 | `finger_gripper_joint` | revolute | 0 … π/2 | `gripper` |
| 7 | `right_finger_joint` | revolute | −π/2 … 0 | `gripper` |

`manipulator` combines `arm` + `gripper`.

### MoveIt 2 setup

| Item | Configuration |
|---|---|
| Kinematics solver | `kdl_kinematics_plugin/KDLKinematicsPlugin` |
| Controllers | `arm_controller`, `gripper_controller` (ros2_control) |
| Hardware interface | `mock_components/GenericSystem` (simulation; real servos are driven via the ESP32 bridge) |
| Used for | motion planning, joint-space planning, collision checking, end-effector control, trajectory generation, visualisation |

### From motion plan to servo motion

```mermaid
flowchart LR
    A["MoveIt 2<br/>plan in RViz"] -- "/joint_states<br/>(sensor_msgs/JointState, rad)" --> B["joint_states_to_esp32<br/>clamp + map to degrees"]
    B -- "/joint_commands<br/>(Float32MultiArray, 6 values, deg)" --> C["micro-ROS agent"]
    C -- "serial" --> D["ESP32<br/>multi-channel PWM"]
    D --> E["Servo motors<br/>on the arm"]
```

1. **Plan:** MoveIt 2 solves the kinematic chain, checks collisions and generates smooth joint trajectories.
2. **Convert:** the `joint_states_to_esp32` node reads `/joint_states`, clamps each joint to its range and maps radians to servo angles (0–180°), inverting joints where the servo is mounted the other way round.
3. **Actuate:** the ESP32 receives the 6 target angles over micro-ROS and drives all servos with PWM.

Servo mapping used by the bridge node:

| Joint | Joint range (rad) | Servo range (°) | Inverted |
|---|---|---|---|
| base | −π … π | 0 … 180 | |
| shoulder | −π/2 … π/2 | 20 … 160 | |
| elbow | −1.2 … 2.356 | 0 … 180 | ✓ |
| wrist roll | −π … π | 0 … 180 | ✓ |
| wrist pitch | −π/2 … π/2 | 0 … 180 | |
| gripper | 0 … 0.8 | 10 (open) … 150 (closed) | |

---

## 🛞 Mobile Platform, SLAM & Navigation

*(planned)* The mobile base carries the arm and provides autonomous movement indoors. It integrates drive wheels, swivel casters, motor control, the LiDAR, the Raspberry Pi 5 and the ESP32.

```mermaid
flowchart LR
    L["YDLIDAR"] -- "/scan" --> S["SLAM Toolbox"]
    S -- "/map, /map_metadata" --> N["Nav2"]
    N --> D["Autonomous navigation<br/>to the target location"]
```

---

## 📷 Computer Vision & Object Detection

*(planned)* YOLO-based perception will:

- capture camera frames and detect objects;
- identify the target object and estimate its location;
- pass the target to MoveIt 2 to plan a suitable arm motion.

Camera and LiDAR data can later be fused for better environmental understanding.

---

## 🛠️ Getting Started

**Environment:** Ubuntu 24.04 · ROS 2 Jazzy · MoveIt 2 · Gazebo (ros_gz) · Python 3.

```bash
# 1. Clone: the repository root is the ROS 2 workspace
git clone https://github.com/thejas472/multi-modal-autonomous-mobile-manipulator-Capstone-Project-.git capstone_ws
cd capstone_ws

# 2. Install dependencies and build
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

**Run:**

```bash
# View the arm in RViz and move the joints with sliders
ros2 launch Robotic_description display.launch.py

# Spawn the arm in Gazebo (with the ros_gz bridge)
ros2 launch Robotic_description gazebo.launch.py

# MoveIt 2 motion planning demo in RViz (mock hardware)
ros2 launch Robotic_moveit_config demo.launch.py

# Forward planned joint angles to the ESP32 as servo degrees (/joint_commands)
ros2 run Robotic_description joint_states_to_esp32
```

To drive the physical arm, the ESP32 runs micro-ROS firmware, and a micro-ROS agent connects it to ROS 2 over serial (e.g. `ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0`). The firmware will be added to this repository as development progresses.

---

## 📁 Repository Structure

```text
.
├── README.md
├── .gitignore
└── src/
    ├── Robotic_description/            # robot model + bringup (ament_python)
    │   ├── urdf/                       # Robotic.xacro, ros2_control, Gazebo, materials
    │   ├── meshes/                     # STL meshes of every link
    │   ├── launch/                     # display.launch.py (RViz), gazebo.launch.py
    │   ├── config/                     # RViz configs, ros_gz bridge config
    │   └── Robotic_description/
    │       └── joint_states_to_esp32.py   # ROS 2 → ESP32 servo bridge node
    └── Robotic_moveit_config/          # MoveIt 2 configuration (Setup Assistant)
        ├── config/                     # SRDF, kinematics, joint limits, controllers
        └── launch/                     # demo, move_group, RViz, controllers
```

Planned additions: micro-ROS firmware, navigation, SLAM and perception packages.

---

## 🎯 Roadmap

### Phase 1: Robot modelling ✅
- [x] Create robot URDF/Xacro
- [x] Configure robot joints
- [x] Add meshes
- [x] Visualise robot in RViz
- [x] Configure joint limits

### Phase 2: Manipulator control 🚧
- [x] Configure `Robotic_moveit_config` package
- [x] RViz motion-planning scene integration
- [x] Prototype physical arm circuit on ESP32 breadboard
- [ ] Finalise joint trajectory execution over micro-ROS
- [ ] Calibrate physical servo limits against URDF bounds

### Phase 3: Mobile navigation
- [ ] Integrate mobile base
- [ ] Integrate LiDAR
- [ ] Configure SLAM
- [ ] Generate environment maps
- [ ] Configure Nav2
- [ ] Test autonomous navigation

### Phase 4: Perception
- [ ] Integrate camera
- [ ] Implement YOLO object detection
- [ ] Connect object detection with ROS 2
- [ ] Estimate target position
- [ ] Integrate perception with manipulation

### Phase 5: Full system integration
- [ ] Integrate navigation and manipulation
- [ ] Perform autonomous object navigation
- [ ] Detect target objects
- [ ] Navigate to target
- [ ] Position manipulator
- [ ] Grasp object
- [ ] Transport object
- [ ] Release object

---

## 🧩 Tech Stack

| Component | Technology |
|---|---|
| Robotics middleware | ROS 2 (Jazzy) |
| Manipulation | MoveIt 2 (KDL kinematics, OMPL planning) |
| Navigation | Nav2 |
| Mapping | SLAM Toolbox |
| Perception | YOLO / computer vision |
| LiDAR | YDLIDAR X2L / 2XL |
| Main computer | Raspberry Pi 5 |
| Embedded controller | ESP32 |
| Embedded communication | micro-ROS |
| Actuators | servo motors |
| Robot description | URDF / Xacro |
| Simulation & visualisation | Gazebo (ros_gz), RViz 2 |

---

## 🔮 Future Development

Multi-sensor fusion · visual SLAM · depth-camera integration · object pose estimation · autonomous grasp planning · edge-AI optimisation · improved obstacle avoidance · multi-robot coordination · AI-based task planning.

---

## 👥 Team & Acknowledgments

**Department of Electronics & Communication Engineering**
**Mangalore Institute of Technology & Engineering**

| Team member | USN |
|---|---|
| **K M Thejas** | 4MT23EC030 |
| **Tashvi Prasad** | 4MT23EC001 |
| **Chinmay Devaramani** | 4MT23EC016 |
| **Manjunatha K** | 4MT23EC039 |

**Project guide:** Mr. Uday J, Senior Assistant Professor, Department of Electronics & Communication Engineering

---

## 📜 License

Developed as an academic capstone project. License and contribution guidelines will be added as the project progresses.
