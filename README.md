<div align="center">

# Autonomous Mobile Robot
### Camera-Based Navigation, Object Perception and Mission Control

**ASRC — Project 1 | Politeknik Negeri Batam**

![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![OpenCV](https://img.shields.io/badge/OpenCV-Computer_Vision-5C3EE8?logo=opencv)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)

**Melani Candra S — 4222401034**  
Robotics Engineering · Intelligent Robot Architecture and Systems

<img src="docs/images/simulation.png" alt="ASRC robot simulation" width="85%">

*Autonomous mobile robot simulation in Gazebo.*

[Overview](#1-project-overview) · [Architecture](#3-system-architecture) · [Algorithms](#5-computer-vision-and-perception) · [Installation](#10-installation) · [Results](#12-simulation-documentation)

</div>

---

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Robot and Environment Specifications](#2-robot-and-environment-specifications)
3. [System Architecture](#3-system-architecture)
4. [ROS 2 Communication Interfaces](#4-ros-2-communication-interfaces)
5. [Computer Vision and Perception](#5-computer-vision-and-perception)
6. [Autonomous Navigation and Motion Control](#6-autonomous-navigation-and-motion-control)
7. [Mission Execution and State Machine](#7-mission-execution-and-state-machine)
8. [Software Safety Mechanisms](#8-software-safety-mechanisms)
9. [Repository Structure](#9-repository-structure)
10. [Installation](#10-installation)
11. [Running and Monitoring the Simulation](#11-running-and-monitoring-the-simulation)
12. [Simulation Documentation](#12-simulation-documentation)
13. [Performance Evaluation](#13-performance-evaluation)
14. [Physical Robot Integration and Future Work](#14-physical-robot-integration-and-future-work)
15. [Conclusion](#15-conclusion)
16. [References and Acknowledgments](#16-references-and-acknowledgments)

## 1. Project Overview

This project examines the architecture of an autonomous mobile robot operating in a structured environment. Developed for the Intelligent Robot Architecture and Systems (Arsitektur dan Sistem Robot Cerdas, ASRC) course, it integrates a differential-drive robot, simulated sensors, classical computer vision, and closed-loop motion control through ROS 2 Jazzy and Gazebo Harmonic.

The central engineering problem is to translate visual observations into reliable motion commands while coordinating a sequence of tasks. Rather than relying on the simulator's ground-truth object poses for perception, the vision algorithm extracts observable features from camera pixels. The navigation system uses those features together with IMU orientation and, for selected local maneuvers, wheel odometry.

### 1.1 Objectives

- Understand the publisher–subscriber architecture of ROS 2 and the separation of perception, strategy, and control.
- Detect colored objects using HSV segmentation and geometric contour analysis.
- Apply image-based visual servoing to regulate heading and forward velocity.
- Coordinate sequential autonomous tasks using an explicit mission state machine.
- Inspect sensor data, control commands, and mission progress using ROS 2 diagnostic tools.
- Establish a reproducible simulation environment for future physical robot development.

### 1.2 Mission scope

The robot is designed to traverse ten colored-ball gates, photograph the blue and green boxes in that order, negotiate the passage between boxes, and perform autonomous docking. Two course configurations, A and B, are provided. Successful execution is determined from observed mission status and test evidence, not merely from the presence of the corresponding algorithm.

## 2. Robot and Environment Specifications

| Category | Parameter | Configured value |
|---|---|---|
| Mechanical | Drive mechanism | Differential drive |
| Mechanical | Wheel radius / diameter | 34 mm / 68 mm |
| Mechanical | Wheel separation | 151.89 mm |
| Environment | Arena size | 3 × 3 m |
| Environment | Nominal gate width | 0.34 m |
| Environment | Course configurations | A and B |
| Camera | Image resolution | 1280 × 720 pixels |
| Camera | Update rate | 15 Hz |
| IMU | Update rate | 100 Hz |
| Strategy | Control timer | 0.05 s (20 Hz nominal) |
| Strategy | Default linear speed | 0.10 m/s |
| Strategy | Allowed reference speed | Greater than 0 and at most 0.15 m/s |
| Software | Middleware / simulator | ROS 2 Jazzy / Gazebo Harmonic |
| Software | Visualization | RViz2 and OpenCV |

These are design and configuration values, not measured hardware specifications or achieved runtime frequencies. Sources: [`asrc_robot.urdf`](src/simulation/urdf/asrc_robot.urdf), [`layout.json`](src/simulation/config/layout.json), and [`simulation`](src/simulation/scripts/simulation).

The URDF defines robot geometry, joints, sensor placement, and Gazebo plugins. STL files provide robot mesh geometry, while the SDF worlds define the two simulation environments. Gazebo's differential-drive plugin implements wheel actuation from velocity commands.

## 3. System Architecture

```mermaid
flowchart TD
    G[Gazebo: robot and environment] --> B[ROS-Gazebo Bridge]
    B -->|Image and CameraInfo| V[Vision node]
    B -->|IMU and optional odometry| S[Simulation strategy node]
    V -->|Detections and capture events| S
    S -->|Mission status and capture authorization| V
    S -->|Autonomous Twist| C[Robot controller]
    C -->|Limited robot Twist| B
    B -->|Velocity command| G
    V --> P[Annotated camera preview]
    B --> R[Visualization and RViz2]
    V --> F[Timestamped JPEG files]
```

The architecture forms a closed feedback loop. Motion changes the robot's observations; the next sensor messages are used to compute the next control action. Separating these responsibilities allows perception, mission logic, and control safety to be inspected independently.

| Component | Responsibility | Implementation |
|---|---|---|
| Simulation environment | Robot dynamics, obstacles and virtual sensors | URDF, SDF and Gazebo |
| Middleware bridge | Translate ROS and Gazebo message types | `config/bridge.yaml` |
| Perception | Detect objects, annotate images and save photographs | [`vision`](src/simulation/scripts/vision) |
| Decision-making | Select targets, regulate motion and manage mission phases | [`simulation`](src/simulation/scripts/simulation) |
| Control relay | Validate, limit and forward velocity commands | [`controller`](src/simulation/scripts/controller) |
| Visualization | Present sensor output, robot pose and arena information | [`visualize`](src/simulation/scripts/visualize), RViz2 |

### 3.1 Sensor responsibilities

The camera provides object appearance and image coordinates. Camera intrinsics enable conversion from image positions to viewing angles. The IMU provides orientation and angular velocity for heading correction and turn damping. Wheel odometry provides relative position for local photo-transfer and gap-assistance maneuvers when the assistance mode is enabled.

The visualization node also subscribes to `/ground_truth/odom` for display. This is distinct from the navigation inputs. The project should not be described as SLAM, map-based global planning, or Kalman-filter sensor fusion: those algorithms are not established by the supplied implementation.

## 4. ROS 2 Communication Interfaces

| Topic | Message type | Purpose |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Raw camera frames |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera intrinsics |
| `/imu/data` | `sensor_msgs/msg/Imu` | Orientation and angular velocity |
| `/odom` | `nav_msgs/msg/Odometry` | Wheel odometry for local assistance |
| `/camera/detections` | `std_msgs/msg/String` | JSON object detections |
| `/camera/captures` | `std_msgs/msg/String` | Saved-image events |
| `/autonomous/status` | `std_msgs/msg/String` | Mission state, phase and capture authorization |
| `/autonomous/cmd_vel` | `geometry_msgs/msg/Twist` | Strategy velocity command |
| `/robot/cmd_vel` | `geometry_msgs/msg/Twist` | Limited velocity command to Gazebo |
| `/camera/preview/image` | `sensor_msgs/msg/Image` | Camera preview |
| `/camera/detections/image` | `sensor_msgs/msg/Image` | Annotated detections |
| `/ground_truth/odom` | `nav_msgs/msg/Odometry` | Visualization pose |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation clock |
| `/joint_states` | `sensor_msgs/msg/JointState` | Joint state feedback |
| `/tf` | `tf2_msgs/msg/TFMessage` | Coordinate transformations |

The controller subscribes to `/cmd_vel` in its source code. The simulation launch file remaps this subscription to `/autonomous/cmd_vel`, connecting it to the strategy node without modifying the controller itself. Mission status and capture-event communication use transient-local durability, allowing compatible late-joining subscribers to receive retained information.

## 5. Computer Vision and Perception

The perception pipeline uses classical OpenCV image processing, rather than a trained neural network. The `detect_objects()` function operates on image pixels without access to scene object identifiers, ground-truth object positions, or wheel odometry.

```mermaid
flowchart TD
    A[Camera frame] --> B[BGR to HSV conversion]
    B --> C[Red, green and blue masks]
    C --> D[Morphological opening]
    D --> E[External contour extraction]
    E --> F[Area and bounding-box filtering]
    F --> G[Geometric feature calculation]
    G --> H{Valid ball or box?}
    H -->|Yes| I[Object label and image coordinates]
    H -->|No| J[Discard contour]
    I --> K[JSON detections and annotated image]
```

### 5.1 HSV color segmentation

HSV separates hue from saturation and brightness, making color selection easier to express than direct BGR thresholds. OpenCV represents hue on a 0–179 scale and saturation/value on 0–255 scales.

| Object color | Hue | Saturation | Value |
|---|---|---|---|
| Red | 0–12 or 168–179 | 100–255 | 65–255 |
| Green | 35–90 | 90–255 | 45–255 |
| Blue | 95–135 | 100–255 | 45–255 |

Red requires two intervals because its hue wraps around the ends of the OpenCV hue scale. The following excerpt illustrates the implemented thresholding and noise-reduction process:

```python
hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
mask = cv2.inRange(hsv, (95, 100, 45), (135, 255, 255))
kernel = np.ones((3, 3), np.uint8)
mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
```

Morphological opening (erosion followed by dilation) removes small isolated foreground regions. External contours are subsequently extracted from each mask. Contours with area below 18 square pixels, non-positive perimeter, or either bounding-box dimension below 5 pixels are rejected.

### 5.2 Geometric classification

Color alone cannot distinguish a green ball from a green box. The implementation therefore uses contour geometry in addition to color.

**Circularity** measures similarity to a circle:

$$C = \frac{4\pi A}{P^2}$$

where $A$ is contour area and $P$ is contour perimeter. An ideal circle has circularity 1.

**Solidity** measures how much of the convex hull is occupied by the contour:

$$S = \frac{A}{A_{hull}}$$

**Fill ratio** measures occupancy of the bounding rectangle:

$$F = \frac{A}{wh}$$

| Feature | Ball acceptance | Box acceptance |
|---|---|---|
| Color | Red, green or blue | Blue or green |
| Polygon vertices | At least 7 | 4–6 |
| Circularity | At least 0.70 | Not a primary condition |
| Solidity | At least 0.85 | At least 0.92 |
| Aspect ratio | 0.65–1.45 | Additional aspect/fill conditions |
| Fill ratio | Not a primary condition | At least 0.72, with additional shape rules |

The complete box rule also checks whether the aspect ratio is at least 1.35, or whether a four-vertex contour has fill ratio at least 0.82, or whether a five-to-six-vertex contour has aspect ratio 0.8–1.35 and fill ratio at least 0.80. This distinction matters when similar-colored targets appear together.

### 5.3 Detection output

The vision node publishes a list of detected objects with labels such as `red_ball`, `green_ball`, `blue_ball`, `blue_box`, and `green_box`. Each object includes its bounding box, center, pixel area, and shape score. Ball detections additionally contain an enclosing-circle radius. The strategy uses these observations and camera calibration to estimate target geometry. The `shape_score` is a geometric score, not a learned probability or a measured detection accuracy.

## 6. Autonomous Navigation and Motion Control

### 6.1 Camera-relative target estimation

Image-based visual servoing uses observed image features as feedback for motion control. Given a horizontal object center $u$, camera principal point $c_x$, and focal length $f_x$ in pixels, the implementation computes a target bearing using:

$$\theta = \operatorname{atan2}(c_x-u, f_x)$$

An object located away from the camera center produces a nonzero bearing. The robot rotates to reduce the relevant target error. The navigation code also estimates relative depth and lateral position using object geometry and compensates for camera offsets and orientation. Short-term feature prediction helps during partial occlusion; predicted observations alone do not establish successful gate passage.

### 6.2 Angular and linear control

The `servo()` function uses the following angular feedback law:

$$\omega = \operatorname{clip}(2.4e-0.60n-0.10g, -0.65, 0.65)$$

| Symbol | Meaning |
|---|---|
| $e$ | Target bearing error in radians |
| $n$ | Gate-normal orientation correction |
| $g$ | IMU yaw rate in rad/s |
| $\omega$ | Angular velocity command in rad/s |

The yaw-rate term damps rotation, while saturation limits the angular command. Forward velocity is reduced as the target moves farther from the desired heading:

$$v = v_{ref}\max(0,\cos(e))^3$$

This expression applies when the absolute bearing error is below 0.65 rad; otherwise the forward command is zero. It encourages the robot to align before advancing. Other mission phases use specialized turning, heading-hold and local waypoint controls.

Relevant implementation excerpt (formatted for readability):

```python
self.command.angular.z = clamp(
    2.4 * error - 0.60 * normal - 0.10 * self.gyro,
    -0.65, 0.65
)
self.command.linear.x = (
    (speed or self.speed) * max(0.0, math.cos(error)) ** 3
    if abs(error) < 0.65 else 0.0
)
```

This is a feature-based feedback controller with gyro damping, not a complete PID controller: the displayed law has no integral term.

### 6.3 Differential-drive kinematics

The standard differential-drive model explains how a body velocity command becomes wheel motion. For wheel radius $r$ and wheel separation $L$:

$$\omega_R = \frac{v+L\omega/2}{r},\qquad \omega_L = \frac{v-L\omega/2}{r}$$

The inverse relationship is:

$$v = \frac{r}{2}(\omega_R+\omega_L),\qquad \omega = \frac{r}{L}(\omega_R-\omega_L)$$

For this robot, $r=0.034$ m and $L=0.15189$ m. As a theoretical example, straight motion at 0.10 m/s requires both wheels to rotate at approximately 2.94 rad/s (28.1 rpm), assuming no slip. These equations explain the drive model; the strategy itself publishes `Twist` messages and the Gazebo plugin performs wheel actuation.

## 7. Mission Execution and State Machine

The strategy separates overall mission state (`WAITING`, `RUNNING`, `COMPLETED`, `FAULT`) from the active mission phase. This avoids treating every maneuver as an independent mission state. The following diagram summarizes the default assisted execution path, rather than every internal transition.

```mermaid
flowchart TD
    A[WAITING: sensor readiness] --> B[RUNNING: GATES]
    B --> C{Ten gates confirmed?}
    C -->|No| B
    C -->|Yes| D[CLEAR_VIEW]
    D --> E[BLUE_CAPTURE]
    E --> F[PHOTO_TRANSFER]
    F --> G[GREEN_CAPTURE]
    G --> H[GAP_ASSIST]
    H --> I[DOCK]
    I --> J[COMPLETED: zero velocity]
    B -.-> K[FAULT: zero velocity]
    H -.-> K
    I -.-> K
```

| Phase | Engineering purpose |
|---|---|
| `GATES` | Associate colored balls, estimate gate geometry, align, cross and confirm passage. |
| `CLEAR_VIEW` | Advance while holding heading to obtain a clearer view of the next target. |
| `BLUE_CAPTURE` | Approach the blue box and authorize image capture after gate completion. |
| `PHOTO_TRANSFER` | Execute a local maneuver toward the green photo position. |
| `GREEN_CAPTURE` | Authorize the green photo after the blue capture is confirmed. |
| `GAP_ASSIST` | Use local wheel-odometry and IMU assistance to traverse the passage. |
| `DOCK` | Locate the blue-ball docking arrangement, approach and align the robot. |

When `gap_assist:=false`, visual alternatives include `GAP_APPROACH`, `GAP_REFRAME`, and `GAP_PASS`. Course A and B share the same strategy implementation but use different course configuration and side conventions.

### 7.1 Automatic image capture

The strategy communicates capture permissions through `/autonomous/status`. The vision node saves the authorized image and publishes a capture event through `/camera/captures`. Mission identification and capture-color information help coordinate the required blue-before-green order. Images are stored as timestamped JPEG files in the configured capture directory. This handshake links mission decisions to evidence acquisition instead of saving arbitrary frames continuously.

### 7.2 Docking

Docking uses blue-ball observations to derive a target alignment. The robot searches for the docking features, approaches the target and performs final alignment. The implementation includes a settling interval before reporting `COMPLETED`. The terminal state commands zero velocity rather than continuing to drive after docking.

## 8. Software Safety Mechanisms

| Protection | Configured behavior |
|---|---|
| Controller linear limit | ±0.30 m/s |
| Controller angular limit | ±1.50 rad/s |
| Command timeout | Zero command after 0.5 s without a fresh command |
| Invalid numeric velocity | Reject non-finite linear/angular values and use zero command |
| Stale IMU | Pause motion after 0.3 s; fault after 1 s |
| Stale camera detections | Pause motion after 0.6 s; fault after 3 s |
| Target search timeout | Fault after 35 s of unsuccessful search |
| Turn-stall detection | Fault if commanded turning persists without sufficient measured yaw rate for over 3 s |
| Mission timeout | 600 s |
| Terminal mission state | Zero velocity on `COMPLETED` or `FAULT` |

The controller's limits are separate from the strategy's more restrictive reference speed and visual-servo limits. These software safeguards improve robustness but do not replace hardware emergency stops, motor protection, or physical safety validation.

## 9. Repository Structure

```text
ASRC-Project-1/
├── README.md
├── .gitignore
├── docs/images/                  # Simulation screenshots
└── src/
    ├── simulation/
    │   ├── launch/
    │   │   ├── a.launch.py
    │   │   ├── b.launch.py
    │   │   └── simulation.launch.py
    │   ├── scripts/
    │   │   ├── vision            # Image processing and capture
    │   │   ├── simulation        # Autonomous strategy
    │   │   ├── controller        # Command relay and limits
    │   │   └── visualize         # Visualization
    │   ├── config/               # ROS parameters, bridge and RViz
    │   ├── urdf/asrc_robot.urdf   # Robot description
    │   ├── meshes/               # STL geometry
    │   ├── worlds/               # Course A and B SDF files
    │   ├── captures/             # Captured JPEG images
    │   ├── src/                  # C++ capture notification plugin
    │   ├── CMakeLists.txt
    │   └── package.xml
    └── strategy/
        ├── launch/               # Standalone physical-robot strategy
        ├── scripts/              # Vision, motion and local assistance
        ├── config/
        ├── tests/                # Module and standalone checks
        ├── CMakeLists.txt
        └── package.xml
```

The packages are independent copies: changing `simulation` does not automatically change `strategy`. Generated `build/`, `install/` and `log/` directories should remain local and be regenerated using Colcon.

## 10. Installation

### 10.1 Prerequisites

Use Ubuntu 24.04 LTS and install ROS 2 Jazzy following the [official installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). After configuring the ROS package repository:

```bash
sudo apt update
sudo apt install -y git ros-jazzy-desktop ros-dev-tools ros-jazzy-ros-gz
source /opt/ros/jazzy/setup.bash
```

### 10.2 Clone and resolve dependencies

```bash
git clone https://github.com/melanicandra/ASRC-Project-1.git ~/asrc
cd ~/asrc
```

If the workspace already exists, use the existing directory instead of cloning again. Initialize rosdep only if it has not previously been initialized:

```bash
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
```

The package manifests declare ROS, OpenCV, NumPy, Qt, and Gazebo integration dependencies. ROS dependency resolution requires internet access and a working APT configuration.

### 10.3 Build and source the workspace

```bash
cd ~/asrc
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep -E '^(simulation|strategy)$'
```

Both package names should appear after a successful build. Source ROS and the workspace again in each new terminal, unless already configured in the shell startup file.

## 11. Running and Monitoring the Simulation

### 11.1 Launch Course A or Course B

```bash
source /opt/ros/jazzy/setup.bash
source ~/asrc/install/setup.bash
ros2 launch simulation a.launch.py
```

Stop the current launch using `Ctrl+C` before switching to the other course:

```bash
ros2 launch simulation b.launch.py
```

Only one complete simulation should run per ROS domain. The default launch starts the robot, Gazebo integration, perception, autonomous strategy and visualization. Motion begins when the required sensor data is available.

### 11.2 Launch configuration

| Argument | Default | Description |
|---|---|---|
| `speed` | `0.10` | Main reference speed in m/s |
| `gui` | `true` | Gazebo graphical interface |
| `rviz` | `true` | RViz2 visualization |
| `camera_window` | `true` | OpenCV camera window |
| `gap_assist` | `true` | Local photo transfer and gap assistance |
| `perception` | `true` | Perception component |
| `use_sim_time` | `true` | Simulation clock |
| `capture_dir` | `~/asrc/src/simulation/captures` | Image output directory |

Example of a lighter simulation without RViz:

```bash
ros2 launch simulation a.launch.py rviz:=false
```

### 11.3 Runtime monitoring

Open another terminal and source the environment. Run the following diagnostic commands individually (continuous commands can be stopped using `Ctrl+C`):

```bash
source /opt/ros/jazzy/setup.bash
source ~/asrc/install/setup.bash
ros2 node list
ros2 topic list
ros2 topic echo /autonomous/status
```

```bash
ros2 topic hz /camera/image_raw
ros2 topic echo /autonomous/cmd_vel
ros2 topic info /robot/cmd_vel --verbose
```

Use `rqt_graph` to inspect publisher–subscriber connections if installed. The JSON status provides information such as `state`, `phase`, `gates_passed`, `capture_done`, `docking_phase`, `feature_source`, and `reason`. These fields are particularly useful when distinguishing missing detections from a control or mission-transition problem.

## 12. Simulation Documentation

### 12.1 Environment and visualization

| Gazebo simulation | RViz2 visualization |
| :---: | :---: |
| <img src="docs/images/simulation.png" alt="Gazebo simulation" width="100%"> | <img src="docs/images/rviz.png" alt="RViz2 visualization" width="100%"> |
| Robot and simulated environment | Robot model and visualization data |

### 12.2 Perception and communication

| Camera perception | ROS 2 node graph |
| :---: | :---: |
| <img src="docs/images/camera.png" alt="Camera perception" width="100%"> | <img src="docs/images/ros_graph.png" alt="ROS 2 graph" width="100%"> |
| Visual inspection of object detections | Inspection of node and topic connections |

### 12.3 Automatic capture examples

The following two JPEG files were included in the supplied project archive. They illustrate the capture output format; they are not evidence that a new run completed both courses.

| Blue box | Green box |
| :---: | :---: |
| <img src="src/simulation/captures/box_biru_20261027_215928_476500.jpg" alt="Blue box capture" width="100%"> | <img src="src/simulation/captures/box_hijau_20261027_215947_674369.jpg" alt="Green box capture" width="100%"> |
| First inspection target | Second inspection target |

## 13. Performance Evaluation

A reproducible evaluation should run Course A and Course B independently using the same reference speed and launch configuration. Record the mission start and terminal status, monitor the gate count, verify the generated photographs and observe whether the robot contacts obstacles during local maneuvers.

| Metric | Acceptance criterion | Course A | Course B |
|---|---|---|---|
| Gate traversal | 10 confirmed gates | Not recorded | Not recorded |
| Blue-box capture | Valid JPEG generated | Not recorded | Not recorded |
| Green-box capture | Valid JPEG after blue capture | Not recorded | Not recorded |
| Gap traversal | Passage completed without observed contact | Not recorded | Not recorded |
| Docking | `COMPLETED` status and stopped robot | Not recorded | Not recorded |
| Mission duration | Within configured 600 s timeout | Not recorded | Not recorded |

The table explicitly separates intended acceptance criteria from measured results. No mission success rate, detection accuracy or execution duration is claimed without corresponding test records.

For repeated trials, mission success rate can be calculated as the number of completed runs divided by the total number of attempted runs, multiplied by 100%. Gate completion can be reported as confirmed gates divided by ten. Camera throughput can be measured using `ros2 topic hz`, while command stability can be examined from recorded `Twist` messages. These are proposed evaluation methods rather than additional algorithms implemented in the repository.

## 14. Physical Robot Integration and Future Work

The standalone `strategy` package provides an initial basis for physical-robot experiments. It does not launch Gazebo or RViz and uses real time by default. The simulation and physical-robot strategy packages do not import each other.

Before any physical trial, independent camera, IMU, encoder and motor drivers must be available. Camera calibration, IMU orientation, sensor offsets, odometry scale and motor direction must be verified. The strategy publishes `/autonomous/cmd_vel`; hardware interfaces and independent emergency-stop mechanisms must be validated before permitting motor motion.

### Current limitations

- Fixed HSV thresholds may be sensitive to illumination, shadows and camera color response.
- Geometric range estimates depend on calibration and expected object geometry.
- Partial occlusion can make gate association ambiguous.
- Wheel slip and odometry drift may affect local assisted maneuvers.
- Simulation results do not establish physical robot performance or safety.

### Future improvements

Potential extensions include adaptive color segmentation, more robust feature association, repeated-test logging and quantitative comparison of assisted versus purely visual navigation. Physical integration should be followed by controlled low-speed testing and calibration. These are proposed developments, not existing verified features.

## 15. Conclusion

This project demonstrates a modular architecture for autonomous mobile robot navigation through the integration of ROS 2 communication, camera-based perception, IMU feedback, local odometry assistance, mission-state coordination and differential-drive actuation. The central contribution of the implementation is the connection between observable environmental features and sequential motion decisions, with separate software safeguards for stale sensor data and velocity commands.

The simulation provides a practical environment for understanding how an intelligent robot senses, processes, decides and acts. Quantitative conclusions about reliability and mission performance require recorded Course A and Course B trials.

## 16. References and Acknowledgments

- [ROS 2 Jazzy documentation](https://docs.ros.org/en/jazzy/)
- [Gazebo Harmonic documentation](https://gazebosim.org/docs/harmonic/)
- [OpenCV documentation](https://docs.opencv.org/4.x/)
- [Simulation package source](src/simulation/)
- [Standalone strategy package source](src/strategy/)

The supplied ASRC package manifests identify **Wildan** as maintainer and declare a BSD license. This repository documents the supplied implementation and student simulation work; original code attribution and applicable license terms should be retained.

**Documentation:** Melani Candra S — 4222401034  
**Study Program:** Robotics Engineering  
**Institution:** Politeknik Negeri Batam  
**Course:** Arsitektur dan Sistem Robot Cerdas

---

<div align="center">

*ASRC Project 1 — From visual perception to autonomous action.*

</div>
