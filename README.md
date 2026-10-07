# Drone Search Simulation

A ROS 2 and Gazebo based simulation environment for testing autonomous aerial robotics systems, with a focus on search, sensing, obstacle avoidance, and mission-level autonomy.

The simulation provides a controlled environment in which a simulated search drone interacts with obstacles and a multi-sensor suite. Sensor data is exposed through standardized ROS 2 interfaces so that higher-level autonomy and search algorithms can be developed and tested independently of the Gazebo implementation.

> **Project status:** Active development
> **Repository:** Private
> **Current baseline:** `0.1.0`

---

## 1. Overview

The project is designed as a modular simulation platform for an autonomous search drone.

The simulation currently includes:

* A bounded Gazebo search environment
* A custom quadrotor search drone
* Flight dynamics and rotor-based propulsion
* IMU
* 360° LiDAR
* RGB camera
* Thermal camera
* UWB range estimation
* CO₂ concentration sensing
* MIMO radar abstraction
* Odometry
* Communication status abstraction
* ROS 2 sensor interfaces
* ROS-Gazebo bridges
* Flight command interface
* Automated headless simulation launch

The architecture separates the simulated hardware layer from the autonomy layer. This allows the search and obstacle avoidance algorithms to consume standardized ROS 2 topics without depending directly on Gazebo-specific interfaces.

---

## 2. System Architecture

The current high-level architecture is:

```text
                         ┌───────────────────────┐
                         │      Gazebo Sim       │
                         │                       │
                         │  Search Environment   │
                         │  Search Drone         │
                         │  Obstacles / Walls    │
                         │  Sensors              │
                         └───────────┬───────────┘
                                     │
                                     ▼
                         ┌───────────────────────┐
                         │  ROS-Gazebo Bridges   │
                         └───────────┬───────────┘
                                     │
                                     ▼
                    ┌────────────────────────────────┐
                    │       Standard ROS 2 Topics    │
                    │                                │
                    │  IMU                           │
                    │  LiDAR                         │
                    │  RGB / Thermal                 │
                    │  UWB                           │
                    │  CO₂                           │
                    │  MIMO Radar                    │
                    │  Odometry                      │
                    │  Communication Status           │
                    └───────────────┬────────────────┘
                                    │
                                    ▼
                    ┌────────────────────────────────┐
                    │ Search / Autonomy Algorithms    │
                    │                                │
                    │ BCD-RAP                         │
                    │ Obstacle Avoidance              │
                    │ Sensor Fusion                    │
                    │ Mission Logic                    │
                    └───────────────┬────────────────┘
                                    │
                         /drone/cmd/velocity
                                    │
                                    ▼
                    ┌────────────────────────────────┐
                    │       Flight Interface         │
                    └───────────────┬────────────────┘
                                    │
                                    ▼
                    ┌────────────────────────────────┐
                    │       ROS-Gazebo Bridge        │
                    └───────────────┬────────────────┘
                                    │
                                    ▼
                    ┌────────────────────────────────┐
                    │ Multicopter Velocity Control   │
                    │                                │
                    │ Rotor Motor Models             │
                    │        ↓                       │
                    │     Drone Motion               │
                    └────────────────────────────────┘
```

---

## 3. Software Environment

The current simulation has been developed and tested with:

| Component              | Version / Environment    |
| ---------------------- | ------------------------ |
| Host OS                | Windows 11               |
| Linux environment      | WSL2                     |
| Linux distribution     | Ubuntu 24.04 LTS         |
| ROS 2                  | Jazzy                    |
| Gazebo                 | Gazebo Sim / Harmonic    |
| Gazebo transport       | `gz-sim8`                |
| Build system           | `colcon` + `ament_cmake` |
| Primary language       | Python                   |
| Simulation description | SDF                      |

The project is currently intended to run in a headless Gazebo configuration under WSL2.

The Gazebo GUI is deliberately disabled in the automated launch configuration because of graphics/OpenGL compatibility issues under the current WSL2 environment. The Gazebo simulation server itself runs correctly.

---

## 4. Package Structure

```text
drone_search_sim/
│
├── CMakeLists.txt
├── package.xml
├── README.md
├── .gitignore
│
├── launch/
│   └── simulation.launch.py
│
├── models/
│   └── search_drone/
│       ├── model.config
│       └── model.sdf
│
├── scripts/
│   ├── communication_status.py
│   ├── co2_sensor.py
│   ├── flight_interface.py
│   ├── imu_relay.py
│   ├── lidar_relay.py
│   ├── mimo_radar.py
│   ├── odometry_relay.py
│   ├── rgb_camera_relay.py
│   ├── thermal_camera_relay.py
│   └── uwb_range.py
│
└── worlds/
    └── search_world.sdf
```

---

## 5. Simulation Environment

The simulation world contains:

* A bounded operating area
* Ground plane
* Lighting
* Four boundary walls
* Multiple static obstacles
* A fixed UWB anchor
* The `search_drone` model

The environment is intended to provide a controlled test space for search and obstacle avoidance algorithms.

The current world is deliberately deterministic enough for repeatable development and testing while still providing obstacles and sensor interactions relevant to autonomous flight.

---

## 6. Search Drone

The simulated platform is a custom quadrotor model named:

```text
search_drone
```

The model includes:

* Main body
* Four rotors
* Rotor motor models
* Multicopter velocity control
* IMU
* 360° LiDAR
* RGB camera
* Thermal camera

The drone accepts velocity commands through the ROS 2 command interface:

```text
/drone/cmd/velocity
```

These commands are processed by the flight interface and passed to Gazebo through the ROS-Gazebo bridge.

---

## 7. ROS 2 Interfaces

The project exposes standardized ROS 2 interfaces for the autonomy layer.

### Sensors

| Topic                                    | Message Type                | Purpose                      |
| ---------------------------------------- | --------------------------- | ---------------------------- |
| `/drone/sensors/imu`                     | `sensor_msgs/msg/Imu`       | Inertial measurements        |
| `/drone/sensors/lidar`                   | `sensor_msgs/msg/LaserScan` | 360° range sensing           |
| `/drone/sensors/rgb/image`               | `sensor_msgs/msg/Image`     | RGB camera data              |
| `/drone/sensors/thermal/image`           | `sensor_msgs/msg/Image`     | Thermal camera data          |
| `/drone/sensors/uwb/range`               | `std_msgs/msg/Float32`      | UWB range estimate           |
| `/drone/sensors/co2/concentration`       | `std_msgs/msg/Float32`      | CO₂ concentration            |
| `/drone/sensors/mimo/radial_velocity`    | `std_msgs/msg/Float32`      | Radar radial velocity        |
| `/drone/sensors/mimo/structural_motion`  | `std_msgs/msg/Bool`         | Structural motion indication |
| `/drone/sensors/communication/connected` | `std_msgs/msg/Bool`         | Communication status         |

### State

```text
/drone/state/odometry
```

Message type:

```text
nav_msgs/msg/Odometry
```

### Command

```text
/drone/cmd/velocity
```

Message type:

```text
geometry_msgs/msg/Twist
```

Reserved mission-level interfaces are planned for future development.

---

## 8. Launching the Simulation

Clone the repository into a ROS 2 workspace and build the package.

From the workspace:

```bash
cd ~/drone_search_ws
colcon build --packages-select drone_search_sim --symlink-install
```

Source ROS 2 and the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/drone_search_ws/install/setup.bash
```

Launch the simulation:

```bash
ros2 launch drone_search_sim simulation.launch.py
```

The launch file automatically:

1. Starts Gazebo in server-only mode.
2. Configures the Gazebo model resource path.
3. Starts the ROS-Gazebo bridges.
4. Starts the sensor relay nodes.
5. Starts the custom sensor abstraction nodes.
6. Starts the flight interface.
7. Automatically unpauses the simulation after startup.

---

## 9. Verifying the Simulation

After launching, the standardized ROS 2 interfaces can be checked with:

```bash
ros2 topic list | grep '^/drone/'
```

The expected interface set currently includes:

```text
/drone/cmd/velocity
/drone/sensors/co2/concentration
/drone/sensors/communication/connected
/drone/sensors/imu
/drone/sensors/lidar
/drone/sensors/mimo/radial_velocity
/drone/sensors/mimo/structural_motion
/drone/sensors/rgb/image
/drone/sensors/thermal/image
/drone/sensors/uwb/range
/drone/state/odometry
```

Individual interfaces can be inspected using:

```bash
ros2 topic echo /drone/sensors/imu --once
```

or:

```bash
ros2 topic echo /drone/state/odometry --once
```

---

## 10. Flight Command Interface

The autonomy layer sends velocity commands through:

```text
/drone/cmd/velocity
```

using:

```text
geometry_msgs/msg/Twist
```

The `flight_interface.py` node converts the ROS command into the Gazebo-specific flight command interface.

The command path is:

```text
/drone/cmd/velocity
        ↓
flight_interface.py
        ↓
ROS-Gazebo bridge
        ↓
/search_drone/gazebo/command/twist
        ↓
MulticopterVelocityControl
        ↓
Rotor motor models
        ↓
Drone motion
```

The command interface has bounded velocity inputs to prevent unreasonable command values from being passed directly to the simulated flight controller.

---

## 11. Current Development Status

### Completed

* Gazebo search environment
* Search drone model
* Rotor-based propulsion model
* Multicopter velocity control
* IMU integration
* 360° LiDAR integration
* RGB camera integration
* Thermal camera integration
* UWB range abstraction
* CO₂ sensor abstraction
* MIMO radar abstraction
* Communication status abstraction
* Odometry integration
* ROS-Gazebo sensor bridges
* Standardized ROS 2 sensor interfaces
* Flight command interface
* ROS-Gazebo flight command bridge
* Automated headless launch
* Automatic simulation unpause
* Initial end-to-end flight command validation

### Under Development

* Integration of the BCD-RAP search algorithm
* Search mission execution
* Obstacle avoidance integration
* Sensor fusion and mission-level logic

### Planned

* Mission manager
* Battery and power modelling
* Return-to-home behaviour
* Emergency handling
* Flight control refinement
* Systematic validation scenarios
* Performance evaluation

---

## 12. Known Limitations

### Gazebo GUI

The automated launch currently uses Gazebo server-only mode:

```bash
gz sim -s
```

The GUI is not launched because the current WSL2 graphics environment has demonstrated OpenGL/D3D12 compatibility issues.

### Flight Dynamics

The simulated drone exhibits positional drift during flight. The basic command path and motion response have been validated, but flight tuning has intentionally been deferred until the higher-level autonomy stack is integrated.

### Synthetic Sensor Models

Some sensors are represented using simulation abstractions rather than detailed physical sensor models. These interfaces are intended to provide realistic-enough data structures and behaviour for algorithm development.

---

## 13. Development Philosophy

The simulation follows a modular architecture where Gazebo-specific implementation details are separated from the autonomy layer.

The intended interface is:

```text
Gazebo implementation
        ↓
ROS 2 standardized interfaces
        ↓
Autonomy algorithms
```

This allows the search and obstacle avoidance algorithms to be developed independently of the underlying simulation implementation.

Changes to the simulation should therefore preserve the standardized ROS 2 interfaces unless there is a deliberate architectural reason to modify them.

---

## 14. Development Workflow

The repository uses Git for version control.

The recommended development workflow is:

```text
Make one logical change
        ↓
Build
        ↓
Run simulation
        ↓
Validate the affected interface
        ↓
Review git diff
        ↓
Commit
        ↓
Push to private repository
```

The repository is currently maintained as a private project.

---

## 15. Project Roadmap

The broad development sequence is:

```text
Simulation Foundation
        ↓
Sensor Integration
        ↓
ROS 2 Interface Standardization
        ↓
Flight Command Interface
        ↓
BCD-RAP Integration
        ↓
Obstacle Avoidance
        ↓
Sensor Fusion
        ↓
Mission Management
        ↓
Battery / Return-to-Home
        ↓
Validation Scenarios
        ↓
Performance Evaluation
```

---

## 16. License

This project is currently maintained as proprietary work.

No open-source license is currently granted.

---

## 17. Repository Status

Current baseline:

```text
Version: 0.1.0
Git branch: main
Initial commit: Initial working drone search simulation
Repository visibility: Private
```

The repository should be treated as an active development project. Features listed under "Under Development" and "Planned" should not be interpreted as completed functionality.
