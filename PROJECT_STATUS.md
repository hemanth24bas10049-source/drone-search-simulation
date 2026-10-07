# Project Status

## Current Status

The Gazebo and ROS 2 simulation infrastructure is operational and ready for higher-level autonomy algorithm integration.

Current baseline: 0.1.0

Repository status: Private

## Completed

### Simulation environment
- Gazebo Sim Harmonic / gz-sim8 environment configured
- Bounded search environment created
- Ground, lighting, boundary walls and obstacles implemented
- UWB reference anchor included
- Headless server launch configured for WSL2

### Drone
- Custom quadrotor search drone implemented
- Four rotor propulsion system configured
- Multicopter motor models configured
- Multicopter velocity controller configured
- ROS velocity command path validated
- Odometry path validated

### Sensors
The following sensor interfaces are operational:

- IMU
- 360 degree LiDAR
- RGB camera
- Thermal camera
- UWB range abstraction
- CO2 concentration abstraction
- MIMO radar abstraction
- Communication status
- Odometry

### ROS 2 integration
- Gazebo to ROS 2 bridges configured
- ROS 2 to Gazebo command bridge configured
- Standardized `/drone/...` interfaces established
- Sensor relay nodes implemented
- Flight command interface implemented
- Automatic simulation unpause implemented
- One-command launch implemented

### Validation
The following have been individually validated:

- IMU data
- LiDAR data
- RGB image data
- Thermal image data
- UWB range
- CO2 concentration
- MIMO radial velocity
- MIMO structural motion
- Communication status
- Odometry
- Velocity command propagation to Gazebo
- Drone motion resulting from velocity commands
- Automated launch

## Current Handoff Point

The simulation infrastructure is now ready for the higher-level autonomy stack.

The next development stage is owned primarily by the autonomy/search algorithm side.

The teammate can begin integrating:

- BCD-RAP search and coverage logic
- Obstacle avoidance
- Sensor fusion
- Search target detection and decision logic
- Mission-level behavior
- Velocity command generation

The expected command interface is:

`/drone/cmd/velocity`

The autonomy software should publish:

`geometry_msgs/msg/Twist`

to this topic.

The simulation infrastructure converts this command into the Gazebo flight controller command.

## Work Intentionally Deferred

The following are not considered blockers for algorithm integration:

- Fine flight drift tuning
- Detailed flight dynamics refinement
- Battery model
- Battery-aware return-to-home logic
- Emergency mission manager
- Final mission state machine
- Advanced performance optimization
- Full sensor realism improvements

These can be developed after the core autonomy stack is integrated.

## Important Constraints

Do not change the following without a specific reason:

- Gazebo version
- ROS 2 distribution
- Rotor direction configuration
- Standardized ROS topic names
- Existing sensor interfaces
- Gazebo Sensors system
- Flight command bridge
- Multicopter velocity controller

Changes to these components can break the validated integration boundary.

## Handoff Definition

The infrastructure side of the project is considered ready when a clean checkout can:

1. Build successfully.
2. Launch the simulation with one command.
3. Produce all standardized sensor topics.
4. Accept `/drone/cmd/velocity`.
5. Produce `/drone/state/odometry`.
6. Allow the autonomy algorithm to operate without modifying Gazebo internals.

At this point, the autonomy algorithm can be developed independently of the simulation implementation.
