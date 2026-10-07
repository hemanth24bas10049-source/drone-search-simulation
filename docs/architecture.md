# System Architecture

## Overview

The simulation is divided into four major layers:

1. Gazebo simulation
2. ROS 2 interface layer
3. Autonomy and perception layer
4. Flight command interface

The purpose of this separation is to allow the autonomy algorithm to operate through standardized ROS 2 interfaces without depending directly on Gazebo implementation details.

## Data Flow

Gazebo world
|
v
Simulated drone and sensors
|
v
ROS-Gazebo bridges
|
v
Standardized ROS 2 sensor interfaces
|
v
Autonomy / search / obstacle avoidance / sensor fusion
|
v
`/drone/cmd/velocity`
|
v
`flight_interface.py`
|
v
ROS-Gazebo command bridge
|
v
Gazebo MulticopterVelocityControl
|
v
Rotor motor models
|
v
Drone motion
|
v
Odometry and sensors

## Gazebo Layer

Gazebo is responsible for:

- World physics
- Drone dynamics
- Rotor motor models
- Obstacle geometry
- Sensor simulation
- Ground and boundary interaction

The world is defined in:

`worlds/search_world.sdf`

The drone model is located under:

`models/search_drone/`

## ROS-Gazebo Bridge Layer

Direct bridges translate Gazebo transport messages into ROS 2 messages and vice versa.

Sensor direction:

Gazebo -> ROS 2

Flight command direction:

ROS 2 -> Gazebo

The bridge configuration is contained in:

`launch/simulation.launch.py`

## Standardized ROS Layer

The autonomy stack should interact only with the standardized `/drone/...` interfaces.

This prevents the algorithm from becoming dependent on Gazebo-specific topic names.

## Autonomy Layer

The autonomy layer is expected to contain:

- Search and coverage algorithm
- Obstacle avoidance
- Sensor fusion
- Target detection
- Mission logic
- Decision making

The autonomy layer should consume standardized sensor topics and publish velocity commands.

## Flight Interface

`flight_interface.py` subscribes to:

`/drone/cmd/velocity`

Message type:

`geometry_msgs/msg/Twist`

It applies safety limits and publishes the corresponding Gazebo command.

The autonomy algorithm therefore does not need to communicate directly with Gazebo.

## Design Principle

The simulation implementation and autonomy algorithm should remain loosely coupled.

The autonomy algorithm should not:

- Modify Gazebo SDF files for normal operation
- Publish directly to Gazebo transport topics
- Depend on Gazebo-specific sensor topic names
- Modify bridge configuration unless an interface requirement changes

The simulation infrastructure should provide a stable interface for the autonomy stack.
