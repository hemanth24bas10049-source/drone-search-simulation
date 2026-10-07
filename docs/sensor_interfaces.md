# Sensor and Command Interfaces

## Standardized ROS 2 Interfaces

| Topic | Message Type | Purpose |
|---|---|---|
| `/drone/sensors/imu` | `sensor_msgs/msg/Imu` | Inertial measurements |
| `/drone/sensors/lidar` | `sensor_msgs/msg/LaserScan` | 360 degree obstacle sensing |
| `/drone/sensors/rgb/image` | `sensor_msgs/msg/Image` | RGB camera |
| `/drone/sensors/thermal/image` | `sensor_msgs/msg/Image` | Thermal camera |
| `/drone/sensors/uwb/range` | `std_msgs/msg/Float32` | Range to UWB reference |
| `/drone/sensors/co2/concentration` | `std_msgs/msg/Float32` | Simulated CO2 concentration |
| `/drone/sensors/mimo/radial_velocity` | `std_msgs/msg/Float32` | Simulated radar radial velocity |
| `/drone/sensors/mimo/structural_motion` | `std_msgs/msg/Bool` | Simulated structural motion detection |
| `/drone/sensors/communication/connected` | `std_msgs/msg/Bool` | Communication availability |
| `/drone/state/odometry` | `nav_msgs/msg/Odometry` | Drone position and velocity |
| `/drone/cmd/velocity` | `geometry_msgs/msg/Twist` | Autonomy flight command |

## Sensor Rates

Approximate configured rates:

- IMU: 200 Hz
- LiDAR: 10 Hz
- RGB camera: 30 Hz
- Thermal camera: 30 Hz
- UWB: 10 Hz
- CO2: 10 Hz
- MIMO radar: 10 Hz
- Communication status: 10 Hz
- Odometry: Gazebo simulation rate

The exact effective rate can vary slightly due to simulation and ROS scheduling.

## IMU

Topic:

`/drone/sensors/imu`

Type:

`sensor_msgs/msg/Imu`

The IMU is attached to the drone base link.

The acceleration data includes gravity when the drone is stationary.

## LiDAR

Topic:

`/drone/sensors/lidar`

Type:

`sensor_msgs/msg/LaserScan`

Configuration:

- 360 degree horizontal field
- Single vertical scan
- Approximate rate: 10 Hz
- Minimum range: 0.3 m
- Maximum range: 30 m

The LiDAR is intended primarily for obstacle detection and avoidance.

## RGB Camera

Topic:

`/drone/sensors/rgb/image`

Type:

`sensor_msgs/msg/Image`

Configuration:

- Resolution: 640 x 480
- Encoding: RGB8
- Approximate rate: 30 Hz

## Thermal Camera

Topic:

`/drone/sensors/thermal/image`

Type:

`sensor_msgs/msg/Image`

Configuration:

- Resolution: 320 x 240
- Encoding: mono16
- Approximate rate: 30 Hz

The thermal sensor is currently a simulation abstraction suitable for algorithm development.

## UWB

Topic:

`/drone/sensors/uwb/range`

Type:

`std_msgs/msg/Float32`

The value represents the simulated Euclidean distance between the drone and the fixed UWB reference point.

## CO2

Topic:

`/drone/sensors/co2/concentration`

Type:

`std_msgs/msg/Float32`

The concentration field is synthetically generated from the drone position relative to a simulated source.

It is intended for search algorithm development rather than physical sensor modelling.

## MIMO Radar

Radial velocity:

`/drone/sensors/mimo/radial_velocity`

Type:

`std_msgs/msg/Float32`

Structural motion:

`/drone/sensors/mimo/structural_motion`

Type:

`std_msgs/msg/Bool`

The current implementation is a synthetic radar abstraction.

## Communication

Topic:

`/drone/sensors/communication/connected`

Type:

`std_msgs/msg/Bool`

`true` indicates that the simulated communication link is available.

## Odometry

Topic:

`/drone/state/odometry`

Type:

`nav_msgs/msg/Odometry`

This provides simulated drone position, orientation and velocity.

## Flight Command

Topic:

`/drone/cmd/velocity`

Type:

`geometry_msgs/msg/Twist`

- Frame convention: Body frame. Linear and angular velocity commands are passed directly to Gazebo's `MulticopterVelocityControl` without coordinate-frame transformation.
The autonomy algorithm should publish velocity commands here.

Example:

```bash
ros2 topic pub -r 10 /drone/cmd/velocity geometry_msgs/msg/Twist \
"{linear: {x: 0.0, y: 0.0, z: 0.5}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
