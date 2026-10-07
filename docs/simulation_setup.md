# Simulation Setup

## Environment

The current development environment is:

- Windows 11
- WSL2
- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Sim Harmonic
- gz-sim8
- Python 3
- colcon
- ament_cmake

Gazebo GUI is intentionally disabled because of OpenGL/D3D12 issues observed under the current WSL2 configuration.

The simulation therefore runs using the Gazebo server:

`gz sim -s`

## Workspace

Default workspace:

`~/drone_search_ws`

Package:

`drone_search_sim`

## Build

From the workspace:

```bash
cd ~/drone_search_ws

colcon build --packages-select drone_search_sim --symlink-install
