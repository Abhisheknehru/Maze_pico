# ros-gz-crazyflie

> Disclaimer: This project is experimental and prone to errors as it is not regularly maintained. Please start a ticket if you encounter any issues but do expect limited support

Tested on:
* ROS 2 Humble with Gazebo Harmonic (2024/09/02)
* ROS 2 Jazzy with Gazebo Harmonic (2025/06/02)
* ROS 2 Ionic with Gazebo Ionic (2025/06/02)

## Features

* Crazyflie drone simulation in Gazebo
* **Maze world** with 12 obstacle boxes and an overhead camera
* **Simple mapper** — builds a 2D occupancy grid from the multi-ranger LaserScan
* RViz pre-configured with Grid, TF, Odometry, LaserScan, and Map displays

## Setup

Make a workspace and clone this repo:

    mkdir -p ~/ros2_ws/src
    cd ~/ros2_ws/src
    git clone https://github.com/knmcguire/ros_gz_crazyflie

Clone the crazyflie simulation repo and set the resource path:

    cd ~/
    git clone https://github.com/bitcraze/crazyflie-simulation.git
    export GZ_SIM_RESOURCE_PATH=~/crazyflie-simulation/simulator_files/gazebo/

> To make `GZ_SIM_RESOURCE_PATH` permanent, add it to your `~/.bashrc`:
>
>     echo 'export GZ_SIM_RESOURCE_PATH=~/crazyflie-simulation/simulator_files/gazebo/' >> ~/.bashrc
>     source ~/.bashrc

Build the workspace:

    cd ~/ros2_ws/
    colcon build
    source install/setup.bash

## Running

Before launching, always source the workspace in every new terminal:

    source ~/ros2_ws/install/setup.bash

### Default world

    ros2 launch ros_gz_crazyflie_bringup crazyflie_simulation.launch.py

### Maze world (with mapper and RViz)

    ros2 launch ros_gz_crazyflie_bringup crazyflie_simulation.launch.py world:=crazyflie_maze_world

### Launch directly with Gazebo (no ROS bridge)

    source ~/ros2_ws/install/setup.bash
    gz sim ~/ros2_ws/src/ros_gz_crazyflie/ros_gz_crazyflie_gazebo/worlds/crazyflie_maze_world.sdf -r

This launches:
* Gazebo with the maze world
* ROS-Gazebo bridge
* Control services
* Simple mapper (publishes `/map` from `/crazyflie/scan` + `/crazyflie/odom`)
* RViz with pre-configured displays

## Teleop control

In a separate terminal:

    source /opt/ros/humble/setup.bash
    ros2 run teleop_twist_keyboard teleop_twist_keyboard

* Press **`t`** to take off
* Use keyboard to fly around — the map builds as the drone explores
* Press **`b`** to land

## World argument

The `world` launch argument selects which SDF to load:

| Value | Description |
|---|---|
| `crazyflie_world` | Default simple world with 4 walls (default) |
| `crazyflie_maze_world` | Maze world with 12 obstacles and overhead camera |

## Topics

| Topic | Type | Description |
|---|---|---|
| `/crazyflie/cmd_vel` | `geometry_msgs/Twist` | Velocity command input |
| `/crazyflie/odom` | `nav_msgs/Odometry` | Drone odometry |
| `/crazyflie/scan` | `sensor_msgs/LaserScan` | Multi-ranger horizontal scan |
| `/map` | `nav_msgs/OccupancyGrid` | 2D occupancy map |
| `/tf` | `tf2_msgs/TFMessage` | Transform tree |
