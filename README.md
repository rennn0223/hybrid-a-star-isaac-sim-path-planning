English | [繁體中文](README.zh-TW.md)

# Hybrid A* Path Planning in Isaac Sim

A path-planning and visualization script for Ackermann vehicles in NVIDIA Isaac Sim 5.1. It runs a forward-only Hybrid A* search on a baked NavMesh, draws the planned path in the USD scene, publishes the path as a durable ROS 2 `nav_msgs/Path`, and can drive the vehicle along the path kinematically.

## Features

- Forward-only Hybrid A* search using an Ackermann bicycle model
- Limits on steering angle and steering rate
- Collision checking against the NavMesh, with an adjustable vehicle safety margin
- Road-boundary distance included in the cost, keeping paths away from road edges
- Optional waypoint to pass through before the final destination
- Planned path displayed as USD `BasisCurves`
- ROS 2 `nav_msgs/Path` published with transient-local durability
- Pure Pursuit-style kinematic path following
- Automatic retry while the NavMesh is not ready yet

## Requirements

- NVIDIA Isaac Sim 5.1
- A USD scene with a baked NavMesh
- Isaac Sim navigation extension (`omni.anim.navigation.core`)
- Isaac Sim Core Python API
- NumPy
- Optional: ROS 2 and the Isaac Sim ROS 2 Bridge

The script is designed to run in Isaac Sim's Script Editor; it cannot be run directly as a standalone Python program.

## Scene setup

The default configuration looks for these USD prims:

| Purpose | Prim path or name |
| --- | --- |
| Vehicle | `/root/white_vehicle_v2` |
| Destination | `/root/_731/destination` |
| Optional waypoint | A uniquely named `move_ball` prim |
| Path visualization | `/root/Debug_Navigation_0816/PlannedAckermann` |

Before running the script:

1. Open the map scene in Isaac Sim.
2. Bake a NavMesh for the drivable area.
3. Make sure the vehicle, destination and optional waypoint prims exist.
4. Edit the configuration constants near the top of `0816.py` to match your scene and vehicle.

## Usage

1. In Isaac Sim, open **Window > Script Editor**.
2. Open or paste `0816.py` into the editor.
3. Wait until the scene and NavMesh are ready, then run the script.
4. Check the `[INFO]`, `[WARN]` and `[ERROR]` diagnostics in the Script Editor output.

After successful planning, the script:

1. Projects the vehicle and goal positions onto the NavMesh.
2. Plans each path segment with Hybrid A*.
3. Validates curvature, NavMesh occupancy and road-boundary clearance.
4. Draws an orange path curve in the scene.
5. Publishes the full path when ROS 2 is enabled.
6. Moves the vehicle along the path when auto-follow is enabled.

When the script is run again, it first shuts down the previous application instance safely before starting a new one.

## Configuration

The main settings are grouped near the top of `0816.py`:

- **Scene:** prim paths for the vehicle, destination, waypoint and debug curve
- **Vehicle:** wheelbase, track width, maximum steering angle and safety margin
- **Planner:** step size, grid resolution, heading bins, steering levels, search bounds and maximum expanded nodes
- **Clearance:** minimum and desired clearance from the NavMesh road boundary
- **Follower:** speed, look-ahead distance, arrival tolerance and timeline behavior
- **ROS 2:** node name, topic and frame ID

Built-in default vehicle parameters:

| Parameter | Value |
| --- | ---: |
| Wheelbase | 1.28139 m |
| Track width | 0.94942 m |
| Maximum steering angle | 30° |
| NavMesh agent radius | 0.50 m |
| Safety margin | 0.05 m |

## ROS 2 output

When `ENABLE_ROS2 = True`, the path is published to:

- Topic: `/sim/planned_path/full`
- Message type: `nav_msgs/msg/Path`
- Frame: `map`
- QoS: reliable, keep last 1, transient local

Positions are converted from USD scene units to meters before publishing.

## Current limitations

- The planner only supports forward driving and does not produce reverse paths.
- The kinematic follower updates the vehicle transform directly; it is not a physics-based controller.
- Scene prim paths and vehicle geometry are project-specific and must be adjusted for other scenes.
- Planning results depend on a correctly baked, connected NavMesh.

## Project files

- `0816.py` — path planning, validation, visualization, ROS 2 publishing and path following
