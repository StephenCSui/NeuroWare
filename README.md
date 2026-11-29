# NeuroWare

A warehouse robot in NVIDIA Isaac Sim. It picks an object off one shelf, carries it, and drops it on another. Navigation runs on ROS2 Nav2.

Full write-up: https://stephencsui.github.io/neuroware.html

## Status

- **Milestone 1 (2026-08-18):** full shelf-to-shelf transfer working end to end. See `logs/MILESTONE_1.md`.
- Moves objects one at a time. Plans around obstacles ahead of time. Replans when one appears mid-route.
- Two robots can lift and carry an object too heavy for one, in a scripted demo (`isaac/legacy/two_robot_pickup_demo.py`). Not in the Nav2 pipeline yet.
- In progress: ArUco marker docking for the final approach to an object (`isaac/marker_docking.py`).

## Layout

| Path | What it is |
|---|---|
| `isaac/shelf_transfer_task.py` | Pickup, carry, drop-off task |
| `isaac/nav2_bridge_robot1.py`, `isaac/nav2_params_robot1.yaml` | Nav2 bridge and config |
| `isaac/rotate_drive_controller.py` | Custom controller. Turns fully, then drives straight |
| `isaac/depth_cameras.py` | PhysX raycast ranging rig (stands in for lidar) |
| `isaac/debug_viz.py` | Waypoint and stop-zone debug view |
| `isaac/legacy/` | Earlier prototypes, including the two-robot demo |
| `transport/` | 2D Pygame prototype of cooperative transport |
| `simulation/` | Original 2D swarm simulation (abandoned) |
| `logs/` | Dev log and component logs |

## Built with

Isaac Sim 6.0, ROS2 Humble, Nav2, PhysX, Pixar USD, Pygame, NumPy.

## Background

The robot design is based on Yadav et al., "Maintaining the Level of a Payload carried by Multi-Robot System on Irregular Surface" ([arXiv:2512.16024](https://arxiv.org/abs/2512.16024)).

The project changed direction twice. Earlier versions live on other branches:

- `main`: the original 2D swarm that pushed items around a warehouse.
- `farm`: a farming swarm with an RL task-prioritisation layer.
