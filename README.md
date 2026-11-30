# Robot teaching workspace

GitHub mirror of the teaching lab. **Each ROS distro is a branch** (ROS-style multi-distro layout).

| Branch | Content |
|--------|---------|
| [`noetic`](https://github.com/anhquyentp34/robot-teaching-ws/tree/noetic) | Full ROS Noetic catkin workspace (`src/*`), including today's experimental robot |
| [`jazzy`](https://github.com/anhquyentp34/robot-teaching-ws/tree/jazzy) | ROS 2 Jazzy package(s) for the experimental robot |
| `main` | This index + selected docs/videos |

## Clone
```bash
# Noetic workspace
git clone -b noetic https://github.com/anhquyentp34/robot-teaching-ws.git robot_teaching_ws

# Jazzy package into a ROS 2 workspace
git clone -b jazzy https://github.com/anhquyentp34/robot-teaching-ws.git
```

Yahboom ROSMASTER (ROS 2 Humble / Docker) stays out of this git tree; see notes in the `noetic` branch `README_WORKSPACE.md`.
