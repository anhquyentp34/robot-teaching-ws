# Robot teaching workspace

**Use the `noetic` branch to run the lab** (Ubuntu 20.04 + ROS Noetic):

```bash
git clone -b noetic https://github.com/anhquyentp34/robot-teaching-ws.git
cd robot-teaching-ws
./scripts/setup_noetic.sh
source env.sh
./scripts/run_stage.sh 3
```

| Branch | Content |
|--------|---------|
| [`noetic`](https://github.com/anhquyentp34/robot-teaching-ws/tree/noetic) | Full catkin workspace + experimental robot (clone → setup → run) |
| [`jazzy`](https://github.com/anhquyentp34/robot-teaching-ws/tree/jazzy) | ROS 2 Jazzy experimental-robot scaffold |
| `main` | This index |

After clone, run `git lfs pull` for meshes if setup reports LFS pointers.
