<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/volasim-dark.svg">
    <img src="assets/volasim-light.svg" alt="volasim" width="520">
  </picture>
</p>

<p align="center">
  <a href="https://github.com/nocholasrift/volasim/actions/workflows/ci.yml"><img src="https://github.com/nocholasrift/volasim/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white" alt="C++17">
  <img src="https://img.shields.io/badge/platform-Linux%20%7C%20macOS-lightgrey" alt="Platforms">
  <img src="https://img.shields.io/badge/ROS-1%20%7C%202-22314E?logo=ros&logoColor=white" alt="ROS 1 | ROS 2">
  <img src="https://img.shields.io/badge/physics-Jolt-orange" alt="Jolt Physics">
</p>

<p align="center">
  <b>A real-time quadrotor simulator with GPU depth sensors, a geometric controller, and a ZMQ bridge to ROS 1 and ROS 2.</b>
</p>

<!--
  DEMO: drop a GIF or MP4 here once recorded, e.g.
  <p align="center"><img src="assets/demo.gif" alt="volasim demo" width="800"></p>
-->

## 🔍 Overview

volasim renders a physics-driven world in OpenGL and streams the vehicle's state, TF tree, and depth point clouds over ZMQ. Controllers and planners run as separate processes. You can use the bundled standalone Lee controller, or the ROS bridge if you want to fly the drone from your existing ROS stack. 

## 🎯 Key Features

- 🚁 **Physics**
  - Rigid-body dynamics on [Jolt Physics](https://github.com/jrouwe/JoltPhysics), with collision geometry from convex decomposition
  - A physics loop that runs independently of rendering (`--physics-hz`, 1 kHz by default)
  - Optional interpolation between physics steps (`--interpolate`) for smooth motion at low physics rates
- 📷 **Sensors**
  - GPU-rendered depth cameras published as point clouds, with configurable resolution, FOV, range, and rate
  - An included RealSense D435i preset (`definitions/sensors/realsense.xml`)
  - A per-drone TF tree: `drone_N/odom → drone_N/base_link → drone_N/<sensor>`
- 🎮 **Control**
  - A geometric Lee (SE(3)) controller with feedforward from acceleration and jerk
  - Minimum-jerk and minimum-snap trajectory generators for point-to-point commands
  - Tracking of full multi-DOF trajectories (`trajectory_msgs/MultiDOFJointTrajectory`)
- 🔌 **Comms**
  - Over ZMQ + protobuf, using [volasim-msgs](https://github.com/nocholasrift/volasim-msgs) for the message schema
  - A bridge that works with both ROS 1 and ROS 2; the build detects which one you have
  - A Dockerized ROS 2 stack, so the ROS side can run without ROS installed on the host
- 🗺️ **Worlds & Visualization**
  - XML world definitions with reusable classes, includes, and parameterized templates
  - OBJ meshes via [assimp](https://github.com/assimp/assimp), plus shadows, orbit camera, and live trajectory overlays

## 🚀 Getting Started

### Prerequisites

- CMake ≥ 3.20 and a C++17 compiler
- [vcpkg](https://github.com/microsoft/vcpkg) (supplies protobuf, abseil, glm, and eigen)
- OpenGL + GLUT
  - **Ubuntu:** `sudo apt install freeglut3-dev libgl1-mesa-dev libglu1-mesa-dev libasound2-dev libudev-dev`
  - **macOS:** these ship with the system

SDL3, Jolt, [assimp](https://github.com/assimp/assimp), pugixml, and libzmq are vendored as submodules.

### Build

```bash
git clone --recursive https://github.com/nocholasrift/volasim.git
cd volasim
cmake -B build -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_TOOLCHAIN_FILE="$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"
cmake --build build -j
```

### Fly (standalone, no ROS)

The build writes `build/setup.sh`, which puts its executables on your `PATH` under a `volasim-` prefix (`lee-control` becomes `volasim-lee-control`), so they don't clash with another project's. The [`Procfile`](Procfile) in the repo root starts the sim, the Lee controller and a min-snap planner, all by name. Run it with any Procfile runner:

```bash
brew install overmind          # or: pip install honcho, or hivemind
source build/setup.sh
overmind start
```

To skip the `source` in every new shell, add it to your shell profile:

```bash
echo "source $PWD/build/setup.sh" >> ~/.zshrc   # or ~/.bashrc
```

Set a goal in the sim window's **Command** pane. [overmind](https://github.com/DarthSim/overmind) puts every process in one pane, and `overmind restart planner` restarts just one after a rebuild. [hivemind](https://github.com/DarthSim/hivemind) and [honcho](https://github.com/nickstenning/honcho) read the same file, but only start and stop everything together.

| Executable | Does |
| --- | --- |
| `volasim` | The simulator |
| `volasim-lee-control` | Tracks whatever trajectory a planner sends it. `--kR-yaw` and `--kw-yaw` override its yaw attitude and rate gains |
| `volasim-goto` | The default planner: a minimum-snap trajectory straight to each goal, no obstacle avoidance |

`volasim-goto` times each trajectory by its limits, `--max-speed` (2 m/s), `--max-accel` (4 m/s², about 22° of tilt) and `--max-yaw-rate` (1.5 rad/s), taking as long as the tightest one needs. Long moves are set by speed and short ones by acceleration. These are the planner's choices, not the vehicle's: the sim models no aerodynamic drag, so the drone has no top speed of its own. For faster flight, change the Procfile line, e.g. `planner: volasim-goto --max-accel 8 --max-speed 4`. Minimum-snap starts and ends each move with zero jerk, so the drone arrives level and no longer rotating.

#### Using your own planner

This is for running without ROS. With ROS, run the bridge and connect to its topics instead.

A planner hooks in with two things:

1. **It speaks the wire contract.** It reads `drone/<id>/goal` and `drone/<id>/state` from the sim's state socket. It sends `drone/<id>/trajectory` (`Trajectory`) to the controller's input, and to the sim's viz socket to have it drawn. The messages are in [volasim-msgs](third_party/volasim-msgs); the addresses and topics are in [Interfaces](#-interfaces). Connect to them; never bind them.
2. **It has a line in a Procfile.** Copy volasim's Procfile and change the `planner:` line to your executable. The line is a shell command, so give a path (`planner: $MY_BUILD/planner`) or a name on your `PATH`. How it gets on your `PATH` is up to your project.

rfn3d's Procfile is an example: rfn3d's build writes its own `setup.sh`, and the line is `planner: planner_zmq`.

To record a run, start `volasim-record` from [volasim-recorder](https://github.com/nocholasrift/volasim-recorder) in another terminal whenever you want, and stop it with Ctrl-C. It only connects, so it can come and go during a run. Open the `.mcap` in Foxglove.

### Fly (ROS 2)

```bash
./scripts/run_ros2.sh     # sim + bridge + controller + position commander, then takes off
ros2 topic pub --once /command_pos geometry_msgs/msg/Point "{x: 1.0, y: 2.0, z: 2.0}"
```

`scripts/run_ros1.sh` does the same for ROS 1. If you'd rather keep ROS in a container, see [`docker/README.md`](docker/README.md).

> [!NOTE]
> Asset paths in world files are relative. The sim uses the working directory's `definitions/` when it has one (so a checkout's own assets win), and otherwise the copy the build puts next to the executable.

## 🧭 Usage

```text
volasim [--world <file.xml>] [--physics-hz <rate>] [--interpolate] [--rates] [--cmd-timeout <ms>]
```

| Flag | Default | Description |
| --- | --- | --- |
| `-w`, `--world` | `definitions/worlds/world_250_world.xml` | World definition to load |
| `--physics-hz` | `1000` | Physics step rate, independent of render FPS |
| `--interpolate` | off | Blend rendered poses between physics steps |
| `--rates` | off | Print the rate each loop actually achieves, once per second |
| `--cmd-timeout` | `250` | Milliseconds without a command before a drone's motors are cut |

**Controls:** right-drag to orbit, scroll to zoom, `Q` to quit.

## 🔌 Interfaces

This table is the whole contract for a node written outside volasim: connect to the address, use the topic, and send or parse the message from [volasim-msgs](third_party/volasim-msgs).

The sim binds every socket; nodes only connect, so they can start, stop and restart in any order. Never bind one of these addresses from a node: two binds on one `ipc` path silently steal it from each other. Every message is multipart: a topic frame, then the payload. Subscribe by topic prefix, e.g. `drone/0/` for everything about drone 0. Use the `ipc` address on the same machine, or `tcp://<sim host>:<port>` from another one or from a container.

| Socket | Address | Port | ZMQ type (sim side) | Topic | Payload | |
| --- | --- | --- | --- | --- | --- | --- |
| state | `ipc:///tmp/volasim_state` | 5556 | PUB | `drone/<id>/state` | `DroneState` | |
| | | | | `drone/<id>/tf` | `TFMessage` | |
| | | | | `drone/<id>/tf_static` | `TFMessage` | re-sent about once a second |
| | | | | `drone/<id>/goal` | `Goal` | on change, and re-sent about once a second |
| sensors | `ipc:///tmp/volasim_cloud` | 5559 | PUB | `drone/<id>/<sensor>/depth` | `DepthCamera`, then raw `uint16` depth as a third frame | |
| cmd | `ipc:///tmp/volasim_cmd` | 5557 | SUB | `drone/<id>/cmd` | `Thrust` | collective thrust (N) + body torque (N·m) |
| | | | | `drone/<id>/goal` | `Goal` | a goal request, as the Command pane makes |
| viz | `ipc:///tmp/volasim_viz` | 5560 | SUB | `drone/<id>/trajectory` | `Trajectory` | drawn as an overlay |
| control | `ipc:///tmp/volasim_control` | 5562 | SUB | `drone/<id>/trajectory` | `Trajectory` | `volasim-lee-control`'s input, bound by the controller, not the sim |

Nodes that send connect a PUB socket; nodes that receive connect a SUB.

These addresses, ports and topics are fixed: none will change or be removed, so it is safe to hard-code them. New sockets or topics may be added, on new ports.

- **Goals:** the sim owns each drone's current goal, set from the Command pane or a `goal` request. It re-sends the goal about once a second, so a node started mid-run still gets it. A re-send is the same goal, so act on a goal only when its position or yaw differs from the one you have; sending a drone the goal it already has does nothing. Only planners act on goals; the controller just tracks the trajectory it is sent.
- **Commands stop, motors stop:** a drone that gets no `cmd` for `--cmd-timeout` (250 ms by default) has its motors cut and drops. The sim window shows a red "no controller, motors off" banner, and the console logs each cutoff and recovery. A controller that commands slower than the timeout will see its drone drop between commands, so raise the timeout rather than doing that. A controller with nothing to fly yet should send zero thrust, which keeps it counted as connected.
- **volasim's own nodes in containers or on another host:** set `VOLASIM_SIM_HOST` and they connect over TCP instead of IPC. A node of your own picks its address however it likes.

Through the ROS bridge:

| Topic / Service | Type | |
| --- | --- | --- |
| `/odometry` | `nav_msgs/Odometry` | Vehicle state |
| `/command_pos` | `geometry_msgs/Point` | Go-to setpoint (min-jerk) |
| `/cmd_trajectory` | `trajectory_msgs/MultiDOFJointTrajectory` | Full trajectory to track |
| `/command` | `std_msgs/Float32MultiArray` | Controller output to the sim |
| `/takeoff`, `/land` | `std_srvs/Empty` | |

## ⚙️ World Configuration

Worlds are XML files in [`definitions/worlds/`](definitions/worlds). A vehicle's mass, inertia, and motors come from its class in [`definitions/vehicles/`](definitions/vehicles), which can also give a `<propellers>` mesh pair (clockwise and counter-clockwise) drawn at each motor and spun at its simulated speed; an instance places it and can include sensors from templates:

```xml
<vehicle name="drone1" class="hummingbird">
  <init_pose>-2.25 2.5 0.5</init_pose>
  <include file="./definitions/sensors/realsense.xml" x="0.025" y="0.025" z="0.01" yaw="45"/>
</vehicle>
```

Collision meshes can be generated with `scripts/convex_decompose.py`.

## 🏗️ Architecture

```text
 ┌────────────── volasim ──────────────┐          ┌──────────────────────┐
 │  render thread  ◀── WorldBuffer ──┐ │  state   │  Lee controller      │
 │  (OpenGL, SDL3)     (3 snapshots) │ │ ───────▶ │  (standalone or ROS) │
 │                                   │ │          │                      │
 │  physics thread (Jolt) ───────────┘ │ ◀─────── │                      │
 │                                     │  thrust  └──────────────────────┘
 │  comms thread (ZMQ) ◀──────────────▶│ ───────▶  ROS bridge ─▶ /odometry, /tf,
 └─────────────────────────────────────┘  clouds                 point clouds
```

The render, physics, and comms threads each run at their own rate. Controllers get exact, un-interpolated state.

## 🧪 Tests

```bash
cmake --build build --target volasim_tests && ./build/Release/volasim_tests
python3 tests/mutation_check.py   # checks that the tests fail when the code they cover is broken
```

## 🗺️ Roadmap

- [ ] Demo videos
- [ ] Instanced trajectory rendering for dense trajectories
- [ ] Overlay frames resolved against the published TF tree
