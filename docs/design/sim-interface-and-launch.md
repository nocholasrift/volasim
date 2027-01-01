# Sim interface v1 and one-command launch

Status: implemented, pending review · 2026-12-30. §3's controller modes and §4's generated Procfile were replaced in [revision 2](#9-revision-2-names-on-path-and-a-planner-slot).

## Goal

Start a whole run (sim, controller, optionally a planner) with one command in one
terminal pane, and command the drone from the sim window. Achieve this by giving
the sim a fixed ZMQ interface and leaving everything else to separate processes:

- **The sim owns its interface.** It binds every endpoint it reads or writes. Nodes
  only connect. Start order stops mattering, and the sim never needs to know
  which nodes exist.
- **The sim does not supervise processes or record.** An off-the-shelf process
  runner starts the nodes; `volasim-recorder` (which already pulls in blackbox
  topics) writes the MCAP; Foxglove views it.
- **What nodes exchange among themselves is not part of the contract.** A planner
  and a controller agree on their own endpoints.

Out of scope: headless mode, faster-than-real-time, the ROS bridges' takeoff/land
services, and docker compose for the ROS stack (a later step; see
[Orchestration](#4-orchestration)).

## 1. Today's wiring

| Endpoint | Bound by | Connected by | Payload | Problem |
|---|---|---|---|---|
| `ipc:///tmp/volasim_state`, `tcp://*:5556` | sim | controller, bridges, rfn3d, recorder | `[topic][proto]` | none |
| `ipc:///tmp/volasim_cloud`, `tcp://*:5559` | sim | bridges, rfn3d, recorder | `[topic][DepthCamera][raw]` | none |
| `tcp://*:5557` | **controller, or a ROS bridge** | sim | `[Thrust]` (no topic) | The sim's input lives on the controller, so the controller and a bridge can't both run (both bind 5557). No drone id: `applyPendingInput` always drives the first drone (`src/simulation/simulation.cpp:439`). |
| `ipc:///tmp/volasim_traj`, `tcp://*:5560` | **rfn3d planner** | sim (overlay), controller (tracking), recorder | `[Trajectory]` (no topic) | One endpoint serves two jobs: planner→controller data and sim visualisation. The sim depends on a planner-owned endpoint. |
| `ipc:///tmp/volasim_cmd_pos`, `tcp://*:5558` | controller (PULL) | `send_position` (PUSH) | `DroneState` used as a point | The goal is a `DroneState` with only the position set. A planner run needs a different goal endpoint (rfn3d's `ipc:///tmp/rfn3d_goal`, 5561), so "where should the drone go" depends on which nodes are running. |

A goal is a one-shot message to whichever node is listening, which is why
`scripts/run_standalone.sh` sleeps 3 s before sending one: sent earlier, it is
lost.

## 2. Interface v1

### 2.1 Endpoints

The sim binds all four sockets, each on IPC (same host) and TCP (containers,
other hosts). Clients use IPC by default and `tcp://$VOLASIM_SIM_HOST:<port>`
when that variable is set, which is the variable the ROS 2 bridge already reads.

| Socket | ZMQ type (sim side) | IPC | TCP | Direction |
|---|---|---|---|---|
| state | PUB (bind) | `ipc:///tmp/volasim_state` | 5556 | sim → nodes |
| sensors | PUB (bind) | `ipc:///tmp/volasim_cloud` | 5559 | sim → nodes |
| **cmd** | SUB (bind) | `ipc:///tmp/volasim_cmd` | 5557 | nodes → sim |
| **viz** | SUB (bind) | `ipc:///tmp/volasim_viz` | 5560 | nodes → sim |

Changes: cmd and viz flip from connect to bind. The viz IPC path is renamed from
`volasim_traj` because ZMQ's IPC bind replaces an existing socket file without an
error: if rfn3d and the sim both bound `volasim_traj`, whichever started second
would silently take it over. Ports 5558 and 5561 retire from the contract.

Nodes publish to cmd and viz with a PUB socket that **connects**. Several
publishers may connect at once (a controller and a goal script, say).

### 2.2 Topics and framing

Every message on every socket is multipart and starts with a topic frame, so SUB
prefix filtering works the same everywhere. `<id>` is the drone id published in
`drone/<id>/state` (0, 1, … in world-file order).

| Socket | Topic | Frames after the topic | Sent | New? |
|---|---|---|---|---|
| state | `drone/<id>/state` | `DroneState` | every comms tick | |
| state | `drone/<id>/tf` | `TFMessage` | every comms tick | |
| state | `drone/<id>/tf_static` | `TFMessage` | periodically | |
| state | `drone/<id>/goal` | `Goal` | on change, then periodically | yes |
| sensors | `drone/<id>/<sensor>/depth` | `DepthCamera`, raw `uint16` | each sensor frame | |
| cmd | `drone/<id>/cmd` | `Thrust` | by the controller | topic frame new |
| cmd | `drone/<id>/goal` | `Goal` | on demand | yes |
| viz | `drone/<id>/trajectory` | `Trajectory` | on demand | topic frame new |

The contract fixes no rates. The comms tick follows the sim's loop, and
consumers must not assume any particular rate. The only timing it promises is
that periodic topics are re-sent often enough for a node that starts late (about
once a second today).

Existing consumers are safe with the new state topic: the ROS bridges and
`lee_control_zmq` dispatch on the topic suffix and ignore suffixes they don't know.

### 2.3 Messages (volasim-msgs)

`Thrust` is unchanged on the wire, but its meaning gets documented. One new file:

```proto
// Goal.proto
message Goal {
  Header            header   = 1;  // header.drone_id is ignored; the topic decides
  Odometry.Position position = 2;  // world frame, metres
  float             yaw      = 3;  // world frame, radians
  reserved 4;                      // was seq; see §9
}
```

### 2.4 Semantics

**Commands** (`drone/<id>/cmd`)
- `f1` is collective thrust in N; `f2`..`f4` are body torque in N·m in the
  drone's heading frame (the body frame with the mesh yaw offset removed). That is
  what `Drone::commandThrustTorque` already expects.
- Per drone, the newest command wins and is applied before the next physics step.
  This is today's `setInputs`/`applyPendingInput`, keyed by drone id.
- A command for an unknown drone id is dropped, with one warning per id.
- **Stale commands cut the motors.** If a drone gets no command for
  `--cmd-timeout` (default 250 ms), its motors are commanded to zero and it drops.
  A drone that has never been commanded is in the same state. The cutoff has to
  be obvious when it happens:
  - in the sim window, a red "no controller: motors off" banner for that drone
    (§5), cleared when commands resume;
  - on the console, one line when a drone goes stale and one when it recovers,
    not one per tick;
  - in the README's interface section: the timeout, the flag, and that a
    controller sending slower than the timeout will see its drone drop between
    commands.

**Goals** (`drone/<id>/goal`)
- The sim is the single source of goals. The GUI pane, or any node sending
  `drone/<id>/goal` to the cmd socket, sets the goal. The sim publishes it on
  the state socket.
- The current goal is re-sent periodically. ZMQ PUB/SUB has no latching, so
  without this a node restarted mid-run (the rebuilt-planner case) would never
  see the goal. A re-send carries the same values, so consumers act only when
  the goal differs from the one they have.
- Exactly one node should act on goals: the planner if there is one, otherwise
  the controller. That is set by how the nodes are launched (§3), not by the sim.

There is no status or heartbeat topic. Nodes that need state already block on
the first `drone/<id>/state`, and the sim knows each drone's command age
internally, which is all the GUI needs. A status topic is easy to add when
something outside the sim needs it, e.g. a compose health check.

### 2.5 Where the contract lives

Move `include/volasim/comms/topics.h` into **volasim-msgs** as
`include/volasim_msgs/interface.h`. It holds the endpoints, topic builders and a
`parseDroneId(topic)` helper. It is header-only with no ZMQ dependency. The sim, `lee_control_zmq`, the bridges and rfn3d all depend on
volasim-msgs already, so after this no node hard-codes an endpoint string.

## 3. Node changes

| Node | Repo | Change |
|---|---|---|
| `lee_control_zmq` | volasim/standalone | Connect `cmd_pub_` to the sim's cmd socket with `TopicAndPayload` framing, topic `drone/<id>/cmd`. New flags: `--drone-id` (default 0) and `--mode goal\|trajectory` (default `goal`). In `goal` mode it subscribes to `drone/<id>/goal` and plans min-jerk, as it does for `cmd_pos` today. In `trajectory` mode it subscribes to `--traj-endpoint`. Remove the `cmd_pos` PULL socket. |
| `send_position` | volasim/standalone | Sends `Goal` on `drone/<id>/goal` to the sim's cmd socket. Kept for scripts; the GUI replaces it for everyday use. |
| `vola_ros1_bridge`, `vola_ros2_bridge` | volasim/volasim_node | The command PUB connects instead of binding 5557, topic `drone/<id>/cmd`. `/command_pos` maps to a goal request; `position_commander_*` can go once that works. |
| `planner_zmq` | rfn3d | Subscribe to `drone/<id>/goal` on the state socket in place of its own goal socket (drop `rfn3d_goal`/5561 and `send_goal`). Publish trajectories on its own endpoint (e.g. `ipc:///tmp/rfn3d_traj`) for the controller, and also `connect` the same PUB socket to the sim's viz socket. One PUB socket may bind and connect at once, so this is one extra line. |
| `volasim-record` | volasim-recorder | Record `drone/<id>/goal`. `--traj-endpoint` replaces the fixed `volasim_traj` path, since trajectories now come from the planner's endpoint. |

## 4. Orchestration

The **Procfile** is the shared piece. Which runner reads it is each person's
choice. The sim owns every socket and nodes only connect, so any node can be
stopped, rebuilt and restarted while the others keep running, whether under a
runner or by hand in another terminal. The runner only decides how convenient
that is.

### Where the executable paths come from

No Procfile with paths is committed. There are two kinds of path, and each
comes from whoever actually knows it:

**volasim's own binaries: CMake generates the Procfile.** At configure time
`file(GENERATE)` writes `<build>/Procfile` from `$<TARGET_FILE:…>`. The paths are
then exactly right for whatever build directory, build type and generator you
used (single-config `build/volasim` or multi-config `build/Release/volasim`).
Each line starts in the build directory, where `copy_assets` already puts
`definitions/`, so the relative asset paths resolve. This replaces the
`copy_scripts` target that copies `run_standalone.sh` today.

```procfile
# <build>/Procfile, generated (paths shown for a Release build in ./build)
sim:     cd /…/volasim/build && exec ./Release/volasim --world definitions/worlds/demo_world.xml
control: exec /…/volasim/build/Release/lee_control_zmq --mode goal
```

```bash
overmind start -f build/Procfile
```

The `cd` and `exec` are explicit in each line, so where a runner sets the working
directory doesn't matter, and stopping a process signals the binary rather than a
wrapper shell.

**Planner setups live with the planner.** A Procfile running rfn3d belongs in
rfn3d's repo: volasim's contract says nothing about which planners exist, so its
repo shouldn't either. That Procfile finds rfn3d's binaries relative to its own
build, and finds the sim through one variable, `VOLASIM_BUILD_DIR`, set in your
shell profile. That machine-specific value lives only in your shell config, never
in either repo. Procfile lines run in a shell, so the variable expands.

```procfile
# rfn3d/Procfile (sketch; rfn3d decides its own layout)
sim:     cd "$VOLASIM_BUILD_DIR" && exec ./Release/volasim --world definitions/worlds/world_250_world.xml
control: exec "$VOLASIM_BUILD_DIR"/Release/lee_control_zmq --mode trajectory --traj-endpoint ipc:///tmp/rfn3d_traj
planner: exec ./build/planner_zmq
```

The `Release/` in that sketch is still a guess about volasim's build layout. If
that matters, volasim's CMake can also write `<build>/volasim.env` with the
resolved binary paths, and rfn3d's Procfile sources it. That's for when a second
build layout actually shows up.

### Runners

The Procfiles use nothing runner-specific, so all of these read them:

| Runner | Needs | Per-process restart | Notes |
|---|---|---|---|
| [overmind](https://github.com/DarthSim/overmind) | tmux | yes (`overmind restart planner`, `overmind connect planner`) | Fits a rebuild-one-node loop best. macOS/Linux. |
| [hivemind](https://github.com/DarthSim/hivemind) | nothing | no: starts and stops the set together | Same author, no tmux. Rebuilding one node means restarting all of them, or leaving that node out and running it by hand. |
| [honcho](https://github.com/nickstenning/honcho) | Python | no | `pip install honcho`. The likeliest of the three to work on Windows, but I haven't tested that. |

The README recommends overmind and lists the other two. If Windows ever matters:
the IPC endpoints are `/tmp` paths, so Windows nodes would use the TCP endpoints
via `VOLASIM_SIM_HOST`, which the contract already provides.

`scripts/run_standalone.sh` and its `sleep 3` go away: the goal is now sim
state that is re-sent, so nothing has to wait for the controller before setting
it. `run_ros1.sh`/`run_ros2.sh` stay as they are until the ROS stack moves to
compose.

Why not the others: docker compose fits the dockerised ROS stack and other
people later, but adds an image rebuild to every native change. systemd is for
nodes deployed on a robot, and nothing here is deployed.

### Recording

Recording is not in the Procfile. It is an on-demand command, run in any
terminal whenever you want it:

```bash
volasim-record          # writes recordings/<timestamp>.mcap; Ctrl-C stops
```

This is already "load it at runtime". The recorder only connects, so it can
attach to and detach from a run in progress, any number of times, without
touching the other processes. It's also how `ros2 bag record` is used. Two
caveats for a recorder started mid-run:

- `tf_static` and the goal are re-sent periodically, so they are covered.
- A blackbox topic is missing for up to 2 s, until blackbox re-sends its schema.

A Record button in the sim window would mean the sim starting a process, which
crosses the line drawn above. If a second terminal turns out to be the annoying
part, the alternative that keeps the sim out of it is a recorder that runs from
the start and toggles recording on request. That is a volasim-recorder change,
not part of this plan.

## 5. GUI: command pane

A docked ImGui window, "Command", next to the existing Layers panel.

- **Drone:** a combo box of drone names from the world, hidden when there is one.
- **Goal:** fields for x, y, z (m) and yaw (deg), pre-filled with the drone's
  current pose when the pane opens or the drone changes. **Go** (or Enter) sends it.
- **Readout:** the current goal, and per drone either
  "controller connected" or "no controller: motors off" in red.
- **Stale banner:** while any drone is stale, a red line at the top of the
  viewport ("drone1: no controller, motors off"). It stays visible with the pane
  collapsed, since the drone dropping is the moment you need it.

No Takeoff or Land buttons in v1. Takeoff is just a goal (edit z, press Go), and a
proper land needs a mode message the contract doesn't have yet.

Threading: the GUI runs on the render thread and ZMQ sockets aren't thread-safe,
so the pane calls `Simulation::requestGoal(drone_id, goal)`, which queues it under
a mutex. The comms thread drains the queue and publishes. Goal
requests arriving on the cmd socket take the same path, so the GUI and scripts
can't disagree about the current goal. The command age the readout and banner
use is the per-drone timestamp the timeout already keeps; nothing new crosses
the wire.

## 6. Phases

Estimates assume I'm doing the work with you reviewing.

| # | Work | Repos | Size |
|---|---|---|---|
| 1 | `Goal.proto`, `interface.h` (moved from `topics.h`), `Thrust` docs | volasim-msgs | ~1 h |
| 2 | Sim binds cmd/viz; per-drone command routing; goal state with periodic resend; goal requests on cmd; `--cmd-timeout` with stale/recovered console lines; unit tests for topic parsing, routing, goals and the timeout, plus matching mutation checks | volasim | ~½ day |
| 3 | `lee_control_zmq` modes, `send_position`, both bridges | volasim | ~3 h |
| 4 | rfn3d `planner_zmq`; recorder goal topic and `--traj-endpoint` | rfn3d, volasim-recorder | ~2 h |
| 5 | Command pane and stale banner | volasim | ~2 h |
| 6 | CMake-generated `<build>/Procfile` (replacing `copy_scripts`); README "Fly" and interface sections (including the timeout and `VOLASIM_BUILD_DIR`); CLAUDE.md comms notes; delete `run_standalone.sh`; rfn3d's Procfile | volasim, rfn3d | ~1–2 h |

Phases 2–4 change the wire format together, so they land together. A node that
wasn't updated fails in one of two ways. An old controller or bridge still binds
5557, which collides with the sim's bind: an "address in use" error. That's
loud. An old rfn3d still binds `volasim_traj`, which the sim no longer reads: its
trajectories just stop being drawn. That's quiet, which is why phase 4 lands
with phase 2. Phase 5 depends only on phase 2. This work is on
`nocholasrift/sim-interface`, cut from `main`. Motor dynamics is parked on
`nocholasrift/motor-dynamics` (pushed), and whichever merges second rebases.
Little should conflict: motor dynamics changes `drone.cpp` and
`physics_interface.cpp`, while this work changes the comms side (`zmq_server`,
`main.cpp`, `Simulation`'s input queue), and the `Thrust` payload `Drone::setInput`
parses is unchanged.

## 7. Decided

- **Stale commands:** zero thrust after 250 ms (`--cmd-timeout`), shown in the
  GUI, logged on transitions, and documented.
- **No status or heartbeat topic** until something outside the sim needs one.
- **No fixed rates** in the contract.
- **Recording** is an on-demand `volasim-record`, not a Procfile entry or a sim
  feature.
- **Takeoff/Land** wait for a mode message.
- **Viz input** stays narrow: trajectory overlays, alongside the sim's own
  sensor clouds. Anything richer goes through blackbox to Foxglove.

## 8. Implementation notes

Branches, all named `nocholasrift/sim-interface`: volasim (cut from `main`),
volasim-msgs (both the submodule and the sibling checkout), volasim-recorder,
and rfn3d, which lives in a separate worktree at `../rfn3d-sim-interface`, cut
from `feat/jps3d-blackbox-debug`.

Where the build differs from the plan above:

- **The controller sends zero thrust while idle.** Without that, a controller
  waiting for its first goal sends nothing, so the sim would report "no
  controller" for a controller that is running fine.
- **Yaw eases to the goal's yaw on the same min-jerk profile as position**,
  from the current heading, the short way round, with `yaw_rate` filled in.
  Before this, yaw was always 0. A planner must not step yaw straight to the
  goal: the Lee controller picks whichever of the two attitudes for a heading
  is closer to the current one, so a step of over 90 degrees flies the
  opposite heading.
- **Recorded topic names changed.** Blackbox records publisher output under the
  publisher's topic, so the controller's commands are now recorded as
  `drone/0/cmd` (was `/lee_control/thrust`) and rfn3d's trajectories as
  `drone/0/trajectory` (was `/rfn3d/cmd_trajectory`).
- **The recorder no longer subscribes to trajectories itself** (`--no-traj` is
  gone). Planners publish them through blackbox, which records them as
  `drone/<id>/trajectory`, and the controller draws the path it tracks on
  `/lee_control/trajectory`.
- **The ROS bridges send `drone/0/cmd` with the port hard-coded,** in the
  bridges' existing style rather than through `interface.h`. The ROS build
  already doesn't compile on `main`: it includes `volasim/comms/msgs/*.pb.h`
  and links `myproto`, both from before volasim-msgs. Fixing that is separate
  work. The compose file no longer publishes 5557, which would now collide
  with the sim's own bind.
- **rfn3d's planner flies drone 0** (`kDroneId`), as before. It has no
  `--drone-id` flag yet.

## 9. Revision 2: names on PATH, and a planner slot

The first version still needed two terminals for a planner run: the controller
had a goal mode and a trajectory mode, and the planner's endpoint changed with
the planner. Revision 2:

- **Min-jerk is a planner.** `volasim-goto` turns goals into min-jerk
  trajectories. `volasim-lee-control` only tracks trajectories, and it binds its
  own input (`Socket::kControl`, `ipc:///tmp/volasim_control`, 5562), which
  every planner connects to. `--mode` and `--traj-endpoint` are gone. Planners
  also send each trajectory to the sim's viz socket, so the default planner's
  path is drawn too.
- **Executables are found by name.** Each build writes `setup.sh`, which puts
  its executables on `PATH`; you source it once from your shell profile, as you
  would a ROS workspace's `setup.bash`. The committed `Procfile` names
  executables (`volasim`, `volasim-lee-control`, `volasim-goto`) and holds no
  paths. Using another planner means changing one line. rfn3d's Procfile does
  exactly that with `planner_zmq`.
- **volasim's names on PATH are prefixed; its executables are not.**
  `cmake/volasim_add_to_path.cmake` writes a launcher per target into
  `build/bin/` as `volasim-<target>`, and `setup.sh` puts only that `bin/` on
  `PATH`. So the `lee-control` target is `volasim-lee-control` on PATH. The
  launchers are `exec` scripts, not symlinks: on macOS, SDL reports a symlinked
  program's directory as the link's, so the sim looked for `definitions/` in
  `bin/`. `exec` keeps the PID, so the Procfile runner's signals reach the
  program.
- **How another project's executables get on PATH is not volasim's concern.**
  The hook-in is the wire contract (the README's Interfaces table, plus the
  messages in volasim-msgs) plus a Procfile line, which can be a path or a
  name. rfn3d writes its own `setup.sh` and names `planner_zmq`.
- **`interface.h` is back in volasim** (`include/volasim/comms/interface.h`),
  reversing §2.5. volasim-msgs holds message definitions only. A node outside
  volasim needs only an address and a topic, so the README's Interfaces table
  is the contract for other projects, as Jupyter's messaging spec or an MQTT
  broker's topic list is; rfn3d keeps its own few address and topic strings.
  The header is volasim's own copy for its sim, nodes and tests.
- **`Goal` has no `seq`.** A goal is a value: the sim re-sends the current one,
  and a consumer acts when position or yaw differs from the goal it has. The
  seq only told a re-send from a new goal, which the values already do, and it
  made a restarted sim's numbering a problem (clock seeding, and a backward
  clock jump could still reuse one). The cost: sending the exact goal the
  drone already has is a no-op. Field 4 is reserved.
- **This is the no-ROS path.** With ROS, the bridge is the hook-in, and none
  of the Procfile setup applies.
- **The sim finds its own assets.** The build copies `definitions/` next to
  the executable. At startup, if the working directory has no `definitions/`,
  the sim moves there (`asset_root.h`), after making any `--world` path given
  relative to the working directory absolute. So it runs when started by name
  from any directory.

Known gap: restarting only the controller mid-flight drops the drone, and it
stays down until a new goal. The new controller starts with no trajectory, and
`volasim-goto` plans only when the goal changes. rfn3d replans
continuously, so it recovers by itself.

