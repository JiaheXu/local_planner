# Local planner

This ROS 2 package owns the complete Astribot local-planning pipeline: the C++
MPC/library backends, goal stages, path following, collision checks, sensor/pose
validation, launch/configuration, build scripts and tests. It communicates with
XPolicy through ROS topics and actions; it imports no XPolicy modules or robot SDK.

Orin `--basic-control` receives acknowledged `NavigateLocalGoal` actions at
`/cocomatrix/local_planner/navigate`, with feedback, result, and cancellation.
Build the interface only with `bash scripts/build_navigation_interfaces.sh` on
both PC and Orin before restarting their sessions. This does not rebuild MPC or
start ROS nodes. The PC desktop converts RViz goal/cancel topics into actions;
the basic coordinator no longer accepts legacy goal/cancel topics. Commands stay
plain Twist and the PC remains the sole SDK writer. See `docs/astribot.md`.

The Python MPC default is **simultaneous translation and target-yaw tracking**,
with a 0.1 m/s MPC translation limit and 0.03 m / 0.05 rad goal tolerances.
Translation slows to at most `0.6 * distance_m` m/s near the goal, then zero
inside 3 cm; yaw correction continues until the heading tolerance is met.
The C++ pose MPC jointly optimizes body `vx`, `vy`
and yaw rate and publishes predicted orientations. Angular speed tapers with
position and heading error. Once position error is within 3 cm, the terminal
yaw dispatch envelope is doubled (0.045 to 0.09 rad/s at the exact target).
The MPC angular ceiling is 0.15 rad/s (50% above the previous 0.1 rad/s), and
its distance/heading speed envelope is also 50% higher. The 0.2 rad/s²
acceleration limit and 0.05 rad heading tolerance remain; solver commands are
capped, never multiplied. The solver's own terminal cap still applies (0.045 rad/s
at the exact target before heading-based reduction). Rebuild the planner on Orin
after changing these C++ limits. The full planner must be rebuilt on both hosts
with `bash scripts/build.sh` because `MpcRequest` has new explicit yaw fields.
This does not require rebuilding the separate goal action interface. Restart the
manual planner after building; no build step starts a hardware writer.
Cached XY commands are re-expressed in the current chassis frame while turning.
The library backend and bounded reverse-test mode retain their staged behavior.
Forward, backward and sideways goals start without turning toward the position.
The library backend and native C++ coordinator retain their turn-first sequence.
The original library backend remains selectable. MPC is C++. For current
debugging, the default ROS coordinator is Python; `--cpp` selects the updated
native coordinator explicitly.

## Obstacle-constrained pose MPC

On Orin use `scripts/run_orin_dispatch.sh --avoid-obstacles --basic-control`.
This reads native `/livox/lidar_front` directly on domain 25; collision data
does not detour through the PC. The PC still owns the only SDK writer.
`--ignore-lidar` remains an explicit obstacle-free diagnostic choice. Both
choices support `--dry-run`, which prints the launch arguments without ROS
nodes, locks or vendor environment setup.

The cloud is transformed into the chassis frame; finite usable returns at
0.03–1.8 m height and 0.30–4 m radius are projected into XY. Floor, body and
invalid returns are excluded. For each LiDAR, each remaining return must
have another return within `front_lidar_neighbor_radius_m` (0.05 m) in 3D in
the same scan. Set this radius to zero to disable singleton removal. An enabled
filter that finds no supported points yields unknown clearance and blocks motion.
Sparse real objects can lose their only return. Every retained XY return participates; it is
not compressed into nearest-return LaserScan bins or the legacy nearest-24 QP.
Set `mpc_prediction_steps` in `config/astribot.yaml` to tune the pose MPC horizon.
Each step predicts 0.1 s. The configured 40 steps predict 4 s and return 41 poses
including the current pose. Both nodes read this integer (1–100) on startup.
YAML-only tuning needs a planner restart. Longer horizons must still meet the
40 ms solve deadline. At each
prediction knot it linearizes a squared nearest-obstacle clearance penalty
about a nominal position toward the goal. The penalty grows inside the soft
margin. A nearby obstacle supplies a tangent constraint, and exact checks
against every retained return validate the rollout and held commands.
The coordinator checks the limited command against the latest cloud.

MPC can hold at a local obstruction. It finishes an occupied goal as
`closest reachable point` when the remaining distance is within 5 mm of the
geometric lower bound imposed by a retained obstacle disk and the stationary
window completes. The Orin coordinator also finishes a blocked goal when fresh
odometry spans 3 seconds with less than 0.20 m XY displacement and 0.20 rad
wrapped yaw change between samples throughout the window. It publishes zero
and returns action success with the remaining XY distance.
A retained return at or within 0.31 m of the chassis center commands an immediate
hold. The stationary estimate flags retained returns from the 0.30 m physical
self-filter radius through the 0.31 m clearance boundary. Predicted motion checks
compare retained returns against each future chassis center.
Occluded obstacles, drop-offs, and extended arms are outside this model.
`--ignore-lidar` selects the direct-goal diagnostic. The separate library
backend uses its precomputed path assets.

The Orin boot planner reads `config/astribot.yaml` in its **source checkout** at
each start. The MPC, coordinator command checks and footprint-clearance topic
add `chassis_clearance_m` (0.30 m) and `lidar_obstacle_radius_m` (0.01 m per
retained return). Touching disks count as a collision at 0.31 m center distance.
During a collision hold the planner publishes `state: stopped for collision` and a detailed reason.
Set `route_obstacle_margin_m` (0.30 m) and `route_obstacle_cost_weight` (4.0)
to tune the MPC proximity penalty. Weight zero disables the soft penalty.
Changing these settings requires restarting only the planner. The chassis self-filter uses the physical
0.30 m body radius independently. Collision checks use all retained LiDAR points.

`/cocomatrix/local_planner/obstacles` provides a map-frame visualization of the
projected points. Display traffic is capped at 5,000 sampled points and 2 Hz;
the planner and collision checks still use the full filtered cloud. The PC
relay exposes it at `/astribot/local_planner/obstacles` for RViz. Status reports
the method and full planning point count. Diagnostic samples retain acquisition
timestamps; no raw sensor data is rewritten.

Build and test before restarting either session. Syncing source or building
does not activate this mode in an already-running planner.

## Build and check

```bash
bash /home/ubuntu/ros2_ws/src/local_planner/scripts/build.sh
bash /home/ubuntu/ros2_ws/src/local_planner/scripts/run_astribot.sh --check
```

The build installs into `ros2_ws/install/local_planner`, then runs native CTest and
Python regression tests. Native coordinator tests use isolated localhost DDS
domain 228 and shadow commands; no robot owner or hardware is started. Source config
changes require rebuilding to update the installed copy.

## Run

```bash
# Private shadow output; cannot command XPolicy's owner.
bash /home/ubuntu/ros2_ws/src/local_planner/scripts/run_astribot.sh
# Override the installed MPC default for this invocation.
bash /home/ubuntu/ros2_ws/src/local_planner/scripts/run_astribot.sh --planner=library
# Python MPC test: no cloud messages or obstacle avoidance; odometry still required.
bash /home/ubuntu/ros2_ws/src/local_planner/scripts/run_astribot.sh --python-debug --ignore-lidar
```

`--dispatch` selects `/cmd_vel`. XPolicy's **Start Astribot** starts the owner and
waits up to 60 seconds for a single automatic command publisher. Launch this
planner manually with `--dispatch`; startup automatically enables Auto Base
Control after the owner's checks pass. Wait for `enabled: true`, then send a new
RViz goal. The Python planner with `--dispatch` maintains automatic base enable:
after publisher loss or command timeout, it requests enable again once the goal
is cleared, one publisher is present, zero commands/hardware feedback are fresh
and the stop is confirmed. Transient service refusals retry at most once per
second. Faults, manual disables and joystick selection still require explicit
handling. **Cancel Goal** clears the target; **Stop Astribot** stops the desktop
session. Stop the manually launched planner separately with Ctrl+C. Do not start
a second planner or Move Forward publisher in the same dispatch session.

After sourcing this package's install, the standard ROS launch is:

```bash
ros2 launch local_planner astribot.launch.xml dispatch:=false planner_backend:=mpc
```

## Ownership and ROS interface

The C++ coordinator in `src/astribotCoordinator.cpp` handles
ROS inputs, timestamp validation, goal stages, collision gates and command output;
`src/localPlanner.cpp` provides the MPC/library backend. XML launch starts both.
The Python implementation in `python/` is the current default for debugging.
`scripts/run_astribot.sh --cpp` selects C++, and `--python-debug` selects Python;
the XML launch starts
exactly one coordinator. Both versions use odometry and cloud timestamps and do
not subscribe to LiDAR IMU. FAST-LIO still uses IMU independently.

| This package | XPolicy robot interface |
|---|---|
| Goal sequencing, MPC/library choice, path following | Sensor relay and robot observation topics |
| Front/rear cloud selection, coordinate conversion, collision checks | Sole SDK owner and hardware feedback |
| FAST-LIO pose/reference freshness checks | Command-source selection, enable/disable, watchdog |
| `/cmd_vel` or private shadow Twist publication | Final command validation and SDK yaw mapping |

The boot Orin coordinator uses `collision_lidar: both`. Each depth-one
subscription retains its newest native scan. Each arrival updates the combined
chassis-frame points used by planning, command checks, RViz and footprint clearance.
The obstacle display includes the latest usable points while either sensor is
unavailable. Motion and a clear footprint estimate require both sensors to have
fresh usable scans. Their timestamps may differ.
The standalone coordinator defaults to **front only** (`collision_lidar: front` in
`config/astribot.yaml`): `/sdk/astribot_lidar/front_scan`. Python collision
stopping is enabled (`python_collision_checks_enabled: true`): front obstacles
shape the MPC trajectory and gate translation and in-place turns. Rear data
cannot select a different source or block a goal. Explicit `collision_lidar: rear`
selects rear only; `auto` enables front-preferred selection with rear fallback
at a new goal. Rebuild/restart after changing this configuration.
Front-only mode stops if front data is unusable, even when rear is healthy. The selected feed is
pinned per goal; loss stops/cancels instead of automatically resuming on another
feed. Status reports `collision_lidar` and `collision_topic`.
Other inputs are
`/fast_lio/chassis/odometry`, `/astribot_viz/goal_pose`,
`/astribot_viz/goal_cancel` and `/astribot/base/status`. Planner output/status and
predicted paths remain under `/astribot/local_planner/`.

Configuration lives in `config/astribot.yaml` and `config/astribot_geometry.yaml`.
The geometry file pins the existing nominal front mount and the current vendor
rear-cloud-in-front-coordinates convention with source provenance;
it must agree with the robot observation-frame contract when mounts change.
There is no runtime read of XPolicy's robot profile.

See [Astribot operation and verification](docs/astribot.md) for limits and tests.
