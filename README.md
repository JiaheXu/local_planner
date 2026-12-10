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

## Planner settings

Edit [config/astribot.yaml](config/astribot.yaml) for the desktop or Orin
two-node planner. Both nodes read this source file at startup. Restart the
planner processes while idle to apply edits. YAML-only changes need no rebuild.

| Setting | Used for |
| --- | --- |
| `goal_position_tolerance_m`, `goal_yaw_tolerance_rad` | Local arrival and terminal command limits (3 cm and 2°). Local arrival completes direct goals and the final waypoint. |
| `waypoint_handoff_position_m`, `waypoint_handoff_yaw_rad` | Global planner odometry thresholds for sending the next intermediate target (15 cm and 10°). |
| `route_entry_step_m` | Maximum approach step toward the entry waypoint. |
| `chassis_clearance_m`, `lidar_obstacle_radius_m` | Summed hard clearance from chassis center to retained LiDAR points, also used by footprint clearance reporting. |
| `route_obstacle_margin_m`, `route_obstacle_cost_weight` | Distance and weight of the MPC soft obstacle penalty outside the hard clearance. |
| `goal_ready_timeout_s`, `blocked_window_s`, `blocked_position_change_m`, `blocked_yaw_change_rad` | Time to acquire goal inputs and the local planner's blocked-motion criteria. |

The Python MPC default is **simultaneous translation and target-yaw tracking**,
with 0.03 m position and 2° heading tolerances. Both navigation backends
use linear and angular limits of 0.20 m/s and 0.20 rad/s when the current
XY target is farther than 0.10 m. At or inside 0.10 m the limits are
0.10 m/s and 0.10 rad/s. Translation stops within 0.03 m, and final yaw
alignment stops within 2°. MPC retains its combined XY (L1) speed bound,
acceleration limits, obstacle checks and predicted orientations. Rebuild on Orin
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
invalid returns are excluded. Each LiDAR groups returns from its own scan before
XY projection. Links up to `front_lidar_neighbor_radius_m` (0.05 m) apart in 3D
form connected clusters. Clusters of at least `lidar_cluster_min_points` returns
(configured as six) retain all their points. A zero link radius disables clustering. An enabled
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
and reports the remaining XY distance. The global planner aborts the queue
if the local planner reports a closest-reachable stop.
A retained return at or within 0.30 m of the chassis center commands an immediate
hold. The self-filter discards points strictly inside 0.30 m, so only a retained
point on the boundary can trigger the stationary estimate. Predicted motion checks
compare retained returns against each future chassis center.
Occluded obstacles, drop-offs, and extended arms are outside this model.
`--ignore-lidar` selects the direct-goal diagnostic. The separate library
backend uses its precomputed path assets.

The Orin boot planner reads `config/astribot.yaml` in its **source checkout** at
each start. The MPC, coordinator command checks and footprint-clearance topic
add `chassis_clearance_m` (0.30 m) and `lidar_obstacle_radius_m` (0.0 m). The hard limit is 0.30 m from the chassis center to each retained point, inclusive.
During a collision hold the planner publishes `state: stopped for collision` and a detailed reason.
Set `route_obstacle_margin_m` (0.30 m) and `route_obstacle_cost_weight` (4.0)
to tune the MPC proximity penalty. Weight zero disables the soft penalty.
For a direct goal, the soft penalty can shift the tracking reference by up to
half the remaining goal distance. This keeps the final approach pointed toward
a reachable destination. In waypoint mode the penalty slows the approach along
the recorded line. Both modes apply the hard clearance checks.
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

## Recorded waypoint routes

The basic-control coordinator exposes `/cocomatrix/local_planner/follow_waypoint_route`
using `local_planner_interfaces/action/FollowWaypointRoute`. Send the ordered
planar `map` poses in one request with a zero-based `target_index`. Sphere 18
uses index 17. The package includes the selected aligned poses from the plane test in
[config/plane_test_waypoints.json](config/plane_test_waypoints.json).

The global planner uses fresh chassis odometry to select the nearest saved
waypoint by XY distance. A tie favors the shorter recorded route to the clicked
waypoint. The local planner approaches that fixed entry using ordinary MPC
goals of at most 2.5 m each. The robot may travel off the recorded line between
waypoints. The current waypoint stays active through a detour or overshoot until
the chassis meets its handoff or final arrival tolerances.
The global planner publishes one stamped target on
`/cocomatrix/local_planner/current_goal`. The request UUID and sequence number
associate each `/cocomatrix/local_planner/current_goal_result` with its target. A direct goal
uses the same interface with one target. The local planner owns MPC solving,
LiDAR checks, command limits and arrival detection for that target.

The global planner dispatches every saved pose from entry to destination in order.
At 20 Hz the global planner checks fresh chassis odometry. When XY error is at most
15 cm and wrapped yaw error is at most 10° on the same sample, it sends the next
intermediate or final target immediately. This also advances temporary approach targets.
Each new route leg runs from the measured handoff position to the next saved pose.
For the final waypoint or a direct goal, the action waits for the matching local
arrival result. The local planner requires both 3 cm and 2° and can finish rotating
in place. Once the final waypoint is within the configured XY tolerance, the
global planner reports final alignment. The local planner handles final yaw and any XY correction
until it acknowledges arrival. If acceleration and obstacle clearance make
the first command infeasible, the planner commands zero and replans.
A pose MPC numerical failure also commands zero and gets one fresh attempt.
A second consecutive numerical failure aborts the route. A closest-reachable
stop, stale sensors or other solver failures can also abort it. A new pose or route preempts
the active action. Canceling its action handle clears the target and stops
tracking. Feedback carries the zero-based commanded segment, direction, current target,
and XY distance to that waypoint plus the length of the remaining saved legs. In RViz on the planner domain, add two Path displays
for `/cocomatrix/local_planner/route_remaining` and
`/cocomatrix/local_planner/route_lookahead`. Select the Map frame `map` and
enable pose arrows to see the recorded heading.

Build the updated interfaces with `bash scripts/build_navigation_interfaces.sh`
on both the planner and action-client hosts before starting new sessions.
In the Astribot RViz **Interact** tool, click any of the 31 saved spheres.
The desktop relay forwards the displayed route and clicked index to the route action.
For a freely chosen destination, use **2D Goal Pose**, click the position and
then click the heading. This submits one pose to the ordinary `navigate` action.

Replay the aligned chassis odometry offline from the package root with the
command below. The recording and the waypoints must use the same map alignment.

```bash
python3 scripts/replay_waypoint_route.py ~/xpolicylabdagger/output/plane_test_20261208/aligned_chassis_trajectory.csv
```
