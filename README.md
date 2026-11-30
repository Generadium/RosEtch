# RosEtch

RosEtch is a C++17 ROS 2 Humble package that adds a drawing Tool and a control
Panel to RViz2. It sends one ordered `NavigateThroughPoses` goal to MentorPi's
installed navigation stack. Planning, obstacle avoidance and motor control stay
on the robot. The implementation is in `ros2_ws/src/rosetch_rviz`.

This implementation was written anew from `etch-spec.md` and the preserved
`robot-reference` launch/configuration files. The previous package, tests,
build/install directories, deployment file and editor configuration were removed.
No implementation source or tests were restored from Git history.

## Build and test

Use Ubuntu 22.04 with ROS 2 Humble, Qt5, libssh, OpenSSH, CMake, pkg-config and
colcon. After installing ROS, resolve the workstation package dependencies:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src -r -y
cd ros2_ws
colcon build --packages-select rosetch_rviz --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select rosetch_rviz
colcon test-result --verbose
```

Tests run on an isolated ROS domain with Qt's offscreen platform. They use newly
written local robot and SSH test doubles; no robot is contacted. The remote
program tests execute the actual in-memory discovery and cleanup programs on
temporary maps and local processes carrying unique test session tags.

## Deployment

Create a fresh workstation configuration from the example:

```bash
cp ros2_ws/src/rosetch_rviz/config/deployment.example.json deployment.local.json
# Edit deployment.local.json to match the existing robot deployment.
export ROSETCH_CONFIG="$PWD/deployment.local.json"
export ROS_DOMAIN_ID=0
```

The example contains the defaults required by the specification. An omitted
`ssh_endpoint` leaves the panel host and username blank. An endpoint such as
`ubuntu@mentorpi` supplies both form defaults; passwords are entered only in
the panel. `ssh_identity_file` is accepted for compatibility but authentication
uses the entered password. Unknown JSON keys and `stop_in_container` are ignored.

Before connecting, verify the robot's host key from the workstation account that
runs RViz:

```bash
ssh -p 22 ubuntu@mentorpi
```

Use the actual host, username and port. RosEtch rejects unknown and changed keys.
It does not accept host keys automatically or install credentials on the robot.

`container_control` is the host-side command prefix used to inspect/start the
existing container, for example `["docker"]` or `["sudo", "-n", "docker"]`.
`container_exec` is the corresponding execution prefix, usually
`["docker", "exec"]`. The configured container must already exist. A stopped
container is started and inspected again; no additional container is created.

`setup_files` names existing files **inside the robot container**, sourced in
order for both map discovery and navigation. The configured `need_compile`
value is exported as `True` or `False` for the installed launch. Optional
`remote_environment` values may provide the permitted existing robot/DDS
environment settings. They are exported for these commands without persistent
robot configuration changes.

The workstation domain must match `ros_domain_id`. Workstation and robot DDS
network/RMW settings must also match the existing deployment. SSH does not
transport ROS topics or make DDS discovery work. Keep system clocks synchronized
and use `use_sim_time=false`.

All configured topic/service/action names must be absolute, including the
robot's actual namespace. Match the RViz configuration's fixed frame, Map,
Marker, AMCL and initial-pose topics when overriding the defaults. The lifecycle
service array is ordered BT Navigator, AMCL, map server.

## Run

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
rviz2 -d "$(ros2 pkg prefix rosetch_rviz)/share/rosetch_rviz/config/rosetch.rviz"
```

1. Enter the Pi host, username, port and password, then select **Connect to Pi**.
   Connection, container inspection and saved-map discovery run on an SSH worker
   thread. No connection occurs automatically when RViz opens.
2. Choose a saved map. Selection is fixed for the session. If navigation or a map
   server is already discovered, selection is refused until that stack is stopped.
3. Wait for map and navigation verification. Submit the robot's actual position
   and heading with **2D Pose Estimate**. A subsequent valid AMCL estimate within
   ten seconds confirms receipt; this is not an independent convergence test.
4. Select **Draw Route**, or press **D**, and drag with the left button. Release
   finalizes the route. An interrupted stroke or failed projection requires Reset.
5. **Start** revalidates the drawing against the latest grid and submits one
   ordered goal. **Stop** requests cancellation and waits for a terminal result.
6. After completion, rejection, abort or confirmed cancellation, **Reset** clears
   the drawing, poses, goal identity and red marker while retaining the map/session.

Start, Stop and Reset are disabled before map selection. All three remain enabled
after selection; their handlers enforce the specification's state table. A button
click that is ineligible performs no navigation/reset operation.

The route samples XY motion at 0.05 m and always retains a valid release point.
RDP simplification uses a strict 0.10 m tolerance and finite-segment distance.
Each simplified segment gets `ceil(length / 0.50)` equal subdivisions. Occupied
intermediate waypoints and consecutive duplicates are removed without resampling.
Endpoints must be free. Both the original and processed segments must stay within
charted map cells; occupied cells along connecting segments are permitted.

## Map verification and diagnostics

Discovery checks sorted `*.yaml` mappings with `mode: trinary`, an existing PGM
image and a two-byte `P2`/`P5` signature. It intentionally does not validate the
remaining PGM payload. With `need_compile=false`, maps come from
`/home/ubuntu/ros2_ws/src/slam/maps`; otherwise the launch's `slam` package-share
directory supplies `maps`.

For a selected `lab` map, the existing top-level launch receives `map:=lab`.
The verifier expects the corresponding **absolute robot-container YAML path**
from discovery, not a workstation path and not just the basename. Returned paths
are compared after lexical path cleaning; symlinks are not resolved on the
workstation. The received grid must have valid trinary cells/metadata, the
configured frame, and a map-load timestamp at or after selection.

The specification's 30-second steady-clock startup budget starts at selection.
It includes SSH launch dispatch, the robot launch's ten-second delay, Nav2
startup and ROS discovery. Startup succeeds only after the selected map and
action server are verified. Expiration is latched until RViz is reloaded.

A pending YAML parameter request is retained until the startup deadline, so a
reply slower than two seconds can still establish map identity. After successful
startup, parameter monitoring sends one request at a time, two seconds after a
reply, with a ten-second response limit. A missing service, timeout or incorrect
reply blocks new drawing/submission. Two-second deadlines specified for lifecycle
and no-motion requests are handled separately.

The panel distinguishes unavailable services, parameter type errors, path
mismatches, invalid grids, wrong frames and stale map-load timestamps. Open
**Map verification details** to see expected/returned YAML paths, the configured
service, timestamps and readiness flags. Changes and startup failures are also
recorded through the ROS logger. If the map renders but verification fails, use
these values to identify the unmet condition. Verify the same node from the
workstation's ROS environment, substituting its actual namespace:

```bash
ros2 param get /map_server yaml_filename
ros2 action info /navigate_through_poses
```

AMCL confirmation uses local steady-clock receipt order and a ten-second window.
Its ROS timestamp may precede the manual estimate but must be within ten seconds
of workstation time. Pose position/covariance must be finite and quaternion norm
must satisfy the specification. TF translation/rotation must also be finite;
its timestamp must be within ten seconds of workstation time. Lifecycle probes
run every two seconds; three unanswered BT probes declare communication lost.
Unavailable AMCL/map lifecycle services are treated as optional, including after
an earlier inactive response.

## Execution uncertainty and shutdown

Goal acceptance and cancellation completion have ten-second steady deadlines.
Expiry keeps the submitted route and known goal identity in **Execution unknown**.
Reset and new submissions remain ineligible. Stop before acceptance is remembered;
late acceptance triggers cancellation. A cancel acknowledgement is not proof of
stopping. Only a terminal result resolves execution.

Once communication returns, an unknown execution with a retained handle uses one
`get_result` long poll. It is not expired by the lifecycle probe timer. Another
communication-loss event invalidates that pending request and allows recovery
after the next reconnection. An unknown-goal response instructs the operator to
terminate/reload RosEtch and robot navigation. Routes are never resubmitted
automatically. Cancellation rejection alone does not start recovery.

The navigation launch receives a unique `ROSETCH_SESSION_ID` before its setup
shell starts. Docker exec is detached and launch output is redirected to
`/tmp/rosetch_navigation.log`. On normal application exit or destruction of the
last shared runtime, RosEtch attempts action cancellation and queues cleanup
behind any current SSH operation. SIGINT/SIGTERM also trigger session cleanup
before the ROS context shuts down, without waiting for Qt's quit event. Concurrent
ROS and Qt shutdown requests share one cleanup operation. The console reports
the session ID when cleanup starts and when its confirmation is received.
Cleanup runs in memory in the existing
container, checks exact process environment ownership, and escalates INT/TERM/KILL
for up to 6/2/1 seconds. Success requires exit zero and a complete matching
confirmation line. Cleanup is attempted once; failures log the session ID.
Unrelated processes and the container remain running. Lost SSH connectivity or
forced application termination can prevent cleanup.

The tests do not establish live MentorPi operation or interactive RViz rendering.
Deployment must verify actual namespaces, DDS reachability, clock synchronization,
saved-map paths, startup duration, TF/AMCL behavior, controller operation and the
installed behavior tree's waypoint-pruning radius. The reference parameters use
Nav2's default through-poses behavior tree; its installed XML must be inspected
on the robot to determine that radius. The installed default TEB controller is
used without parameter changes.
