# RosEtch

RosEtch is a workstation-side C++17 RViz2 Tool and Panel for drawing a route on a
MentorPi M1 saved map and submitting it to the robot's existing Nav2
`NavigateThroughPoses` action. The implementation follows [etch-spec.md](etch-spec.md).

The package is in [ros2_ws/src/rosetch_rviz](ros2_ws/src/rosetch_rviz). It does not
install software on the robot, edit its configuration, or publish motor commands.
The installed navigation launch retains its default TEB controller.

## Build on the workstation

Use Ubuntu 22.04 with ROS 2 Humble, Qt5, an SSH client, CMake, and colcon. Install
the package's workstation dependencies through rosdep after setting up ROS:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src -r -y
cd ros2_ws
colcon build --symlink-install --packages-select rosetch_rviz \
  --cmake-args -DBUILD_TESTING=ON -DROSETCH_CONNECTION_TESTS=ON
source install/setup.bash
colcon test --packages-select rosetch_rviz --event-handlers console_direct+
colcon test-result --verbose
cd ..
```
## Configure the deployment

Copy `ros2_ws/src/rosetch_rviz/config/deployment.example.json` to
`deployment.local.json` and set the values for the existing robot deployment.
Set `ROSETCH_CONFIG` to its absolute workstation path before opening RViz.

```bash
cp ros2_ws/src/rosetch_rviz/config/deployment.example.json deployment.local.json
# Edit deployment.local.json for your robot before starting RViz.
export ROSETCH_CONFIG="$PWD/deployment.local.json"
export ROS_DOMAIN_ID=0
```

* `ssh_endpoint` and `ssh_port` provide defaults for the RViz connection form.
  Enter the Pi's username, address, port and password in the panel. The password
  is not saved in the deployment file. Verify the Pi's host key first using
  `ssh username@address` from the same workstation account that runs RViz;
  the application rejects unknown and changed host keys. This sign-in uses
  password authentication, not SSH keys or OpenSSH configuration aliases.
* `container_exec` is the existing host-side Docker exec argument list (for
  example `["docker", "exec"]`, or `["sudo", "-n", "docker", "exec"]`).
  `container` defaults to `MentorPi`. This command must support Docker's `-d`
  detached execution flag.
* `setup_files` lists the robot's **existing** ROS Humble and workspace setup
  files, in source order. Set `need_compile` to the value used by the installed
  launch: `true` discovers `slam`'s package-share `maps` directory; `false` uses
  `/home/ubuntu/ros2_ws/src/slam/maps`.
* Connecting starts the configured container if necessary and discovers saved
  maps. Existing robot processes continue running.
* `ros_domain_id` must equal the workstation's `ROS_DOMAIN_ID` (unset means 0).
  Preserve the robot's existing DDS settings and configure the workstation's
  network/RMW discovery accordingly before running RViz. Both machines must
  discover each other over DDS; an SSH connection does not provide ROS transport.
  For ordinary LAN discovery use `ROS_LOCALHOST_ONLY=0`; deployments using a
  discovery server or Cyclone DDS profile need their matching environment/profile
  on the workstation. Any remote profile files must already exist on the robot.
  Optional `remote_environment` entries can supply existing runtime DDS
  settings and the robot's `HOST`, `MASTER`, `DEPTH_CAMERA_TYPE`, and
  `MACHINE_TYPE` launch variables to the container
  command (for example `{"ROS_LOCALHOST_ONLY":"0"}`);
  they do not edit persistent robot configuration. The example's empty object
  inherits the robot's existing environment.
* All topic/action/service names are resolved, absolute ROS names. The lifecycle
  service list is ordered BT Navigator, AMCL, map server. Frame names identify the
  robot's actual TF frames. These interfaces remain deployment checks until
  verified on the live robot.

Use synchronized workstation/robot system clocks and `use_sim_time=false`.
RosEtch's private ROS node explicitly uses system time. Match the RViz fixed
frame, Map/Marker/Pose topics, and 2D Pose Estimate topic to the JSON settings if
the robot uses different names; the supplied RViz configuration uses the default
names in the specification.

## Run

With the ROS and RosEtch workspaces sourced:

```bash
rviz2 -d "$(ros2 pkg prefix rosetch_rviz)/share/rosetch_rviz/config/rosetch.rviz"
```

Alternatively, add `rosetch_rviz/ControlPanel` through RViz's Panels menu and
`rosetch_rviz/DrawingTool` through its Tools menu. Both share one in-process
runtime and route. Keep both plugins loaded throughout an execution. Enter the
Pi's connection details in the panel and select **Connect to Pi** before
selecting a map.

1. Wait for saved map discovery and select a map. Selection locks for this
   session. Only trinary YAML maps referencing an existing PGM are listed.
2. The robot starts its existing `navigation navigation.launch.py map:=NAME` in
   detached container execution. Output goes to its ordinary temporary log,
   `/tmp/rosetch_navigation.log`. No helper scripts are copied to the robot.
3. Wait for the selected map and navigation server. RosEtch checks the map
   server's `yaml_filename`, a valid map received since this startup, the action
   server, and exposed lifecycle states. Map/action startup has a 30-second steady
   deadline; failure displays `ERROR: Map failed to load` until RViz reloads.
4. Submit the robot's initial pose with RViz's **2D Pose Estimate** tool. RosEtch
   requires a subsequent valid AMCL pose timestamp and arrival within 10 steady
   seconds, plus a map-to-base TF no older than 10 ROS seconds. If AMCL confirmation
   times out, submit the initial pose again. This accepts the operator's estimate
   and AMCL update; it does not independently establish localization convergence.
5. Select **Draw Route** (shortcut **D**) and drag with the left button. Release
   finalizes the route. The original sampled drawing stays red; Start submits one
   ordered goal with the robot's default behavior tree.
6. **Stop** requests cancellation. Wait for a terminal result before using
   **Reset**. Success displays `Route completed! Reset to start again.` Reset
   clears the drawing, waypoints, goal data, and marker, retaining the map/Nav2
   session for another drawing.

Sampling uses 0.05 m, RDP simplification uses 0.10 m, and initial waypoint spacing
is at most 0.50 m. Occupied intermediate candidates are removed without resampling.
Endpoints must be free; unknown and out-of-map cells are rejected along both the
original and processed lines. Segments may cross occupied cells, leaving detours
and feasibility to Nav2. Route detail below the installed behavior tree's pruning
radius may be skipped; inspect that existing tree during deployment.

Goal acceptance and cancellation have 10-second steady deadlines. A timeout or
three unanswered BT lifecycle probes (two-second polling/reply deadlines) retains
the unresolved goal and displays `Execution unknown`. Start and Reset stay locked.
A late acceptance is canceled; a cancellation acknowledgment alone never unlocks
Reset. When communication returns, the client queries the retained goal's result
without resubmitting it. If the server has forgotten the goal, terminate and reload
both RosEtch and robot navigation as specified.

Use Stop and wait for its terminal result before closing RViz or removing plugins.
Shutdown issues only a best-effort cancel for an available handle; closing RViz
does not confirm that the robot stopped. Goal identity is retained in memory for
the current session, not across application restarts.

## Tests without a robot

The C++ tests cover rotated map origins, segment supercover checks, unknown cells
before/after simplification and occupied-candidate removal, spacing/headings, and
navigation state transitions including late acceptance and cancellation deadlines.
Connection tests substitute a local `ssh` executable; Python tests execute the
production in-memory discovery program on temporary map fixtures.
Runtime tests use an in-process fake robot on an isolated ROS domain to check map
identity, manual localization, ordered goal submission, success, confirmed
cancellation, rejection, and the three-probe communication watchdog.

With ROS message headers and GTest available, the core can be tested without RViz
or Nav2:

```bash
cmake -S ros2_ws/src/rosetch_rviz -B build/core \
  -DROSETCH_CORE_ONLY=ON -DBUILD_TESTING=ON
cmake --build build/core -j2
ctest --test-dir build/core --output-on-failure
```

Add `-DROSETCH_CONNECTION_TESTS=ON` for SSH/configuration tests. Qt5 is the default;
`-DROSETCH_QT_MAJOR=6` allows development checks against a workstation with Qt6.
The deployment target remains Humble/Qt5. Live hardware verification must confirm
the robot's existing setup paths, map/AMCL topics, TF, lifecycle and
action names, DDS discovery, detached launch survival, and behavior-tree pruning.
