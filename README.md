# RosEtch

RosEtch is a workstation C++17 RViz2 plugin package for drawing a route on a MentorPi M1 saved map and submitting it to the robot's existing Nav2 `NavigateThroughPoses` action. The robot continues to own localization, planning, obstacle avoidance, and motor control.

## Build

Use Ubuntu 22.04 with ROS 2 Humble. Install the workstation dependencies:

```bash
sudo apt install build-essential cmake pkg-config libssh-dev openssh-client qtbase5-dev \
  python3-colcon-common-extensions ros-humble-rviz2 ros-humble-nav2-msgs \
  ros-humble-tf2-ros ros-humble-lifecycle-msgs ros-humble-ament-cmake-gtest
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
cd ..
```

The package exports `rosetch_rviz/ControlPanel` and `rosetch_rviz/DrawingTool` from the `rosetch_rviz_plugins` library. Both share one runtime per RViz process.

## Configure and run

From the repository root, copy `ros2_ws/src/rosetch_rviz/config/deployment.example.json` to `deployment.local.json`, and edit the endpoint and deployment settings. `ROSETCH_CONFIG` must name a readable, valid JSON file; invalid configuration disables connection. Unspecified settings use the example defaults. Passwords are entered only in the panel and are never saved.

Export the uppercase `ROSETCH_CONFIG` variable in the same terminal that launches RViz. RosEtch reads the JSON file directly at plugin startup; do not source the JSON as a shell script. Sourcing the ROS workspace does not set this variable. An export in another terminal or after RViz has started does not update the running process: close RViz and launch it again after exporting the path. The commands below assume the repository root; if your JSON file is elsewhere, use its absolute path instead of `$PWD/deployment.local.json`.

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export ROSETCH_CONFIG="$PWD/deployment.local.json"

rosetch_rviz_config="$(ros2 pkg prefix --share rosetch_rviz)/config/rosetch.rviz"
test -r "$rosetch_rviz_config" && rviz2 -d "$rosetch_rviz_config"
```

Source `ros2_ws/install/setup.bash` in each new terminal before launching. The launch command resolves the installed RViz configuration through ROS, so it works from any directory after sourcing. The window should contain the **RosEtch** panel, **Draw route** tool, and **Saved map**, **Drawn route**, and **Robot position** displays. The map area stays empty until a robot is connected and a map is selected. If only the standard Grid display appears, RViz has not loaded the RosEtch configuration: a nonexistent `-d` path can leave RViz open with its default layout. Check that `ros2 pkg prefix --share rosetch_rviz` points to the workspace you built and that the configuration file is readable.

Keep the workstation domain consistent with the configuration's `ros_domain_id`. Configure the workstation's RMW and DDS discovery environment before starting RViz; `remote_environment` applies only inside the robot container. Topic/service/action names in the JSON are absolute. If names or frames change, also edit the corresponding standard RViz displays, fixed/target frames, and 2D Pose Estimate tool in a copy of `rosetch.rviz`.

The Pi must already have the `MentorPi` container, factory robot-support stack, ROS 2 Humble navigation packages, Python 3, and PyYAML. The configured SSH login must have Docker permission. `container_exec` selects the existing container account independently of the SSH login; the default explicitly uses `ubuntu`. The configured setup files must exist and are sourced in order without interactive shell initialization. The container account must be able to write `/tmp/rosetch_navigation.log`. Synchronize workstation and robot clocks and use `use_sim_time=false`.

## Use

1. Enter the Pi host, username, port, and password, then select **Connect to Pi**. Unknown or changed host keys fail; verify them with OpenSSH first.
2. Select a saved map. The selection remains locked for the session. RosEtch starts only the installed navigation launch, using the selected absolute YAML path and the robot's default TEB configuration. It refuses to start over an already available navigation action or map-parameter service.
3. Wait for the map and navigation infrastructure, then use RViz's **2D Pose Estimate** tool. An AMCL confirmation and a current map-to-base transform are required. A map/startup failure after 60 seconds requires reloading RViz; time spent waiting for manual localization is excluded.
4. Select **Draw route** (shortcut **d**). Hold the left mouse button, draw one continuous stroke, and release. The red line remains visible. Interrupted or invalid strokes require **Reset**.
5. **Start** revalidates against the latest map and submits one ordered waypoint goal. **Stop** requests cancellation; wait for a terminal result before resetting. **Reset** clears a finalized/invalid or resolved route while keeping the map and navigation session.

Start, Stop, and Reset become visibly enabled after map selection. Their handlers ignore ineligible operations. Execution with missing acceptance, missing cancellation completion, or lost communication remains unresolved; Reset and resubmission stay locked. An available server can resolve an unknown execution through the retained goal UUID. If the server no longer knows that goal, reboot the robot and restart RosEtch.

Route processing validates the original polyline, simplifies at 0.10 m, subdivides each segment at at most 0.50 m, removes nonfree intermediate waypoints and duplicate points, and checks the resulting segments again. Occupied cells may be crossed by segments because the installed navigation stack plans around obstacles; unknown cells and map bounds may not be crossed. This does not guarantee that a route is physically traversable. Small details may also be skipped by the installed behavior tree's waypoint pruning radius.

## Shutdown and verification

Close RViz normally or send SIGINT/SIGTERM. Qt exit, ROS pre-shutdown, and last-runtime destruction share synchronized cleanup. The transient Python cleanup helper signals only processes with the session's exact `ROSETCH_SESSION_ID`, using bounded INT/TERM/KILL phases. The console reports the session and whether remote termination was confirmed. No files, services, or persistent settings are installed on the robot. Loss of connectivity or forced termination can prevent cleanup confirmation.

```bash
cd ros2_ws
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

The plugin-loading tests use Qt's offscreen platform. To check actual RViz display subscriptions and QoS on a workstation with an authenticated graphical display, run `python3 src/rosetch_rviz/test/rviz_smoke.py` from `ros2_ws` with its install sourced. This smoke test does not connect to the Pi.

Tests cover configuration validation, geometry and grid traversal, route/model transitions, embedded remote helpers, and ROS runtime behavior with a fake navigation stack. Live deployment acceptance must separately verify factory bringup before/during/after the session, distinct selected map paths in separate sessions, visible maps/routes and robot position, measured heading and laser/map alignment, obstacle avoidance, cancellation, and actual route traversal. Readiness alone establishes none of those physical outcomes. Inspect the installed behavior tree to record its waypoint pruning radius without changing its parameters.
