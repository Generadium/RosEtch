RosEtch — Software Specification
======================================

Overview and scope
------------------

### 1\. Program Description

---

RosEtch is a UI application that allows the user to draw a path onto a generated
map of an environment with obstacles. A robot, in this case a MentorPi M1 by
HiWonder, will then, to the best of its ability, traverse the environment along
the user-established path. The robot's own navigational system will also be
utilized to assess any obstacles ahead and navigate around the obstacles to
traverse the path to the best of its ability.

MentorPi's onboard navigational system, mainly powered by Nav2, is utilized as
well. The language of implementation is C++.

### 2\. Dependencies

---

In order to function, RosEtch requires the following dependencies:

> ROS 2 Humble 

> ROS plugins : `rviz_common`, `rviz_rendering`, `rviz_default_plugins`, `pluginlib`, and `visualization_msgs`.

> ROS communications: `rclcpp`, `rclcpp_action`, `nav2_msgs`,`nav_msgs`, `geometry_msgs`, `rcl_interfaces`, `lifecycle_msgs`, `action_msgs`, `std_srvs`, and `tf2_ros`, with `tf2` as required for pose calculations.

> SSH: `libssh-dev` for asynchronous SSH connection. OpenSSH also required for the operator to verify the Pi's host key before connecting.

>GUI and build system: Qt5 Widgets, CMake, `ament_cmake`, and `colcon`.

>Additional: `pkg-config`

> C++ 17(custom rviz plugin implementation)

MentorPi's existing Nav2, AMCL, sensor drivers, robot controllers and
their configurations remian installed and executed only on the robot.

### 3\. Architecture and Implementation

---

```text
Boxed components indicate the scope of RosEtch.
_________________________________________________________________
|RosEtch UI(custom rviz)                                         |
|     map view, buttons, drawing                                 |
|________________________________________________________________| 
    |
    v   
MentorPi onboard Nav2 
    |  planned trajectories / motor-control interface
    v
MentorPi robot controllers, sensors and hardware

---

Expanded section of RosEtch's architecture. This comprises the boxed section of the diagram above

_________________________________________________________________
|                    RosEtch - Rviz Plugins                      |
|                   ------------------------                     |
|                                                                |
|                Drawing Tool + Control Panel                    |                                    
|                             |                                  |
|                       ______|______                            |
|                      |             |                           |
|                      v             v                           |
|                     SSH         ROS 2 DDS                      |
|                      |_____________|                           |
|                             |                                  |
|                             v                                  |
|________________________________________________________________|
                              |
                              v
                           MentorPi
```
```text
File layout of RosEtch's ROS2 package

ros-etch/
├── ros2_ws/src/rosetch_rviz/
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── plugin_description.xml
│   ├── include/rosetch_rviz/
│   │   ├── drawing_tool.hpp
│   │   ├── control_panel.hpp
│   │   ├── route_model.hpp
│   │   ├── route_processor.hpp
│   │   ├── navigation_client.hpp
│   │   ├── robot_connection.hpp
│   │   ├── session_journal.hpp
|   |   └── ssh_worker.hpp
│   ├── src/
│   │   ├── drawing_tool.cpp
│   │   ├── control_panel.cpp
│   │   ├── route_model.cpp
│   │   ├── route_processor.cpp
│   │   ├── navigation_client.cpp
│   │   ├── navigation_state.cpp
│   │   ├── robot_connection.cpp
│   │   ├── session_journal.cpp
│   │   └── ssh_worker.cpp
│   └── config/rosetch.rviz
├── README.md
├── etch-spec.md
└── toc.md

```


Implementation contract for RosEtch

| Item | Required contract |
|------|-------------------|
| Ros package | `rosetch_rviz` |
| Plugin library | `rosetch_rviz_plugins` |
| Panel plugin identifier | `rosetch_rviz/ControlPanel` |
| Drawing tool plugin identifier | `rosetch_rviz/DrawingTool` |
| Shared runtime | The Panel and Drawing Tool share one connection, route state, navigation client, and goal-tracking state per RViz process. |
| ROS client node | Named `rosetch_client`; global ROS arguments are disabled, and configured TF topic remappings are applied explicitly. |
| Readiness refresh | Every 100 ms while runtime is operating. |
| Thread ownership | SSH operation run on their own worker thread: ROS Executor runs independently; widget and shared route-state updates are delivered to the Qt GUI thread |
| SSH connection timeout | Configured as 5 seconds |
| Ordinary remote command limit | 15 seconds |
| Cleanup remote command limit | 15 seconds, including the total of the signalling periods described later|
| Previous navigation interface wait | Up to 15 seconds after confirmed recovery cleanup; checked every 100 ms before enabling map selection. |
| Remote output limit | A command fails if combined stdout and stderr exceed 4 MiB |
| Robot side helper dependencies | Existing Python 3; existing PyYAML for map discovery. Helpers execute transiently without installing files. |
| Configuration initialization | Missing, unreadable, malformed, or invalid `ROSETCH_CONFIG` produces an initialization error and prevents connection. |

These fixed runtime values shall not be presented as additional deployment JSON settings unless configuration support is separately specified.

Map discovery shall tolerate environment-setup banners and other unrelated output. Its structured response is a line beginning with `ROSETCH_MAPS=`, followed by a JSON array. Each accepted entry contains a display `name` and an absolute robot-container `yaml` path.

Example structured response:

`ROSETCH_MAPS=[{"name":"lab west","yaml":"/home/ubuntu/ros2_ws/src/slam/maps/lab west.yaml"}]`

Navigation startup uses the entry’s complete `yaml` value as one shell-quoted `map:=` argument. 
Cleanup confirmation follows the exact session-confirmation protocol in Section 3.


In order to implement RosEtch, ROS2's own `rviz` module will be heavily utilized to 
create the user interface and communicate with the robot's onboard systems. The `rviz` 
custom plugin interface will account for the implementation of the control buttons (discussed
further in Section 4), map display, and drawing of the path by the user.

All RosEtch software and files are installed within the `ros2_ws` workstation as a package.
This includes custon rviz plugins, the shared route model, the route processor, SSH integration,
and the action client.

RosEtch utilizes two independent communication channels. SSH is
utilized for saved map discovery as well as invoking the robot's
existing navigation launch procedures. ROS 2 DDS carries occupancy 
grid data, transforms, localization information, navigation action 
goals, action feedback and cancellation requests. SSH connectivity 
alone cannot be used to establish these connection as functional.

RosEtch loads the deployment JSON identified by `ROSETCH_CONFIG` when its shared runtime is first created. 
Connection begins only when the user selects `Connect to Pi`.

The panel displays these fields in order: `Pi IP or hostname`, `Username`, `SSH port`, and `Password`. The configured 
endpoint supplies the host and, when written as `user@host`, the username. Otherwise, the username starts blank. 
The configured `ssh_port` initializes the field with 22 used when omitted. The password starts blank and uses masked input.

Before connecting, the panel trims the host and username and requires nonempty host, username, and password values. 
It clears the password field before dispatching the request and overwrites its local password buffers after use.

`SshWorker` maintains a persistent `libssh` session on a dedicated `QThread`. It uses password authentication and accepts
only an already trusted SSH host key. Unknown or changed keys cause connection failure; the operator must verify 
the key using OpenSSH first.

The Connect button is enabled only while no navigation startup has been requested, no goal is unresolved, 
and the connection component is idle. Reconnection clears the discovered map list.

The deployment configuration identifies the container name, host-side container control and execution commands, ordered environment
setup files, ROS domain, DDS settings, and resolved ROS topic, service, action, and frame names.

Default configuration format:
{
  "ssh_endpoint": "ubuntu@mentorpi",
  "ssh_port": 22,
  "container_control": ["docker"],
  "container_exec": ["docker", "exec", "-u", "ubuntu"],
  "container": "MentorPi",
  "setup_files": [
    "/opt/ros/humble/setup.bash",
    "/home/ubuntu/ros2_ws/.typerc",
    "/home/ubuntu/ros2_ws/install/setup.bash"
  ],
  "need_compile": false,
  "ros_domain_id": 0,
  "remote_environment": {
    "HOST": "/",
    "MASTER": "/"
  },
  "map_frame": "map",
  "base_frame": "base_footprint",
  "map_topic": "/map",
  "marker_topic": "/rosetch/route",
  "amcl_pose_topic": "/amcl_pose",
  "initial_pose_topic": "/initialpose",
  "amcl_update_service": "/request_nomotion_update",
  "navigation_action": "/navigate_through_poses",
  "map_parameters_service": "/map_server/get_parameters",
  "lifecycle_services": ["/bt_navigator/get_state", "/amcl/get_state", "/map_server/get_state"],
  "tf_topic": "/tf",
  "tf_static_topic": "/tf_static"
}

Discovery and navigation startup shall use the same configured container execution identity and ordered environment setup. For the 
MentorPi deployment, execution uses the ubuntu container account to match the factory ROS processes. The SSH login account and 
container execution account are separate settings.

Setup files shall be sourced explicitly in the configured order during noninteractive execution. Startup shall not depend on 
interactive shell initialization. Robot-specific environment values are obtained from the existing robot environment, including .
typerc; configured environment overrides are applied afterward.

The MentorPi deployment shall explicitly supply the execution-user and setup-file settings shown above.

Configuration strings must be nonempty when explicitly supplied. Command and setup-file arrays 
must contain at least one nonempty string and every array element must be non empty.
`need_compile` must be a JSON boolean. The SSH port must be an integer from 1 through 65535. 
`ros_domain_id` must be an integer from 0 through 232 and equal the workstation’s `ROS_DOMAIN_ID`, whose
unset value is treated as zero. Topic, action, and service names must begin with `/`. 
The lifecycle list must contain exactly three entries, ordered BT Navigator, AMCL, then map server.

remote_environment accepts string values only for `HOST`, `MASTER`, `DEPTH_CAMERA_TYPE`, `MACHINE_TYPE`, 
`ROS_LOCALHOST_ONLY`, `ROS_DISCOVERY_SERVER`, `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI`, `FASTRTPS_DEFAULT_PROFILES_FILE`, `ROS_AUTOMATIC_DISCOVERY_RANGE`, and `ROS_STATIC_PEERS`.

`ssh_identity_file` is still parsed but has no effect on authentication. 
`stop_in_container` has no effect. Unrecognized configuration keys are ignored.

Execution of these shell scripts and programs is critical to the functionality of RosEtch. The robot's saved maps reside within
its `MentorPi` ROS 2 container at `MentorPi`. Discovery of maps and navigation startup use the same robot container and source ROS2 
Humble environment. RosEtch retrieves the map directory by utilizing the launch file's own criteria: when `need_compile` is `True`, 
use the `slam` package share directory's `maps` subdirectory. Otherwise, RosEtch uses `/home/ubuntu/ros2_ws/src/slam/maps`. The 
dropdown list contains saved map basenames from this directory.

Discovery examines .yaml files in sorted order. Each candidate must parse as a YAML mapping with mode: trinary. Its image field 
must identify an existing file with a case-insensitive .pgm extension and an initial two-byte signature of P2 or P5. Discovery does 
not validate the remaining image header or pixel payload.

Each listed map contains its YAML basename and absolute YAML path. Actual load verification occurs after navigation startup: 
the map server’s yaml_filename must match the selected path after path cleaning; the received occupancy grid must use 
the configured map frame, and have map_load_time at or after the selection timestamp (ROS workstation time).
RosEtch requests only the `yaml_filename` from the configured map-parameter service. A valid response 
contains exactly one string value.

Once a map is selected, map verification and action-server (lifecycles, etc.) startup
have a 60-second steady-clock deadline which starts once a map is selected from the dropdown menu.
Manual localization may occur before this deadline expires.
Failure displays `ERROR: Map failed to load` and prevents drawing and goal submission until RViz is reloaded. 
The control buttons retain the enabled-state behavior defined in Section 4. 
Localization, which is initiated by the user, is not included in the 60 second deadline.

When the user has connected RosEtch to the robot's RaspberryPi via SSH, the user will be presented with a list of 
available maps from the dropdown menu and then be able to select their desired map. Selection of the desired map will then
initiate the SSH call of the navigation program with the selected map appended as the map parameter. 

After SSH authentication and container verification, RosEtch recovers a recorded, abandoned RosEtch session
before enabling map selection. Recovery uses only that session's recorded UUID and requires the cleanup
confirmation defined below. It then waits up to 15 seconds for both the configured navigation action server
and map-parameter service to disappear. Failure to confirm cleanup or disappearance blocks map selection
and instructs the user to reboot the robot and restart RosEtch.

Navigation with unknown ownership is never terminated automatically. Without an abandoned session record,
an already available navigation action server or map-parameter service blocks connection completion and
requires a reboot. Before accepting a map selection, RosEtch checks these interfaces again.

Session ownership is stored only on the workstation, under the Qt GenericDataLocation's
`rosetch/sessions` directory (`$XDG_DATA_HOME/rosetch/sessions`, normally
`~/.local/share/rosetch/sessions`). The private journal is keyed by the verified SSH host-key SHA-256
fingerprint and container name. It records a canonical UUID without braces, the container control/execution
settings, and the cleanup phase; it contains no SSH password. A per-target process lock is held from
authenticated connection through worker destruction. A living owner is never evicted because of lock age.
An abandoned lock can be reclaimed only after its owning process has exited. Different execution settings
cannot bypass the same target's lock, and a mismatched or malformed record blocks recovery.

The version 2 journal is atomically committed with phase `launching` before issuing the navigation launch.
Only a successful return from the detached launch command, followed by an atomic journal commit, changes
the phase to `running`. If either step fails or is interrupted, tagged processes are still eligible for
best-effort cleanup, but cleanup cannot retire the journal or enable map selection: an empty process scan
cannot rule out a detached exec that has not started yet. The operator must reboot the robot and archive
the record using the procedure below. Version 1 `running` records are treated as unacknowledged launches;
version 1 cleanup confirmations are treated as unresolved because they did not establish launch completion.
No prior session is inferred from another process's environment or from an available ROS interface.
Sessions owned by another active client remain untouched.

Normal Qt application exit and destruction of the last shared runtime initiate shutdown, including best-effort action
cancellation and remote session cleanup. In case of failed or incomplete startups, cleanup is also initiated to
make the best effort to terminate as many residual processes from RosEtch as possible.

ROS context pre-shutdown shall also initiate remote session cleanup when shutdown results from SIGINT, including 
terminal Ctrl+C, or SIGTERM. This cleanup shall not depend on Qt subsequently emitting its application-exit signal.

Concurrent ROS and Qt shutdown requests shall share one synchronized cleanup operation. 
Shutdown shall close drawing and goal admission before cleanup begins, disable connection, map, and route
controls, and prevent readiness refreshes from reopening admission. Goal submission and shutdown admission
shall be synchronized across the GUI and ROS signal threads. A goal accepted after shutdown begins shall
receive best-effort cancellation when its handle arrives. GUI-owned state and timer updates remain on the GUI thread.
The console shall identify the session when cleanup starts and report whether cleanup was confirmed or failed. 
Cleanup shall affect only processes carrying the exact `ROSETCH_SESSION_ID` belonging to the current or recorded abandoned RosEtch session.
Factory bringup and unrelated processes shall remain running. Broad ROS termination scripts shall not be used 
for RosEtch session cleanup.

Cleanup executes a transient in-memory Python program inside the existing container. 
It locates processes whose NUL-separated environment contains the exact `ROSETCH_SESSION_ID=<uuid>` 
entry and recheck ownership immediately before signaling each process.

Cleanup applies SIGINT for up to six seconds, SIGTERM for up to two seconds, 
and SIGKILL for up to one second, one after the other and polling for a termination every 0.05 seconds to confirm. 
Cleanup is confirmed only for an acknowledged launch, when the remote command exits with status zero and returns a complete newline-terminated
line equal to `ROSETCH_STOPPED=<uuid>`. An unacknowledged launch retains an unresolved record even if that remote command succeeds.
Cleanup is attempted once per session; subsequent calls return the recorded
outcome. The attempt is atomically recorded before signaling, and its outcome is persisted before a confirmed
record is removed. Failed cleanup, a crash during cleanup, or an outcome that could not be persisted leaves
an unresolved record and blocks map selection across restarts; no second remote cleanup attempt is issued.
After closing all RosEtch clients and verifying that a robot reboot stopped the old session, the operator
may archive the affected journal record and reconnect. Lost connectivity or forced termination can prevent
confirmation; automatic recovery that permits a new session is limited to a valid abandoned journal with an
acknowledged launch and no previous cleanup attempt.

```bash
ros2 launch /home/ubuntu/ros2_ws/src/navigation/launch/include/bringup.launch.py \
  "map:=<selected_absolute_robot_container_yaml_path>"
```
The map argument is constructed dynamically from the selected map’s .yaml value and shell-quoted as one argument. No 
map filenames are hardcoded; the path refers to the robot container’s filesystem.

The existing navigation-only entry point starts localization and navigation while using the factory robot-support stack already 
running.

The launch file receives the `<selected_absolute_robot_container_yaml_path>`

The launch executes in the robot's existing ROS 2 environment through 
the SSH-to-Docker execution arrangement already present on the MentorPi. 
RosEtch shall not install any scripts or services on the robot. Its startup 
mechanism ensures the launched process remains alive after the initiating SSH request exits.

Each navigation launch receives a UUID without braces through Docker's `--env ROSETCH_SESSION_ID=<uuid>`
argument before its setup shell starts. The tag is inherited by the launch and its children. Navigation
runs through detached Docker execution, with standard input redirected from `/dev/null` and output redirected to
`/tmp/rosetch_navigation.log`.  `/tmp/rosetch_navigation.log` is writable by the configured container execution account 
before startup. Log ownership and permissions are deployment prerequisites.

ROS context pre-shutdown also initiates remote session cleanup when shutdown results from SIGINT, including 
terminal Ctrl+C, or SIGTERM. This cleanup does not depend on Qt subsequently emitting its application-exit signal.
The console identifies the session when cleanup starts and report whether cleanup was confirmed or failed.
Cleanup affects only processes carrying the exact `ROSETCH_SESSION_ID` belonging to the RosEtch session. 
Factory bringup and unrelated processes remain running.

The navigation-only startup procedure does not include the former top-level robot-support launch or its ten-second delay.
Readiness is established from the selected map, navigation action-server availability, applicable lifecycle responses, 
localization confirmation, and required transforms.

Once SSH authentication is complete, RosEtch checks the configured existing robot container. If it has stopped, RosEtch starts it and
verifies that it is running; RosEtch continues without starting another container. A missing container, denied Docker access,
or failed startup is reported on the panel.

The deployment configuration provides the robot SSH endpoint and authentication, the original container execution method, the 
ROS domain and network/discovery configuration, and the resolved ROS interface names. During normal operation, SSH and readiness
operations shall run without blocking the RViz GUI. Application shutdown waits for the bounded cleanup described above.

The existing navigation-only launch defaults to `use_teb=true`, which selects the existing `nav2_controller_teb.yaml` file. 
RosEtch shall use that installed default and shall neither select a different local controller nor change its parameters. The 
alternate DWB configuration is a feature of the robot's existing launch system, not a RosEtch requirement.

Once SSH authentication has been completed, RosEtch uses `container_control` to inspect the robot's 
configured container. It starts the container once the inspection reports `false`. A missing container, 
Docker permission failure, unexpected state, or unsuccessful startup ends initialization and reports the failure.

Deployment JSON supplies connection defaults and robot runtime settings; the panel supplies the username and 
password used for authentication. Normal connection, discovery, startup, and readiness operations run asynchronously.
Shutdown waits for the cleanup described above.

RosEtch's frontend, as stated before, is implemented using `rviz` and makes use of custom `rviz` plugins
for its functionality. As such, two custom plugins `rviz` plugins are used: a Tool plugin for capturing
freehand input (mouse, pen, etc.) within the visualization of the map, and a Panel plugin for selection of
the map, navigation control, and basic operation status. Both of these components execute within the rviz
application and maintain shared route data. 

#### 3.1 Interfaces

For the implementation of RosEtch, the following interfaces are integrated with. 

| Interface | Type | RosEtch use | Verification |
| --- | --- | --- | --- |
| `/navigate_through_poses` | `nav2_msgs/action/NavigateThroughPoses` | Submit one ordered waypoint goal; obtain acceptance, feedback and terminal result; cancel active goal | action server on `/bt_navigator` |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Display the selected saved occupancy-grid map and use its metadata | Configured by existing map server; verify topic at runtime |
| `/tf`, `/tf_static` | TF2 transform stream | Resolve `map`-relative pose of `base_footprint` | Transform infrastructure observed; verify required transform |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Observe localization estimate and covariance | Verify topic at runtime |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Observes initial pose submission| in the supplied Nav2 runtime-topic capture |
| `/request_nomotion_update` | `std_srvs/srv/Empty` | Optionally request an AMCL sensor update while stationary; a service reply is not localization confirmation | Existing Humble AMCL service; availability is checked at runtime |
| `/map_server/get_parameters` | `rcl_interfaces/srv/GetParameters` | Read the `yaml_filename` parameter to verify which map is loaded | service advertised |
| `/bt_navigator/get_state`, `/amcl/get_state`, `/map_server/get_state` | `lifecycle_msgs/srv/GetState` | Check component lifecycle readiness if needed | services advertised |
| `/rosetch/route` | `visualization_msgs/msg/Marker` | Show the original drawing as a red `LINE_STRIP` in RViz | Workstation-side topic created by RosEtch |

The robot's internal navigation interfaces are not RosEtch control 
interfaces. The installed parameters use `/scan_raw` to supply 
LiDAR data to AMCL and the costmaps; the existing Navfn planner 
generates paths; the robot's default TEB controller runs under `/
controller_server` and serves `/follow_path`. The controller 
publishes `/cmd_vel_nav`; the existing velocity smoother 
subsequently publishes `/cmd_vel`. The controller also advertises 
`/global_plan`, `/local_plan`, `/teb_feedback`, `/teb_poses`, and 
`/teb_markers` for observation and diagnostics. RosEtch shall not 
publish to `/cmd_vel`, `/cmd_vel_nav`, `/via_points`, or 
`/obstacles`, and shall not send goals directly to `/follow_path`.


The sampled robot graph includes no confirmed `/map_server/load_map` service and no confirmed AMCL initial-pose service. 
Neither shall be a mandatory RosEtch dependency. 
Initial map loading uses the selected absolute YAML path passed through the existing navigation-only launch entry point.
`/odom_raw` and `/odom` are outputs of the robot’s existing odometry and state-estimation pipeline. `/scan_raw` supplies laser 
observations to the installed localization and costmap components. These interfaces may be inspected during deployment diagnostics; 
this does not require additional RosEtch subscriptions or authorize RosEtch to publish replacement data. RosEtch startup does not
create duplicate base-driver, odometry, or EKF pipelines. Each required robot transform connection has one intended publishing 
authority.

The workstation and the Pi use synchronized system clocks with `use_sim_time=false` for deployment.
RosEtch compares timestamps from the robot and workstation when checking navigation and map updates.

#### 3.2 Compatibility and Modification Constraints

RosEtch shall function exclusively as a workstation-side client 
of the MentorPi M1's installed ROS 2 Humble navigation system. It 
shall not require modification, installation, replacement, or 
removal of the robot's source code, scripts, launch files, 
packages, persistent ROS parameters, Nav2 costmaps, planner/
controller settings, localization configuration, or 
obstacle-avoidance algorithms.

RosEtch may invoke the robot's existing startup command and use its 
existing ROS interfaces to obtain map data, submit/cancel navigation 
goals, and read navigation feedback. These are runtime operations, 
not edits to the robot's installed software. Existing robot 
software may continue to create its ordinary runtime logs.

All RosEtch-specific compiled libraries, GUI configuration, 
waypoint-processing logic, and 
remote-access logic shall reside on the workstation. RosEtch shall 
not require a robot-side bridge process, a new robot-side service, 
direct motor control, or changes to the TEB/DWB controller setup.

When an interface or process behavior has not been verified on the 
robot, RosEtch uses the verified installed alternative rather 
than require the robot to be reconfigured to support the assumption.

#### 3.3 RViz Plugin Responsibilities and Packaging

RosEtch provides one `ament_cmake` ROS 2 package that exports two 
RViz plugins through `pluginlib`: a `rviz_common::Tool` for route 
drawing and a `rviz_common::Panel` for map selection, navigation 
controls, and status. Both plugins are loadable into the existing 
RViz2 application after the RosEtch workspace is sourced.

The Tool records pointer positions expressed in the selected map 
frame and request route visualization updates. A shared route model 
owns the selected map identifier, sampled drawing, finalized 
waypoint sequence, and route execution state. The Panel presents 
controls and status, while a route processor converts the finalized 
drawing to navigation poses. An in-process `rclcpp_action` client 
owns goal submission, goal-handle tracking, feedback, cancellation, 
and terminal-result handling.

Factory bringup remains running throughout a RosEtch session as it supplies the robot’s hardware 
drivers, sensors, raw odometry, EKF state estimation, and associated robot transforms.

The supplied RViz configuration uses map as both the fixed frame and the view target frame. 
The robot position indicator displays `/amcl_pose` through RViz’s standard `PoseWithCovariance` display.
RosEtch does not independently estimate the displayed robot pose.

RosEtch starts only the additional map-server, AMCL, and Nav2 components required for its
navigation session. Its startup procedure does not create another instance of the factory base-driver,
odometry, or EKF pipeline.

Odometry and localization remain responsibilities of the robot’s installed software. RosEtch consumes 
occupancy grids, localization estimates, and transforms; it shall not generate or publish robot odometry, 
robot transforms, velocity commands, or motor commands.

Starting the existing Docker container does not establish that factory bringup is running or healthy. 
Availability of the factory robot-support stack is a deployment prerequisite.

The robot connection component performs SSH map discovery and startup asynchronously. Updates 
originating from ROS callbacks or remote-process results are delivered to widgets on the Qt GUI thread 
through queued signals or equivalent event dispatch. No separate custom RosEtch bridge process shall be 
required.

The package installs a `plugin_description.xml` export, compiled plugin library, and a saved RViz 
configuration containing the RosEtch Panel and standard Map and Marker displays. RosEtch uses the 
existing RViz displays rather than implement a custom map renderer or robot model display. The 
parameters for the map subscriptions/displays and route marker publication/displays are `Reliable`, 
`Transient Local`, `Keep last`, and `depth 1`. The namespace/ID of the route marker is `route_marker` 
and `0`, respectively. Upon Reset, a `DELETE` message is published for the respective pair.

The RViz configuration stores the Marker's display subscription under `Topic`. The route marker
uses a line width of 0.03 m, opaque red coloring, and a 0.02 m vertical offset from the sampled drawing.

The configuration includes a `PoseWithCovariance` display for `/amcl_pose`, using Best Effort, Volatile, 
Keep Last, depth 1. The 2D Pose Estimate tool publishes to `/initialpose`, using Reliable, Volatile, Keep Last, 
depth 5, with covariance x = 0.25, y = 0.25, and yaw = 0.06853891909122467. 

RosEtch’s own initial-pose subscription uses Reliable, Volatile, depth 10; its AMCL subscription uses 
Best Effort, Volatile, depth 10.

#### 3.4 Deployment verification

Deployment acceptance shall separately verify process ownership, communication, 
visualization, localization accuracy, and navigation execution.

Acceptance checks shall establish that:

  - Factory bringup remains operational before, during, and after a RosEtch session.

  - Different selected maps produce the corresponding absolute YAML launch arguments and pass map verification in separate sessions.

  - Estimated heading changes agree with measured physical turns, and laser observations align with mapped stationary features.

  - The robot is following the waypoints in accordinance with the default Humble tree's configuration (pruning) and Nav2's replanning and obstacle avoidance behaviors

  - A route has successfully been completed (arrival of final goal and terminal `SUCCEEDED` result).

  - A route has been cancelled.

  - Upon termination, the navigation session is cleaned up.

These are deployment acceptance checks. They are not additional automatic readiness checks implemented by the current client. 
Message reception, an available publisher, or successful readiness validation does not independently establish
localization accuracy or successful route traversal.


### 4\. UI Layout and Behavior

---

RosEtch is loaded into the existing RViz2 application. RViz is able to open before a map is selected; 
as the RosEtch Panel initially presents a map-selection control, Start/Stop/Reset controls, and a 
concise navigation status. The ordinary RViz visualization viewport displays the selected 
occupancy-grid map, the robot model or position indicator after localization, and the red route marker. 
The map selector and buttons resides in a dockable RosEtch Panel, while pointer drawing is performed by 
the custom RosEtch Tool selected from RViz's tool interface.

A displayed map or successful SSH connection alone does not establish that the robot is ready. Before
accepting a drawing, RosEtch verifies the selected map, navigation action server, configured lifecycle nodes, initial pose, 
subsequent AMCL confirmation, and a current `map` to `base_footprint` transform.

The RosEtch RViz panel contains: the connection form (for SSH connection to the MentorPi), a `Connect to Pi`
button, the `Saved map` dropdown selector, a row containing the `Start`/`Stop`/`Reset` button row, and a status
indicator (drawing, navigation, etc.) Until a map is selected, Start, Stop, and Reset are disabled. After selection,
all three buttons remain enabled regardless of readiness or route execution state until shutdown disables them. Their handlers enforce the permitted
operations described below. A mouse click that is ineligible produces no corresponding navigation or reset operation.

Drawing requires navigation readiness and an empty route state. Start submits a finalized route only when readiness has been
satisfied. Stop records or sends a cancellation request when permitted. Reset clears a route only when execution has been resolved
and drawing is no longer in progress.

RosEtch does not change the workstation's display resolution or replace RViz's built-in Map display, 
Marker display, navigation tools, or robot-model visualization. The map shown to the user shall be the 
saved occupancy-grid map received from the robot's map server, not automatically a Nav2 local or global 
costmap. Navigation status and control availability shall follow the lifecycle specified in Section 4.2.


The RosEtch user interface is implemented in `rviz` using a custom plugin interface.

The interface consists of two primary areas:

Map display: This area renders the selected SLAM map, robot location and 
orientation, and user-drawn route. Above the map is a Panel menu for the user to
select various available maps.

Control panel: Occupying the remaining width to the left of the map display,
this area contains the Start, Stop, and Reset buttons, along with robot 
navigation status and relevant notifications.

```
  - Start (green): This is what the user will select once they have
   drawn and finalized their path.

  - Stop (red): This is what the user will press to request a cancellation of the navigation.

  - Reset (grey): This is what the user can press to erase the drawn path.
   This can be done before the robot commences traversal
  (before the user presses Start), or when cancellation of the route has been confirmed.
  
```

Once the user has drawn their path and presses Start on the UI, a sequence
initiates as follows:

```text
User draws line over map in user interface (Rviz UI)
    |  User selects Start, points on drawn line 
    v
MentorPi onboard Nav2 
    |  receives `NavigateThroughPoses` goals, robot's own navigation program takes over
    v
MentorPi robot begins path traversal
```

#### 4.1 Drawing

When the program is fully initialized with the map and robot location indicator displaying,
the program is ready for the user to begin drawing their desired path for the robot to
follow across the map. The user is able to draw their desired path by clicking and dragging
their mouse or cursor across the map. This is done through a custom `rviz_common::Tool` plugin
which allows the user to draw a single continuous route over the selected map using a mouse or
digital drawing utensil of their choice. If the user draws the path using a mouse, the left
mouse button is used for drawing. As the user draws, the plugin translates the pointer's position
on the map viewport into ROS `map` frame coordinates. This translation accounts for rviz's current
viewing geometry. The plugin records an initial point where the drawing begins, placing additional 
points as the cursor moves.

Mouse release finishes route processing. Reset becomes eligible. 
Goal submission becomes eligible only when processing succeeds and navigation readiness is satisfied. 
The user has a choice to start the Navigation process
(clicking Start) or resetting the path and drawing again (clicking Reset.) Once the user
has finished drawing (mouse/cursor released after drawing) the points that are placed along
the drawn path are converted into waypoints. RosEtch preserves
the order in which the points along the drawn path are placed to assign the order in which
the waypoints are placed. This collection of points is stored as a
`std::vector<geometry_msgs::msg::Point>` vector. The user's drawn path is displayed as a continuous 
red line over the selected map. The drawing tool plugin publishes the line as a 
`visualization_msgs/msg/Marker ` message using the `LINE_STRIP` marker type. The line updates as 
drawing is in progress and remains visible after the cursor is released. It should be noted that the 
route visualiztion uses the `map` frame and does not modify the occupancy grid itself. It remains 
visible during navigation and after completion until the user presses Reset.

A shared route data component maintains the current path drawing and makes it available to both the
rviz Tool and Panel plugins. It distinguishes the drawn route, the finalized route, and the route being
submitted for navigation. Once drawing is complete, waypoint generation commences. It should be noted 
that individual mouse movements do not directly generate the Nav2 navigation goals, that job is designated 
to the waypoint generation stage.

The waypoint path is composed of several `geometry_msgs/msg/PoseStamped` waypoints that are 
placed on the `map` frame in place of the thresholded points from the drawn path. RosEtch 
submits this sequence as one `NavigateThroughPoses` goal. RosEtch also retains the 
submitted route and goal identifier until execution is resolved. Drawing is enabled only when 
navigation is ready, no goal is pending or unresolved, and the previous route has been cleared.

To visualize the selected map from the robot, RosEtch utilizes rviz's Map display. To visualize the 
drawn freehand route, rviz's Marker display is used. RosEtch does not implement its own navigation or 
localization algorithms, it integrates with HiWonder's own programs provided on the MentorPi robot itself. 

The Drawing Tool collects an ordered polyline of `geometry_msgs::msg::Point` coordinates expressed in 
the `map` frame. It records the initial valid point, intermediate points that are at least 0.05 m from 
the preceding stored point, and the final valid point upon mouse/cursor release. 
The 0.05 m sampling distance is a fixed RosEtch constant. Distances use XY coordinates. A valid 
release point is appended even when it duplicates or lies closer than 0.05 m to the preceding sample 
The Tool shall project pointer movement onto the map plane using the RViz viewport and shall not interpret 
pixel positions as map-frame meters without projection.


Deactivating the drawing tool, receiving another press during a stroke, losing the held mouse button without
a release, encountering an invalid pointer projection, or losing readiness during sampling or release shall 
invalidate the stroke. The partial drawing remains visible and requires Reset; later input shall not silently 
join a second stroke to it.

Start shall regenerate and validate the finalized route against the latest received occupancy grid 
before freezing the submitted waypoint snapshot. A failed revalidation prevents submission.

Submitted poses shall use the configured map frame and receive ROS timestamps at submission.

Maps are stored in `trinary` mode, so occupancy grid cells are classified as 
occupied if their value is `100`, unknown if their value is `-1`, and unoccupied if their value is `0`. 

The process for route validation in RosEtch is as follows and occurs in this order: 

    1. The original drawn line is evaluated. Its coordinates must be finite, within map bounds, and all 
    cells that it passes through must fall within the map coordinate range and be charted on the map. 
    Drawings are rejected if they contain a failed pointer projection (not complete due to mouse/cursor 
    not capturing complete line) or if either end point of the drawing is placed within an occupied cell 
    (cannot reach goal.)
    
    2. Apply Ramer–Douglas–Peucker simplification using XY distance to the finite connecting segment and a 
    fixed 0.10 m tolerance. Preserve endpoints. Retain an interior point only when its distance is strictly 
    greater than the tolerance; equal-distance ties select the first point encountered.

    3. Resample each simplified segment independently. For segment length L, use n = ceil(L / 0.50) 
    equal subdivisions and append points at fractions j/n, for j = 1…n. Skip segments shorter than 1e-9 m.
    Initialize the candidate sequence with the first simplified point, then append each segment's subdivisions.

    4. Remove intermediate candidates whose containing cells are not free. Remove consecutive candidates 
    separated by less than 1e-9 m. Do not resample after removal.

    5. The remaining waypoints and connecting segments are once again evaluated for any out of bounds 
    or unknown cells. The route is rejected if this final check fails or if there are fewer than two 
    distinct waypoint remaining after the route processing. Headings for the finalized waypoint 
    sequence are then generated for submission to the robot's program as toward each next distinct 
    waypoint with the final heading along the last nonzero segment. Headings are also encoded as 
    normalized quarternions

It should be noted that connected segments are allowed to cross through obstacles, as the robot's 
obstacle detection program are able to determine if a traversable path is available. Removing occupied 
waypoint does not guarantee a successful traversal of the path.


#### 4.2 Navigation

RosEtch utilizes the MentorPi's existing map server, AMCL localization, Navfn global planner, Nav2 
behavior-tree navigator, TEB controller (the normal robot launch default), velocity smoother, and robot 
drivers without changing their installed configurations. RosEtch controls navigation only by submitting 
and canceling goals through the existing `/navigate_through_poses` action. Obstacle sensing, costmap 
updates, path computation, recovery behavior, local path following, and velocity generation  remain the 
responsibilities of the robot's installed software.

After SSH authentication and successful container verification, the RosEtch Panel 
retrieves supported saved map names from the robot over SSH and displays 
them in a dropdown. The user can then choose a map from the dropdown list. 
Selecting a map starts the navigation-only launch described in Section 3, 
using the selected absolute YAML path. The robot’s existing localization
launch supplies that path to map_server.

RosEtch displays the map published by the robot rather than downloading and render the `.pgm` as its 
own map display. 

Map selection cannot be changed once a map has been selected. 

Local steady clock receipt of a valid initial pose message starts a 10 second confirmation window and clears
and previous localization confirmation. An AMCL pose confirms localization upon receipt of an update from `/amcl_pose`  at or after that
initial pose receipt and no later than the deadline. Its timestamp and the time at the ROS workstation must not
differ by more than 10 seconds in either direction, and its scan timestamp may precede the initial pose message timestamp.
Successful AMCL confirmation is latched until another valid initial-pose submission or a new runtime session clears it.


Map-to-base TF validation requires finite translation, a quaternion squared norm within 0.001 of one, and an absolute timestamp 
difference from workstation ROS time no greater than 10 seconds. This bound applies to timestamps in either direction.
Readiness gates drawing and new submissions. 

Both pose messages must use the configured map frame, contain finite position and covariance values, and have a quaternion
whose squared norm differs from one by, at most, 0.001. No covariance threshold or independent convergence test is applied.

RosEtch distinguishes robot reachable, navigation startup requested, navigation server available, 
selected map loaded, and localized and ready. It will not submit a goal merely because SSH has 
connected, a process has started, or ten seconds have elapsed.

The runtime inspection confirmed that the existing `/bt_navigator` advertises the 
`/navigate_through_poses` action server. RosEtch checks action-server readiness using its own 
`rclcpp_action` client. When appropriate, it checks the already exposed Nav2 lifecycle services for the 
map server, AMCL, and BT Navigator. It  also confirms receipt of the selected map and a TF transform 
from `map` to `base_footprint` before permitting goal submission. GUI operations and ROS callbacks remain 
asynchronous. Lifecycle probes run at 2 second intervals with 2 second reply deadlines. 
BT navigator supplies the communication watchdog.

Drawing is permitted only when the route state is Empty and all navigation-readiness conditions hold:

    1. Startup completed before its deadline and has not failed.
    2. The selected YAML identity and received occupancy grid pass map verification.
    3. A valid manual initial pose has received the required AMCL confirmation.
    4. The navigation action server is available.
    5. The communication watchdog has not declared communication lost.
    6. All three lifecycle readiness flags are true.
    7. The configured map-to-base transform passes validation.

RosEtch verifies map receipt and contents; it does not inspect whether RViz’s Map display has rendered the map.

Start submits a goal only when the route is finalized, contains at least two waypoints, and navigation is ready.
Each `PoseStamped` is expressed in the `map` frame and carries a valid heading. The goal's `behavior_tree` field will be 
empty so the robot uses its own default navigation behavior tree. Deployment verification identifies 
the installed behavior tree's waypoint pruning radius, allowing small loops, fine route details, etc. 
to be skipped if they are too small/fine. 

The robot's existing controller_server loads the TEB controller configuration and exposes `/
follow_path`; the existing velocity smoother handles downstream commands. RosEtch does not send its own 
`/follow_path` goals or publish commands to `/cmd_vel_nav`, `/cmd_vel`, `/via_points`, or `/obstacles`. 
It may display existing plan/TEB diagnostic topics for development, but these are not required to 
execute a RosEtch route.

| State | Start | Stop | Reset |
| --- | --- | --- | --- |
| Empty or drawing | No submission | No cancellation | No reset |
| Invalid drawing | No submission | No cancellation | Clear route |
| Finalized | Submit when navigation is ready. | No cancellation | Clear route |
| Submission pending | No submission | Record cancellation request, send upon arrival of goal handle. | No reset |
| Active | No submission | Request cancellation | No reset |
| Cancellation in progress | No submission | No further cancellation | No reset |
| Canceled, succeeded, rejected, or aborted | No submission | No cancellation | Clear route |
| Cancellation rejected | No submission | Retry cancellation | No reset |
| Execution unknown | No submission | Request cancellation if server and goal handle are available | No reset |

For cancellation completion, a deadline of 10 seconds using a steady clock starts once
cancellation is initiated and it ends when a terminal action is reported. Upon expiration, RosEtch is placed into 
`Execution unknown` and new submissions and Rest remain ineligible.

A successful cancellation response can only be confirmed with a terminal `CANCELED` result and other 
terminal results are reported according to their actual status. If cancellation is rejected whilst a
goal is still active, new submissions and Reset remain ineligible. Upon receipt of `ERROR_GOAL_TERMINATED` and
`ERROR_UNKNOWN_GOAL_ID`, result recovery is triggered whilst Reset is locked until execution is resolved.

Goal submission and acceptance also has a deadline of 10 seconds beginning once a goal is 
submitted and it ends once the goal is accepted or denied. If the goal is neither accepted nor
denied within the 10 second deadline, `Execution unknown` is displayed and resubmission and Reset
are prohibited until execution is resolved.

Stop initiates cancellation through the active `/navigate_through_poses` goal handle. Since 
cancellation is asynchronous, the controls do not indicate that the robot is stopped solely because 
RosEtch has sent a cancel request. The Panel waits for confirmed cancellation or another terminal 
action result before allowing Reset or a new route.

SSH failure prevents further remote discovery or startup operations while leaving functioning ROS controls 
available. Three consecutive unanswered BT Navigator lifecycle requests, each with a two-second reply deadline,
declare communication lost and place unresolved execution in `Execution unknown`. If communication is lost between
the robot and RosEtch, any existing navigation session may continue until the robot reaches its goal.

Action-result recovery is attempted only in `Execution unknown`, with a retained goal handle, an available
action server, and communication no longer marked lost. RosEtch queries
`<navigation_action>/_action/get_result` using the retained UUID and keeps one recovery request outstanding.
Each result request has its own 30-second steady-clock deadline and is not expired by the ordinary
two-second probe deadline. If it expires without a reply, recovery may issue another request while execution
remains unresolved and recovery conditions still hold.

If the ten-second acceptance deadline expires without a goal handle, RosEtch waits another thirty seconds
for a late acceptance response. At forty seconds after submission, if no handle has arrived, the panel
displays `Execution unknown` with instructions to reboot the robot and restart RosEtch. Reset and
resubmission remain locked. A late acceptance or rejection, or a terminal result, can still resolve the
execution; receiving a late handle removes the missing-handle warning and permits UUID-based result recovery.

Successful navigation displays `Route completed! Reset to start again`. The buttons remain enabled, 
but Start and Stop perform no further operation. Reset clears the drawing, waypoints, goal data, 
and marker while retaining the selected map and navigation session.

### Strategy

For this project, I heavily utilized many of the files provided on the MentorPi M1 robot as well as the
extended documentation for the robot itself, ROS2 Humble, Nav2, and other related systems. One of my 
main principles when developing RosEtch was utilizing already written programming as much as possible 
so as to use what was already installed on the robot to my advantage. This involved extracting the 
files from the robot, particularly those related to the robot's navigation systems, and examining them 
within my workspace to verify their behaviors. Much of what was determined from the various files and 
scripts was documented in the specification for the RosEtch program in order to integrate RosEtch with 
the robot's own systems.
