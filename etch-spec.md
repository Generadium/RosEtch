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

> ROS communications: `rclcpp`, `rclcpp_action`, `nav2_msgs`,`nav_msgs`, `geometry_msgs`, `rcl_interfaces`, `lifecycle_msgs`, and `tf2_ros`, with `tf2`/`tf2_geometry_msgs` as required for pose calculations.

> SSH: `libssh` for asynchronous SSH connection. OpenSSH also required for the operator to verify the Pi's host key before connecting.
 

>GUI and build system: Qt5 Widgets, CMake, `ament_cmake`, and `colcon`.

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
|                     Drawing Tool + Control          Panel                    |                                    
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
|   |   └── ssh_worker.hpp
│   ├── src/
│   │   ├── drawing_tool.cpp
│   │   ├── control_panel.cpp
│   │   ├── route_model.cpp
│   │   ├── route_processor.cpp
│   │   ├── navigation_client.cpp
│   │   ├── robot_connection.cpp
│   │   └── ssh_worker.cpp
│   └── config/rosetch.rviz
├── README.md
├── etch-spec.md
└── toc.md

```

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

Upon deployment, the workstation loads a deployment JSON file identified by ROSETCH_CONFIG before initializing 
RosEtch's plugins. Once initialized, the RViz panel provides fields for the user to enter the Pi's IP address or hostname,
SSH port, username, and password. A `Connect to Pi` button is placed under these fields for the user to press once
the fields have been populated. The configured SSH port and endpoint are prefilled in the form, while other 
sensitive elements such as the username and password are blank.

RosEtch uses password authentification and rejects unknown or changed SSH host keys. SSH connection, container startup, map discovery,
and ROS readiness checks run asynchronously without blocking the RViz interface.

The deployment configuration identifies the container name, host-side container control and execution commands, ordered environment
setup files, ROS domain, DDS settings, and resolved ROS topic, service, action, and frame names.

Execution of these shell scripts and programs is critical to the functionality of RosEtch. The robot's saved maps reside within
its `MentorPi` ROS 2 container at `MentorPi`. Discovery of maps and navigation startup use the same robot container and source ROS2 
Humble environment. RosEtch retrieves the map directory by utilizing the launch file's own criteria: when `need_compile` is `True`, 
use the `slam` package share directory's `maps` subdirectory. Otherwise, RosEtch uses `/home/ubuntu/ros2_ws/src/slam/maps`. The 
dropdown list contains saved map basenames from this directory.
From this list, the user is be able to select their desired map to be loaded into RosEtch.  It should be noted that in order for map to be
displayed as a loadable map, it must be deemed valid. The validation criteria is that the map must be in the `trinary` format, must have 
corresponding files in the `.yaml` and `.pgm` image formats as these identify candiate maps, otherwise the map is deemed invalid and not
displayed in the initialization. Corresponding`.pgm` files are verified through the `.yaml`image field. The map must also be able to 
loaded into `rviz` display, which is considered successful only after the existing map server loads the map and RosEtch receives the 
corresponding occupancy grid. Upon navigation startup request, a 30 second steady clock is used as a deadline. If the map is not 
verified or the action server is not established within the time frame, loading failures are reported with `ERROR: Map failed to 
load` and Start remains disabled until RosEtch is reloaded. 

When the user has connected RosEtch to the robot's RaspberryPi via SSH, the user will be presented with a list of 
available maps from the dropdown menu and select their desired map. Selection of the desired map will then
initiate the SSH call of the navigation program with the selected map appended as the map parameter. 

```bash
ros2 launch navigation navigation.launch.py map:=<selected_map>
```

The launch file constructs the `<selected_map>.yaml` filename inside the robot's
`slam/maps` directory. 

The launch shall execute in the robot's existing ROS 2 environment through 
the SSH-to-Docker execution arrangement already present on the MentorPi. 
RosEtch shall not install any scripts or services on the robot. Its startup 
mechanism shall ensure the launched process remains alive after the 
initiating SSH request exits.

The launch's Docker exec process shall carry a unique `ROSETCH_SESSION_ID`
environment tag from creation, inherited by its children. Normal RViz shutdown
and destruction of the last RosEtch runtime shall stop only that tagged session
before closing SSH, including a launch still starting. Shutdown is connected to
Qt's application-exit signal so it runs even if plugin references remain alive.
Cleanup sends SIGINT and uses bounded SIGTERM/SIGKILL escalation if necessary;
it does not stop the container or unrelated sessions. An unavailable SSH channel
or forced application termination can leave processes running, and failed cleanup
shall report the session ID. Existing navigation or map-server interfaces shall
prevent another launch from being started on top of the old one. Older untagged
launches require explicit manual cleanup.

The `navigation.launch.py` starts the robot's supporting launch, waits 10 
seconds, then requests Nav2 bringup. Readiness is determined by the loaded 
map, active navigation action server, lifecycle information where available, 
and localization state.

Once SSH authentication is complete, RosEtch checks the configured existing robot container. If it has stopped, RosEtch starts it and
verifies that it is running; RosEtch continues without starting another container. A missing container, denied Docker access,
or failed startup is reported on the panel.

The deployment configuration shall provide the robot SSH endpoint and authentication, the original container execution method, the 
ROS domain and network/discovery configuration, and the resolved ROS interface names. During normal operation, SSH and readiness
operations shall run without blocking the RViz GUI. Application shutdown waits for the bounded cleanup described above.

The original top-level launch defaults to `use_teb=true`, which selects the existing `nav2_controller_teb.yaml` file. RosEtch shall 
use that installed default and shall neither select a different local controller nor change its parameters. The alternate DWB 
configuration is a feature of the robot's existing launch system, not a RosEtch requirement.

RosEtch's frontend, as stated before, is implemented using `rviz` and makes use of custom `rviz` plugins
for its functionality. As such, two custom plugins `rviz` plugins are used: a Tool plugin for capturing
freehand input (mouse, pen, etc.) within the visualization of the map, and a Panel plugin for selection of
the map, navigation control, and basic operation status. Both of these components execute within the rviz
application and maintain shared route data. 

#### 3.1 Interfaces

For the implementation of RosEtch, the following interfaces are integrated with. 
It should be noted that these observed namespaces are resolved againsts the
actual robot namespace and ROS graph at runtime. Interfaces not yet verified 
on the live robot are explicitly identified.

| Interface | Type | RosEtch use | Verification |
| --- | --- | --- | --- |
| `/navigate_through_poses` | `nav2_msgs/action/NavigateThroughPoses` | Submit one ordered waypoint goal; obtain acceptance, feedback and terminal result; cancel active goal | action server on `/bt_navigator` |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Display the selected saved occupancy-grid map and use its metadata | Configured by existing map server; verify topic at runtime |
| `/tf`, `/tf_static` | TF2 transform stream | Resolve `map`-relative pose of `base_footprint` | Transform infrastructure observed; verify required transform |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Observe localization estimate and covariance | Verify topic at runtime |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Observes initial pose submission (manual)| in the supplied Nav2 runtime-topic capture |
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
Neither shall be a mandatory RosEtch dependency. The robot's 
existing top-level map launch argument shall be the initial 
implementation's map-loading method.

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


The user selects a map, waits for the robot's existing map and navigation system to become ready, draws 
a route, and presses Start to submit it. Drawing and Start shall remain unavailable until the loaded 
map and localization prerequisites are satisfied. Reset removes the current drawn route only when no 
goal is actively executing or awaiting cancellation. Stop requests Nav2 goal cancellation.

RosEtch does not change the workstation's display resolution or replace RViz's built-in Map display, 
Marker display, navigation tools, or robot-model visualization. The map shown to the user shall be the 
saved occupancy-grid map received from the robot's map server, not automatically a Nav2 local or global 
costmap. Navigation status and control availability shall follow the lifecycle specified in Section 4.2.


``` Concept illustration of the RViz frontend
_______________________________________________
| RosEtch                                  | X |
|  __________________________              |___|
| |Selected: map_01         v|                 |
| |_________________________v|                 |
|  _______  _______  _______                   |
| | START || STOP  || RESET |                  |
| |_______||_______||_______|                  |
|  __________________________________________  |
| |                                          | |
| |                                          | |
| |                                          | |
| |                   MAP                    | |
| |                                          | |
| |                                          | |
| |                                          | |
| |                                          | |
| |                                          | |
| |                                          | |
| |__________________________________________| |       
|______________________________________________|

```

The RosEtch user interface is implemented in `rviz` using a custom plugin interface.

The interface consists of two primary areas:

Map display: This area renders the selected SLAM map, robot location and 
orientation, and user-drawn route. Above the map is a dropdown menu for the user to
select various available maps.

Control panel: Occupying the remaining width to the right of the map display,
this area contains the Start, Stop, and Reset buttons, along with robot 
navigation status and relevant notifications.

```
  - Start (green): This is what the user will select once they have
   drawn and finalized their path.

  - Stop (red): This is what the user will press to halt the navigation process.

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
    |  receives `NavigateThroughPoses` goals, robot's own obstacle avoidance systems take over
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
points
as the cursor moves.

Mouse release finalizes the drawing and enables Reset. Start is enabled only after waypoint generation 
succeeds and navigation readiness is satisfied. The user has a choice to start the Navigation process
(clicking Start) or resetting the path and drawing again (clicking Reset.) Once the user
has finished drawing (mouse/cursor released after drawing) the points that are placed along
the drawn path are converted into waypoints. RosEtch preserves
the order in which the points along the drawn path are placed to assign the order in which
the waypoints are placed. This collection of points is stored as a
`std::vector<geometry_msgs::msg::Point>` vector. The user's drawn path is displayed as a continuous 
red line over the selected map. The drawing tool plugin publishes the line as a 
`visualization_msgs/msg/Marker ` message using the `LINE_STRIP` marker type. The line updates as 
drawing is in progress and remains visible after the cursor is released. It should be noted that the 
route visualiztion uses the `map` frame and does notmodify the occupancy grid itself. It remains 
visible during navigation and after completion until the user presses Reset.

A shared route data component maintains the current path drawing and makes it available to both the
rviz Tool and Panel plugins. It distinguishes the drawn route, the finalized route, and the route being
submitted for navigation. Once drawing is complete, waypoint generation commences. It should be noted 
that
individual mouse movements do not directly generate the Nav2 navigation goals, that job is designated 
to the
waypoint generation stage.

The waypoint path is composed of several `geometry_msgs/msg/PoseStamped` waypoints that are 
placed on the `map` frame in place of the thresholded points from the drawn path. RosEtch 
submits this sequence as one `NavigateThroughPoses` goal. RosEtch also retains the 
submitted route and goal identifier until execution is resolved. Drawing is enabled only when 
navigation is ready, no goal is pending or unresolved, and the previous route has been cleared.

To visualize the selected map from the robot, RosEtch utilizes rviz's Map display. To visualize the 
drawn
freehand route, rviz's Marker display is used. RosEtch does not implement its own navigation or 
localization
algorithms, it integrates with HiWonder's own programs provided on the MentorPi robot itself. 

The Drawing Tool collects an ordered polyline of `geometry_msgs::msg::Point` coordinates expressed in 
the `map` frame. It records the initial valid point, intermediate points that are at least 0.05 m from 
the preceding stored point, and the final valid point upon mouse/cursor release. The 0.05 m value is a 
proposed initial default for sampling, not a confirmed robot parameter. The Tool shall project pointer 
movement onto the map plane using the RViz viewport and shall not interpret pixel positions as 
map-frame meters without projection.

It should be noted that maps are stored in `trinary` mode, so occupancy grid cells are classified as 
occupied if their value is `100`, unknown if their value is `-1`, and unoccupied if their value is `0`. 

The process for route validation in RosEtch is as follows and occurs in this order: 

    1. The original drawn line is evaluated. Its coordinates must be finite (within map bounds) and all 
    cells that it passes through must fall within the map coordinate range and be charted on the map. 
    Drawings are rejected if they contain a failed pointer projection (not complete due to mouse/cursor 
    not capturing complete line) or if either end point of the drawing occupies an obstacle cell 
    (cannot reach goal.)
    2. The drawing is then simplified under Ramer-Douglas-Peucker with a 0.10 meter tolerance. Its 
    original endpoints are preserved.
    3. Candidate waypoints are then added along the now simplified polyline with spacing being a 
    maximum 0.5 meters.
    4. Any intermediate candidate waypoints that are placed within occupied (obstacle) cells are 
    removed. The line is not resampled, and instead the 0.5 meter threshold is lifted.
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

At startup, the RosEtch Panel retrieves supported saved map names from the robot over SSH and displays 
them in a dropdown. The user can then choose a map from the dropdown list. When the robot's navigation 
stack is started for that map, RosEtch passes the selected basename through the original top-level 
`map` launch argument. The robot's installed localization launch passes the corresponding `.yaml` file 
to `map_server`. The names of the maps in the dropdown must much the names of the valid maps in the map 
directory.

RosEtch displays the map published by the robot rather than downloading and render the `.pgm` as its 
own map display. 

Map selection cannot be changed once a map has been selected. 

RosEtch shall distinguish robot reachable, navigation startup requested, navigation server available, 
selected map loaded, and localized and ready. It will not submit a goal merely because SSH has 
connected, a process has started, or ten seconds have elapsed.

The runtime inspection confirmed that the existing `/bt_navigator` advertises the `/
navigate_through_poses` action server. RosEtch checks action-server readiness using its own 
`rclcpp_action` client. When appropriate, it checks the already exposed Nav2 lifecycle services for the 
map server, AMCL, and BT Navigator. It  also confirms receipt of the selected map and a TF transform 
from `map` to `base_footprint` before making Start available. GUI operations and ROS callbacks remain 
asynchronous.

Drawing enabled criteria is summarized by the following:

   1. The selected map has been verified (with its `map_server.yaml_filename` matching the selected 
   map), loaded and displayed.
   2. The user has set the initial pose with the supplied program's ordinary RViz 2D Pose Estimate
   tool and matching covariance and topic QoS. Confirmation requires a valid map-frame `/amcl_pose`
   message newly received after that submission and within a 10-second steady-clock window. Its
   timestamp must be within 10 ROS seconds of workstation time, using synchronized system clocks
   and `use_sim_time = false`. AMCL uses the scan timestamp, so that timestamp may precede the
   operator's click. Cached pre-submission poses do not confirm a new estimate. While waiting,
   RosEtch may request an update through AMCL's existing `request_nomotion_update` service when
   available. It does not move the robot, and its reply alone never confirms localization. The
   service name is configurable and defaults to the AMCL pose topic's namespace. Failed
   confirmation reports a missing response, invalid pose/frame, or clock mismatch and permits
   another manual estimate.
   3. The robot's navigation action server is available.
   4. A current transform from `map` to `base_footprint` is available (not exceeding 10 seconds old in 
   ROS time).
   5. No navigation goal is pending, active, awaiting cancellation, or otherwise unresolved.

Start cannot be enabled until a valid, finalized route exists for the selected map that has not been 
completed or cancelled.

When Start is selected, RosEtch reads the finalized waypoint list and submit it as a single `nav2_msgs/
action/NavigateThroughPoses` goal using an in-process C++ `rclcpp_action` client. Each `PoseStamped` is 
expressed in the `map` frame and carries a valid heading. The goal's `behavior_tree` field will be 
empty so the robot uses its own default navigation behavior tree. Deployment verification identifies 
the installed behavior tree's waypoint pruning radius, allowing small loops, fine route details, etc. 
to be skipped if they are too small. Successful completion of path traversal is equivalent to Nav2 
reporting success for the submitted goal.

The robot's existing controller_server loads the TEB controller configuration and exposes `/
follow_path`; the existing velocity smoother handles downstream commands. RosEtch does not send its own 
`/follow_path` goals or publish commands to `/cmd_vel_nav`, `/cmd_vel`, `/via_points`, or `/obstacles`. 
It may display existing plan/TEB diagnostic topics for development, but these are not required to 
execute a RosEtch route.

| State | Start | Stop | Reset |
| --- | --- | --- | --- |
| No completed drawing | Disabled | Disabled | Clear drawing, if present |
| Route finalized and navigation ready | Submit complete waypoint list | Disabled | Clear route |
| Goal submission pending | Disabled | Request cancellation | Disabled |
| Goal accepted / navigating | Disabled | Request cancellation | Disabled |
| Cancellation in progress | Disabled | Disabled | Disabled |
| Goal canceled / stopped | Disabled | Disabled | Clear route |
| Route completed successfully | Disabled | Disabled | Clear route |
| Goal rejected | Disabled | Disabled | Clear route |  
| Navigation aborted | Disabled | Disabled | Clear route |
| Cancellation rejected | Disabled | Permitted | Disabled |
| Execution unknown | Disabled | Permitted if server and goal handle available | Disabled |

For goal acceptance and cancellation completion, a deadline of 10 seconds using a steady clock is in 
place. Upon expiration, RosEtch is placed into `Execution unknown`, however this does not establish 
that the goal was rejected nor that the robot has stopped. Start and Reset remain disabled with RosEtch 
retaining the unresolved submission and any available goal identity. Stop is available while the 
submission is pending and records a cancellation request that is then sent immediately if the goal is 
accepted. A goal accepted after the deadline is also immediately canceled and is not automatically 
resubmitted.

A successful cancellation response can only be confirmed with a terminal `CANCELED` result and other 
terminal results are reported according to their actual status. If cacnellation is rejected whilst a 
goal is still active, Start and Reset remain disabled and Stop permits another cancel attempt. 

Stop initiates cancellation through the active `/navigate_through_poses` goal handle. Since 
cancellation is asynchronous, the controls do not indicate that the robot is stopped solely because 
RosEtch has sent a cancel request. The Panel waits for confirmed cancellation or another terminal 
action result before allowing Reset or a new route.

SSH Failure prevents remote discovery and startup operations but does not disable functioning ROS 
navigation controls. Loss of ROS communication (i.e. `/bt_navigator/get_state` called for three 
consecutive calls, each with a 2 second reply deadline, and no reply received) during unresolved 
execution displays `Execution unknown` and prevents new goals from being placed. Once connection is 
reestablished, RosEtch retrieves the existing goal's status/result using its retained identity and does 
not automatically resubmit the route. If this is impossible, both RosEtch and the navigation program 
must be terminated and then reloaded by the user.

After cancellation of the route is confirmed, RosEtch retains the route visualization, disables Start, 
and enables Reset. Reset clears the route and permits another drawing once navigation readiness is 
satisfied 

When the navigation action completes successfully, the Panel shall display **`Route completed! Reset to 
start again.`**, disable Start and Stop, and enable Reset. The red route remains visible until Reset is
 selected. Reset shall clear the drawing, generated waypoints, active/previous goal data, and red 
 Marker but shall not unnecessarily restart Nav2 or modify the selected map. Another route may then be 
 drawn on the same map.


### Strategy

For this project, I heavily utilized many of the files provided on the MentorPi M1 robot as well as the
extended documentation for the robot itself, ROS2 Humble, Nav2, and other related systems. One of my 
main principles when developing RosEtch was utilizing already written programming as much as possible 
so as to use what was already installed on the robot to my advantage. This involved extracting the 
files from the robot, particularly those related to the robot's navigation systems, and examining them 
within my workspace to verify their behaviors. Much of what was determined from the various files and 
scripts was documented in the specification for the RosEtch program in order to integrate RosEtch with 
the robot's own systems.
