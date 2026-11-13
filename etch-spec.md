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
well. The language of implementation is Python.

### 2\. Dependencies

---

In order to function, RosEtch requires the following dependencies:

> ROS 2 Humble 

> packages: `nav_msgs`, `nav2_msgs`, `tf2_ros`, `map_msgs`,
> `geometry_msgs`, `rviz_common`

> C++ (custom rviz plugin implementation)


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
```

In order to implement RosEtch, ROS2's own `rviz` module will be heavily utilized to 
create the user interface and communicate with the robot's onboard systems. The `rviz` 
custom plugin interface will account for the implementation of the control buttons (discussed
further in Section 4), map display, and drawing of the path by the user.

Decisions regarding obstacle avoidance, path traversal, etc., are handled by the
robot's own navigational system. The robot comes with HiWonder's own navigation and mapping
programs already installed and onboard, and RosEtch makes use of these programs for its own
functions. Because of this, RosEtch makes use of the SSH protocol to signal the MentorPi's 
RaspberryPi to execute programs remotely on its own ROS container. 

Commands that RosEtch will send via SSH include:

`~/.stop_ros.sh` : This script halts all other processes on the robot so that no other concurrent running
processes will affect the performance of the navigation program.

`ros2 launch navigation navigation.launch.py map:=map_01` : The obstacle navigation program of the robot
provided by Hiwonder. The `map_01` parameter seen in this case is a stand-in for the name of the map that 
the user selects. 

Execution of these shell scripts and programs is critical to the functionality of RosEtch. For this reason,
one of the components of RosEtch is a shell script that will call these various commands via SSH. SSH is
also utilized to retrieve a list of the available SLAM maps listed on the robot's `/home/ubuntu/ros2_ws/src/slam/maps/` 
directory. From this list, the user is be able to load their desired map into RosEtch. Once the user
selects a map, the script will append the name of the map to the end of the launch command seen above (
in place of the `map_01` parameter seen in the example.) It should be noted that in order for map to be
displayed as a loadable map, it must be deemed valid. The validation criteria is that the map must have 
corresponding files in the `.yaml` and `.pgm` formats, otherwise the map is deemed invalid and not
displayed in the initialization. 

RosEtch's frontend, as stated before, is implemented using `rviz` and makes use of a custom `rviz` plugin
for its functionality. As such, the custom `rviz` plugins are 

### 4\. UI Layout and Behavior

---

When the program is started, the user is first prompted to upload, or
choose from a list if the map is already loaded onto the application, a desired
SLAM map corresponding to the current location of the robot. The interface
cannot load without a selected map. Once the map is loaded, the user interface
is initialized with the robot's icon placed in a costmap in a position that corresponds to its location within the selected map.
This portion of the application makes heavy use of the robot's mapping and
localization capabilities, receiving data from the robot via the bridge node
which translates the robot's data into an interpretable and readable format for
the UI.

'''
_______________________________________________
| RosEtch                                    X |
|  __________________________________          |
| |                                  |         |
| |                                  | _______ |
| |                                  || START ||
| |               MAP                ||_______||
| |                                  | _______ |
| |                                  || STOP  ||
| |                                  ||_______||
| |                                  | _______ |
| |                                  || RESET ||
| |                                  ||_______||
| |__________________________________|         |       
|______________________________________________|

'''

The RosEtch user interface is implemented in `rviz` using a custom plugin interface.

The interface consists of two primary areas:

```
Map display: This area renders the selected SLAM map as a costmap, robot location and 
orientation, and user-drawn route.

Control panel: Occupying the remaining width to the right of the map display
, this area contains the Start, Stop, and Reset buttons, along with robot 
navigation status and relevant notifications.

  ```
  - Start (green): This is what the user will select once they have
   drawn and finalized their path.
  If the user has stopped the robot, the user can also
   press Start once again to resume the traversal.

  - Stop (red): This is what the user will press this
  button to immediately stop the robot in its tracks.

  - Reset (grey): This is what the user can press to erase the drawn path.
   This can be done before the robot commences traversal
  (before the user presses Start) or when the robot has
  been stopped while traversing (the user has pressed Stop.)
  ```
```

The application does not modify the operating system's display resolution.

#### 4.1 Commands

The `rviz` user interface will contain buttons for each command that the user
is able to send to the robot. 

Once the user has drawn their path and presses Start on the UI, a sequence
initiates as follows:

```text
User draws line over map in user interface (Rviz UI)
    |  User selects Start, points on drawn line converted to array of [x,y] coordinate points on costmap graph
    v
MentorPi onboard Nav2 
    |  receives `NavigateThroughPoses` goals, robot's own obstacle avoidance systems take over
    v
MentorPi robot begins path traversal
```


The translation of the user-drawn route into ROS
navigation coordinates is a primary responsibility
of RosEtch. This conversion accounts for the selected
occupancy grid's resolution, dimensions, origin,
and orientation.

The UI transmits the resulting ordered
map-frame coordinates to the bridge. The bridge shall validate the received coordinates
and convert them into an ordered collection of
`geometry_msgs/msg/PoseStamped` messages. In order to do this, the bridge takes into account
the scaling of both the displayed map on the UI and the map utlized by the MentorPi's obstacle detection program.


Each pose contains a header identifying the
`map` coordinate frame, a position measured in
meters, and a valid orientation quaternion. The poses are ordered in sequence and in the 
same order as the coordinate set received from the UI. These poses function in the same way
that waypoints function in the robot's `navigation` package, meaning that the robot interprets
each pose as a waypoint to be navigated toward.

Waypoint generation shall preserve route order,
significant changes in direction, and the final
destination. Waypoint spacing shall be configurable.
It should be noted that even if network connection
between the robot and user interface is lost, the robot can still continue along
the already loaded path (the robot has its own wireless network for remote
connection.) However, if connection is lost, the user can no longer send
commands or receive data until connection is reestablished.

The bridge submits the collection through
the `nav2_msgs/action/NavigateThroughPoses`
action interface. This is done by communicating the translated coordinate-waypoint set to
the robot's Nav2 `/bt_navigator` action server which is active whilst the robot is in navigation mode. 
This action cannot be completed without the robot being turned on and in navigation mode.
Once the coordinate set is precipitated to the server, the robot's own navigation modules 
then take over until further commands from the UI are received or until the robot's goal is
reached.

It should also be noted that if the starting point of the user's drawn path is not located
at the initial position of the robot, then the bridge will automatically append a coordinate point to the front of the list (the first element). This allows the robot to be able to proceed to the starting point of the path from anywhere in the environment, provided that the path to the starting point is navigable.

#### 4.2 Mapping and Navigating

Due to the architecture of MentorPi's obstacle avoidance application, users will
be prompted to upload preprocessed maps taken previously by the MentorPi robot
upon the application's start up. On the UI side, maps are stored and selectable
from the `maps` directory which corresponds to a `maps` directory within the robot's own
ROS 2 container.

The selected map must correspond to the map currently
used by the MentorPi's navigation and localization
system.
Before navigation is permitted, the bridge shall
verify that the selected map is consistent with
the robot's active navigation map and that a valid,
current robot pose is available in the `map` frame.
If these conditions cannot be verified, navigation
shall remain disabled and the user shall be notified.
The UI shall not assume the robot's position when
valid localization information is unavailable.

To obtain current robot information, the bridge
shall use the relevant ROS 2 interfaces provided
by the MentorPi.

Required interfaces include:

- `/map`: Occupancy-grid information and map metadata.
- TF2: Robot position and orientation relative to
  the `map` frame.
- `NavigateThroughPoses`: Goal submission,
  navigation feedback, and task results.

The bridge shall use a TF2 buffer and listener
to obtain the robot's current map-relative pose.

Additional map interfaces, including `/map_updates`,
may be used if incremental map updating is required.

The application shall not depend on unrelated
SLAM Toolbox visualization topics unless a
specific functional requirement needs them.

The bridge shall process ROS 2 data before
communicating it to the UI.


Due to the setup regarding the robot's own obstacle avoidance system, the user
must first upload, or choose if already loaded, a SLAM map generated by the
robot's own LiDAR sensors of the robot's current location. Once this is
complete, the user can then begin drawing out their path using their freehand
tool of choice (mouse, pen, etc.) The path is overlayed on the map displayed on
the user interface as a red line. After the user has finished drawing the path
and it has been deemed valid (not out of bounds, etc.), the user can then press
Start for the robot to begin traversal. During this process, the user's drawn
path is converted into a list of map coordinates and this list
 is sent from the UI portion of the application to the bridge node.

When the active `NavigateThroughPoses` action returns
a successful terminal result, the bridge shall notify
the UI that navigation has completed.

The UI shall display a "Route completed! Reset to start
again." notification, disable Start and Stop, and
enable Reset.

The completed route shall remain displayed until
Reset is selected.


#### 4.3 Response to UI and Navigation States

The RosEtch bridge shall maintain the authoritative state
of the navigation task.

The bridge shall communicate state changes, robot position,
orientation, navigation progress, and error information
to the PyQt5 user interface using Python mechanisms.

The UI and bridge shall operate within the same Python
application, with the ROS 2 executor operating separately
from the graphical interface event loop.

PyQt5 signals and slots shall be used to communicate
processed information from the bridge to the UI.
The UI shall not subscribe directly to ROS 2 topics.

The following navigation states shall be supported:

* `IDLE` - No active navigation task is executing.
    - Entered after successful map initialization or Reset.
    - Start is enabled when a valid route exists.
    - Reset is enabled when a drawing exists.
    - Stop is disabled.
    - Drawing a route does not initiate navigation.

* `STARTING` - A navigation request is being processed.
    - Entered when Start is pressed from `IDLE` or `HALTED`.
    - The bridge validates and submits the navigation goal.
    - Start and Reset are disabled.
    - Stop remains available to request cancellation.
    - Upon Nav2 goal acceptance, transition to `ACTIVE`.
    - Upon rejection, report an error without entering `ACTIVE`.

* `ACTIVE` - Nav2 has accepted and is executing a route.
    - Start and Reset are disabled.
    - Stop is enabled.
    - Robot position and navigation progress are
      continuously updated when valid data are available.
    - The user cannot edit the route.
    - Pressing Stop transitions to `STOPPING`.
    - Successful task completion transitions to `COMPLETED`.
    - Unsuccessful task termination transitions to `FAILED`.

* `STOPPING` - Cancellation of navigation is pending.
    - The bridge requests cancellation of the active goal.
    - Start, Stop, and Reset are disabled.
    - The route and recorded progress are preserved.
    - The bridge transitions to `HALTED` only when
      cancellation and required stopping conditions
      have been confirmed.
    - If stopping cannot be confirmed, navigation
      status shall be reported as uncertain.

* `HALTED` - Navigation has been stopped before completion.
    - The unfinished route remains stored.
    - Start and Reset are enabled.
    - Stop is disabled.
    - Pressing Start initiates a new navigation request
      for the validated unfinished portion of the route.
    - Navigation shall not automatically resume when
      an error condition disappears.

* `COMPLETED` - Nav2 has successfully finished the route.
    - The bridge reports successful completion to the UI.
    - Start and Stop are disabled.
    - Reset is enabled.
    - The completed route remains displayed until Reset.
    - Reset returns the application to `IDLE`.

* `FAILED` - Navigation could not begin or ended unsuccessfully.
    - The bridge reports the failure to the UI.
    - The original route is preserved.
    - Start is disabled until recovery has been explicitly
      defined and the required conditions are satisfied.
    - Reset is permitted once the previous navigation
      task is confirmed inactive.

* `STATUS_UNKNOWN` - The bridge cannot determine the
  current navigation task status.
    - This may occur following communication loss or
      an unconfirmed cancellation.
    - Start, Stop, and Reset are disabled.
    - The bridge shall reconcile the navigation task
      status before enabling additional commands.

The UI shall update its displayed state and button
availability only according to state changes reported
or confirmed by the bridge.

The bridge shall not assume a navigation task is active,
stopped, or completed solely because a button was pressed.

If Stop is selected while navigation is `STARTING`,
the bridge shall prevent goal submission if possible.

If the goal has already been submitted, the bridge
shall request cancellation once the goal is accepted.

Only one navigation goal shall be active or pending
at a time.

If Nav2 reports successful completion while a Stop
request is pending, the bridge shall enter
`COMPLETED` rather than `HALTED`.

If Nav2 rejects a goal or reports an aborted task,
the bridge shall enter `FAILED`.



### 5\. Error Handling

---


* #### ERROR-01: Invalid Route

  Case: The user-drawn route contains coordinates
  outside the selected map boundaries or within
  cells classified as unknown or unavailable.

  Trigger: Route validation detects one or more
  invalid coordinates before goal submission.

  Response: The bridge rejects the route and does
  not submit a navigation goal to Nav2.

  Message: "ERROR-01: Invalid route. The drawn
  path extends beyond the map or crosses an
  unavailable area. Reset and try again."

  Recovery: The user selects Reset and draws
  a new valid route.

* #### ERROR - 02: Connection lost with server

  Case: Bridge has lost communication between MentorPi's nodes and ROS 2 interfaces.

  Trigger: Bridge abruptly stops receiving messages from robot's publisher nodes
  without Stop request from UI.

  Message: "ERROR-02: Connection lost with server. Reestablish connection to
  continue sending commands / retreiving telemetry data."

  Recovery: Confirmed reception of odometry, imu, map, and navigation data from
  robot's publisher nodes.

* #### ERROR - 03: Robot not upright

  Case: While traversing the path, robot experiences excessive roll and/or pitch and stops moving.

  Trigger: Robot's `\imu` topic reports that robot has rolled more 60 degrees to
  either side. `\odom` topic also indicates robot is not moving despite in
  `ACTIVE`, indicating it is not moving and not able to move. If both conditions
  are confirmed, the robot is deemed upturned.

  Message: "ERROR - 03: Robot is upturned, reset robot and press Start to
  continue navigating."

  Recovery: Bridge confirms robot is moving by confirming a +0 m/s message
  receipt on the `\odom` topic and a below 60 degree message receipt on the
  `\imu` topic.


### 6. Testing

The following test cases shall verify the proper functionality of
RosEtch's map selection, route drawing, and navigation states.
Simulated ROS 2 data and mock Nav2 action servers may be used
where physical robot movement is not necessary.

* #### RT-1: Map Uploaded / Selected?

  Test: Determine whether a valid previously generated SLAM map has
  been selected from the application's `maps` directory and loaded
  successfully.

  Procedure:

    1) Launch the RosEtch application without a selected map.

    2) Verify that the application prompts the user to select or
       upload a map.

    3) Open the application's `maps` directory and select a valid
       saved SLAM map.

    4) Confirm that the selected map is successfully loaded and
       displayed on the user interface.

    5) Verify that the map maintains its correct proportions and
       that the application enters the `IDLE` state.

  PASS IF: The selected SLAM map loads successfully, displays
  without distortion, and the application enters `IDLE`.
  The Start button remains disabled until a valid route is drawn.


* #### RT-2: Valid Line Drawn?

  Test: Determine whether a line has been drawn by the user on
  the map and whether the application recognizes it as a valid route.

  Procedure:

    1) Launch RosEtch and load a valid SLAM map.

    2) Select two predetermined coordinate locations within the
       valid map boundaries.

    3) Using the mouse cursor, draw a continuous line between
       the two selected coordinates.

    4) Release the mouse button to complete the drawn route.

    5) Verify that the route remains visible on the map.

    6) Observe the availability of the Start and Reset buttons.

  PASS IF: A red line appears along the route drawn by the user,
  remains visible after drawing is complete, and is recognized
  as valid. Start and Reset are enabled, and no navigation goal
  is submitted until Start is pressed.


* #### RT-3: Robot `IDLE`?

  Test: Determine whether the robot and application are correctly
  represented as being in the `IDLE` state.

  Procedure:

    1) Launch RosEtch and load a valid SLAM map.

    2) Confirm that no navigation goal is currently executing
       on the robot.

    3) Verify that the bridge reports the `IDLE` state to the UI.

    4) Observe the availability of Start, Stop, and Reset.

    5) Draw a valid route on the map without pressing Start.

    6) Verify that the application remains in `IDLE` after
       the route is drawn.

  PASS IF: The bridge and UI report `IDLE`, no navigation goal
  is active, and Stop is disabled. Start remains disabled
  until a valid route is drawn, after which Start and Reset
  become enabled. Drawing a route does not initiate navigation.


* #### RT-4: Robot `HALTED`?

  Test: Determine whether RosEtch correctly identifies when
  navigation has been stopped and preserves the unfinished
  route for subsequent resumption.

  Procedure:

    1) Launch RosEtch, load a valid SLAM map, and create
       a valid route.

    2) Press Start and verify that the bridge submits a
       `NavigateThroughPoses` goal to Nav2.

    3) Simulate Nav2 accepting the navigation goal and
       confirm that RosEtch enters the `ACTIVE` state.

    4) While the navigation task is active, press Stop.

    5) Confirm that the bridge requests cancellation of
       the active Nav2 navigation goal.

    6) Simulate confirmation of navigation cancellation
       by Nav2.

    7) Observe the reported machine state and the
       availability of Start, Stop, and Reset.

    8) Confirm that the unfinished route remains stored
       and displayed on the map.

  PASS IF: The bridge requests cancellation of the active
  navigation goal and enters `HALTED` only after cancellation
  and the required stopped condition are confirmed. Stop is
  disabled, Start and Reset are enabled, and the unfinished
  route remains available for resumption.


* #### RT-5: Robot `ACTIVE`?

  Test: Determine whether the bridge correctly reports the
  `ACTIVE` state while the robot is executing a user-defined
  navigation route.

  Procedure:

    1) Launch RosEtch, load a valid SLAM map, and create
       a valid route.

    2) Press Start.

    3) Confirm that the bridge validates the route and
       submits a `NavigateThroughPoses` action goal to Nav2.

    4) Simulate Nav2 accepting the navigation goal.

    5) Verify that the bridge reports the `ACTIVE` state
       to the user interface.

    6) Observe the availability of Start, Stop, and Reset.

    7) Supply simulated robot position and navigation
       feedback to the bridge.

    8) Observe the displayed robot position, orientation,
       and navigation status.

  PASS IF: Nav2 accepts exactly one navigation goal, the
  bridge and UI report `ACTIVE`, Start and Reset are disabled,
  and Stop is enabled. Robot position and navigation status
  update as new information arrives. The route remains visible
  and cannot be modified while navigation is active.
