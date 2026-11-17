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
```
File layout of RosEtch's ROS2 package

ros-etch/                                                 main project directory
├─── ros2_ws/                                             ros2 workspace
|   └── src/                                              source directory
|       └── rosetch_rviz/
|           ├── CMakeLists.txt                            CMake list containing required dependencies/packages
|           ├── package.xml
|           ├── plugin_description.xml
|           ├── include/
|           │   └── rosetch_rviz/
|           │       └── drawing_tool.hpp
|           └── src/
|                └── drawing_tool.cpp
├─ etch-spec.md                                           specification
└─ toc.md                                                 table of contents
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
also utilized to retrieve a list of the available SLAM maps listed on the robot's `/home/ubuntu/ros2_ws/src/slam/maps`
directory. From this list, the user is be able to load their desired map into RosEtch. Once the user
selects a map, the script will append the name of the map to the end of the launch command seen above (
in place of the `map_01` parameter seen in the example.) It should be noted that in order for map to be
displayed as a loadable map, it must be deemed valid. The validation criteria is that the map must have 
corresponding files in the `.yaml` and `.pgm` formats, otherwise the map is deemed invalid and not
displayed in the initialization. When RosEtch is started, the user will be presented with a list of 
available maps from the dropdown menu and select their desired map. Selection of the desired map will then
initiate the SSH call of the navigation program with the selected map appended as the map parameter. 

RosEtch's frontend, as stated before, is implemented using `rviz` and makes use of custom `rviz` plugins
for its functionality. As such, two custom plugins `rviz` plugins are used: a Tool plugin for capturing
freehand input (mouse, pen, etc.) within the visualization of the map, and a Panel plugin for selection of
 the map, navigation control, and basic operation status. Both of these components execute within the rviz
application and maintain shared route data. 

To visualize the selected map from the robot, RosEtch utilizes rviz's Map display. To visualize the drawn
freehand route, rviz's Marker display is used. RosEtch does not implement its own navigation or localization
algorithms, it integrates with HiWonder's own programs provided on the MentorPi robot itself. 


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

'''

The RosEtch user interface is implemented in `rviz` using a custom plugin interface.

The interface consists of two primary areas:

```
Map display: This area renders the selected SLAM map as a costmap, robot location and 
orientation, and user-drawn route. Above the map is a dropdown menu for the user to
select various available maps.

Control panel: Occupying the remaining width to the right of the map display,
this area contains the Start, Stop, and Reset buttons, along with robot 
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

Waypoint generation shall preserve route order,
significant changes in direction, and the final
destination. Waypoint spacing shall be configurable.
It should be noted that even if network connection
between the robot and user interface is lost, the robot can still continue along
the already loaded path (the robot has its own wireless network for remote
connection.) However, if connection is lost, the user can no longer send
commands or receive data until connection is reestablished.


#### 4.2 Mapping and Navigating

Due to the architecture of MentorPi's obstacle avoidance application, users will
be prompted to upload preprocessed maps taken previously by the MentorPi robot
upon the application's start up. On the UI side, maps are stored and selectable
from the `maps` directory which corresponds to a `maps` directory within the robot's own
ROS 2 container.

After a map is selected, it is then loaded into the rviz interface along with an icon of the 
robot in the position and orientation of the actual robot within the environment. This requires
accurate and up to date gyroscopic information provided by the robot. 

Required interfaces include:

- `/map`: Occupancy-grid information and map metadata.
- TF2: Robot position and orientation relative to
  the `map` frame.
- `NavigateThroughPoses`: Goal submission,
  navigation feedback, and task results.


Additional map interfaces, including `/map_updates`,
may be used if incremental map updating is required.

The application shall not depend on unrelated
SLAM Toolbox visualization topics unless a
specific functional requirement needs them.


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



The UI shall display a "Route completed! Reset to start
again." notification, disable Start and Stop, and
enable Reset.

The completed route shall remain displayed until
Reset is selected.


### 5\. Error Handling

---


* #### ERROR-01: Invalid Route


* #### ERROR - 02: Connection lost with server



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


