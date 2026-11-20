# RosEtch implementation review

Reviewed the current working tree on Ubuntu 22.04 with ROS 2 Humble against sections 3 and 4 of the [project specification](etch-spec.md). The existing build and 43-test run passed. The checks below also used the installed RViz plugins, an isolated ROS domain, the fake robot, and temporary fixtures. Live MentorPi operation remains unverified.

## High priority

### 1. The default RViz configuration hides the drawn route

With the shipped configuration, the ROS graph showed `/rosetch_client` publishing `/rosetch/route` and **zero subscribers**. The operator can draw and submit a route without seeing the red line. The Marker display is enabled, but Humble reads its subscription settings under `Topic`. Changing only `Marker Topic` to `Topic` in a temporary copy produced a reliable, transient-local `/rviz` subscriber. Make that change in the shipped file and check the RViz subscription during the launch smoke test. The existing runtime test supplies its own marker subscriber. [RViz configuration](ros2_ws/src/rosetch_rviz/config/rosetch.rviz#L31) · [Runtime test subscriber](ros2_ws/src/rosetch_rviz/test/runtime_tests.cpp#L115)

### 2. Start can submit a route that the current map rejects

The map callback replaces the grid, but the route model retains the waypoints calculated on mouse release. Start refreshes readiness and submits those cached waypoints. In the fake-robot test, I finalized a route, published a new grid for the same YAML with its starting cell changed from free to occupied, and waited for RosEtch to receive it. The production route processor rejected the drawing on that grid, yet pressing Start delivered the old goal to the action server. Revalidate the drawing against the current grid before submission, or invalidate its finalized state when the relevant map data changes. [Map callback](ros2_ws/src/rosetch_rviz/src/navigation_client.cpp#L68) · [Finalization](ros2_ws/src/rosetch_rviz/src/route_model.cpp#L40) · [Submission](ros2_ws/src/rosetch_rviz/src/navigation_client.cpp#L346)

## Medium priority

### 3. A cancellation reply can prevent recovery of the actual goal result

The client reduces all unsuccessful cancellation replies to one Boolean. Humble distinguishes an active goal refusing cancellation, an unknown goal ID, and a goal that has already terminated. All three put RosEtch in `CancelRejected`. If the original result was lost during a disconnection, restoring the connection leaves the operator retrying Stop on a goal the server has already finished or forgotten. The timer issues a result query only in `Unknown`. Preserve the reply code, query the retained goal for a terminal outcome when appropriate, and show the documented reload instructions if the server has forgotten it. Keep Reset locked until a terminal outcome is confirmed. This finding follows from tracing the response and recovery branches. [Cancel callback](ros2_ws/src/rosetch_rviz/src/navigation_client.cpp#L430) · [State transition](ros2_ws/src/rosetch_rviz/src/route_model.cpp#L85) · [Recovery condition](ros2_ws/src/rosetch_rviz/src/navigation_client.cpp#L242)

### 4. Losing a lifecycle service can re-enable drawing after an inactive response

For AMCL and the map server, a missing `get_state` service sets the component's active flag to true. In the fake-robot test, an explicit AMCL `INACTIVE` reply disabled readiness. Removing only that service then enabled drawing again while the other inputs stayed healthy. No `ACTIVE` reply or new localization had arrived. Track whether each optional service has been observed. Once a component reports inactivity, require positive evidence of recovery before enabling drawing or Start. [Lifecycle probe](ros2_ws/src/rosetch_rviz/src/navigation_client.cpp#L319) · [Readiness calculation](ros2_ws/src/rosetch_rviz/src/navigation_client.cpp#L238)

### 5. A delayed initial pose opens a fresh ten-second localization window

The client starts the AMCL deadline when its executor receives the initial pose. It checks that the AMCL timestamp is later than the submission timestamp, with no upper bound on that difference. In a simulated delayed-delivery check, I recorded an initial-pose timestamp, held the message for 11.5 seconds, delivered it, and then published a freshly stamped AMCL pose. RosEtch reported ready even though the specification's confirmation window had elapsed. Use the synchronized ROS timestamps to reject expired submissions and confirmations outside the specified interval, while retaining a steady-clock deadline for the local wait. [Pose callbacks](ros2_ws/src/rosetch_rviz/src/navigation_client.cpp#L73) · [Localization requirement](etch-spec.md#L467)

### 6. A missed mouse release can join two separate strokes

If RViz misses the release and the next event seen by the tool is another left-button press, `dragging_` is still true. The early `!model.canDraw()` check returns because the model is already drawing. The following move and release append to the **first** stroke, so the route can contain a connecting segment the operator never drew. Handle a fresh press during an active drag as an interruption before applying the new-drawing gate. A regression check should deliver press, move, a second press, move, and release, and verify that the combined route cannot be submitted. This finding follows from the mouse event branches. [Press and interruption handling](ros2_ws/src/rosetch_rviz/src/drawing_tool.cpp#L45) · [Append and finalize](ros2_ws/src/rosetch_rviz/src/drawing_tool.cpp#L98)

### 7. A deployment endpoint can be interpreted as an SSH option

The optional username accepts a leading hyphen, allowing the complete destination argument to start with a hyphen. The SSH invocation places it in the argument list without an end-of-options delimiter. An accepted deployment value can therefore change argument parsing or prevent the intended connection. Reject a leading hyphen on the complete endpoint and insert `--` before the destination. The existing validation test covers a malformed endpoint without a username. This finding comes from inspecting the validator and argument construction. [Endpoint validation](ros2_ws/src/rosetch_rviz/src/robot_connection.cpp#L66) · [SSH arguments](ros2_ws/src/rosetch_rviz/src/robot_connection.cpp#L175) · [Existing test](ros2_ws/src/rosetch_rviz/test/connection_tests.cpp#L74)

## Lower priority

### 8. Grid rounding can reject a route because of an unrelated unknown cell

The boundary check compares a coordinate with its nearest integer, then uses its floor to select the neighboring cell. These disagree just below an integer. With one-metre cells, I checked a vertical segment at the largest representable double below `x = 2`, from `y = 1.25` to `1.75`. Columns 1 and 2 were free. An unknown cell in column 0 caused the processor to reject the route. Compute the two cells adjacent to the same rounded boundary consistently for endpoints and grid-aligned segments. [Grid traversal](ros2_ws/src/rosetch_rviz/src/route_processor.cpp#L74)

### 9. A truncated map image is offered as a valid selection

Discovery accepts a PGM after reading just its first two bytes. I supplied a file containing only `P5`, and the production discovery routine returned it as a saved map. Selecting that entry locks the map selector, so a failed load costs the operator a timeout and reload before they can choose a working map. Validate the image structure and payload before listing it, and include a truncated image with a valid signature in the discovery tests. [Discovery filter](ros2_ws/src/rosetch_rviz/src/robot_connection.cpp#L219) · [Selection lock](ros2_ws/src/rosetch_rviz/src/navigation_client.cpp#L158)
