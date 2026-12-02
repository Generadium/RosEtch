Project 2 submission
====================

Project name: RosEtch

The specification consists of the file [etch-spec.md](etch-spec.md).

Draft submission
----------------

Name: Robert Fleming
Github ID: AppleRadium

#### Contributions

Wrote specification, conducted review rounds and implementation.

#### Build and run test

Prompted with "Verify that you can build and run the project in the current git repo." Codex 6.2-Astra extra high responded: Verified that RosEtch builds and runs from the current working tree on Ubuntu 22.04 with ROS 2 Humble. A fresh colcon build succeeded, and all 43 tests passed with zero skips.

RViz launched with the installed RosEtch configuration using software OpenGL. I confirmed that /rosetch_client appeared, reached map discovery, and shut down cleanly. The check used a simulated robot connection. Live MentorPi navigation remains unverified.


### Specification review

First Editon
------------

Prompting Codex (ChatGPT 6.1 Sol High Thinking) with "Please review the etch-spec.md specification document." produced:

| Round | Findings | Main changes made |
| ----- | -------- | ----------------- |
| 1 | 15 |  GUI-thread delivery was corrected, explicit Start prerequisites and operator localization checks were added, bounds and unknown-area validation were introduced, and Resume was removed in favor of confirmed cancellation followed by Reset. |
| 2 | 12 | Added ROS/SSH dependencies, corrected map/YAML handling, removed the startup reuse contradiction, restricted map selection, clarified waypoint fidelity and fixed frames, added localization confirmation/TF freshness and route/endpoint validation, specified map/marker QoS and Reset deletion, and expanded failure/reconnection/shutdown behavior. |
| 3 | 6 | Added steady-clock action deadlines and deferred cancellation, ordered route processing with segment checks and normalized headings, aligned map discovery with the launch directory and required selected-map identity verification, removed user confirmation from Start prerequisites |
| 4 | 4 | Corrected the occupied-cell value to `100`, addressed occupancy classification localization readiness, supported map modes, default-tree waypoint pruning. |
| 5 | 3 | Added an initial communication-loss criterion using three attempts with a two-second response limit and a reload fallback.|
| 6 | 5| Added synchronized system clocks with `use_sim_time=false` and changed the timing outcome from pose validity to a timestamp-check pass.|

I found five gaps worth resolving before implementation:

1. **[P2] Require active lifecycle states for readiness.** ~~At [etch-spec.md:395](/home/generadium/Projects/School/ros-etch/etch-spec.md:395), lifecycle checks are optional, while the checklist requires only action-server availability. Nav2 can advertise its action server while inactive and reject incoming goals. Require an `ACTIVE` BT Navigator state before enabling Start. [Humble server implementation](https://github.com/ros-navigation/navigation2/blob/humble/nav2_util/include/nav2_util/simple_action_server.hpp).~~

2. **[P2] Enforce the trinary-map restriction.** Discovery at [etch-spec.md:134](/home/generadium/Projects/School/ros-etch/etch-spec.md:134) checks YAML/PGM files, but route validation assumes only `-1`, `0`, and `100`. A loadable map can specify `scale` or `raw`, producing intermediate occupancy values whose treatment is undefined. Explicitly reject unsupported modes during discovery or define their classification. [Humble map loader](https://api.nav2.org/nav2-humble/html/map__io_8cpp_source.html).

3. **[P2] Specify a shared time basis for localization checks.** At [etch-spec.md:400](/home/generadium/Projects/School/ros-etch/etch-spec.md:400), AMCL timestamps are compared with the initial-pose submission. RViz stamps that submission using its workstation clock; AMCL stamps its output using the laser-scan timestamp. Without synchronized clocks, this can incorrectly block readiness. Add clock synchronization and acceptable skew to deployment prerequisites. [RViz implementation](https://github.com/ros2/rviz/blob/humble/rviz_default_plugins/src/rviz_default_plugins/tools/pose_estimate/initial_pose_tool.cpp), [AMCL implementation](https://api.nav2.org/nav2-humble/html/amcl__node_8cpp_source.html).

4. **[P2] Define what constitutes valid localization.** [etch-spec.md:409](/home/generadium/Projects/School/ros-etch/etch-spec.md:409) says covariance informs readiness, but provides no acceptance rule. The checklist’s “valid AMCL pose” is also undefined. Specify whether readiness means acknowledgment of the manual estimate or an acceptable localization estimate, then define the corresponding validity, freshness, and covariance checks.

5. **[P2] Define behavior when RViz closes or RosEtch reloads during execution.** [etch-spec.md:391](/home/generadium/Projects/School/ros-etch/etch-spec.md:391) requires reloads for map changes, but does not address pending or unresolved goals. Remote navigation persists independently, while goal tracking resides in the workstation process. Specify orderly shutdown behavior and how unresolved execution is handled across reloads.

Second Edition
--------------

Prompting Codex (ChatGPT 6.1 Sol X-High Thinking) with "Please review the etch-spec.md specification document." produced:

| Round | Findings | Main changes made |
|-------|----------|-------------------|
| 1 |  5  |  | Recovery goals more broad, AMCL confirmation, execution of Nav2 post-workstation failure |
| 2 |  4  |  | Stop handling modified, clock skew for map verification, cancellation rejection scope |
| 3 |  4  |  | Cleanup failure protocol expansion, missing goal recovery scope, AMCL delay definition |

Final review, strike through indicates findings deemed not relevant.

I found four substantive issues in etch-spec.md:

1. [P1] Recovery cannot handle a missing goal acknowledgment.
   Lines 755–774 put execution into Execution unknown when acceptance times out, but recovery requires a retained goal handle. If acknowledgment never arrives, recovery cannot start—and its 30-second timeout cannot provide the promised guidance. A result request also returns a result, not a goal handle. Define separate outcomes for missing acknowledgment, result timeout, and an unknown goal UUID, including when cleanup or a robot reboot is required.
2. [P1] Delayed AMCL output can falsely confirm a new initial pose.
   Lines 685–689 accept an AMCL message received after the workstation observes /initialpose, even when its scan predates that submission. An already queued estimate can therefore confirm the previous localization. This matters because the saved robot configuration initializes AMCL automatically, and Humble AMCL stamps estimates with scan time. Define stronger evidence that the new initialization took effect, or require explicit operator confirmation. Also specify when AMCL restart or deactivation invalidates the latched confirmation.
3. [P2] A failed cleanup permanently prevents another attempt.
   Lines 286–290 require every subsequent cleanup call to return the first recorded outcome. If startup cleanup fails during a temporary SSH interruption, normal shutdown cannot retry after connectivity returns; detached navigation processes can remain running. Coalesce concurrent cleanup requests and retain confirmed success, but allow a later attempt after failure.
4. [P2] Nondefault ROS configuration has no complete RViz contract.
   ~~The deployment JSON supports configurable topics and frames, but the supplied RViz displays and initial-pose tool use the defaults described at lines 438–470. Changing the client configuration alone can leave the map invisible or send initial poses to a topic the client never observes. The README explains manual RViz edits; make that a normative deployment requirement in the spec, or require automatic propagation. Include acceptance with nondefault names.~~

The deployment acceptance criteria also need measurable pass conditions: “a route has successfully been completed” does not establish how closely the robot followed the drawing, especially given the acknowledged waypoint pruning. Define representative routes, permitted deviation, heading error, and cancellation latency.

No files changed.

### Implementation review

| Round | Findings | Main changes made |
|-------|----------|-------------------|
| 1 |  3  | Shutdown does not permit new goals, cleanup confirmation scope clarification, CMake target expansion |         
| 2 |  1  | Empty map diagnostics |

Prompting Codex (GPT 6.1-Sol X-High) with "Review the current implementation of RosEtch." produced:
Found one low-priority issue:

- [P3] Empty-map diagnostics are hidden — runtime.cpp:64. When discovery returns no supported maps, the connection records “No supported saved maps found,” but the panel displays “Select a saved map” beside an empty selector. Confirmed with a runtime reproducer. Preserve the connection status until map selection begins.

The isolated build and all six test suites passed, covering 70 tests and downstream compilation. No high-priority implementation defects found.

Graphical checks intermittently crashed inside X11/Mesa, including with RosEtch removed. Live MentorPi behavior remains unverified. Repository files were unchanged.

#### Confirmation

Prompting Codex (GPT 6.1-Sol X-High) with "Does the current implementation fully implement the etch-spec.md specification?" produced:

I found no remaining known unimplemented software requirement in the revised etch-spec.md. The earlier cleanup and deadline gaps are 
addressed.

The build, all five automated test suites, and RViz smoke checks passed.

Full end-to-end compliance remains unverified. Section 3.4 still requires live MentorPi checks for localization accuracy, waypoint 
following, obstacle avoidance, completion, cancellation, cleanup, and preservation of factory bringup.


