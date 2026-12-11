# mission_planner

This package provides an explicitly triggered PX4 waypoint baseline for SITL validation. It does not perform target detection, target localization, automatic landing, or autonomous takeoff on node startup.

The relative-waypoint calculation in `include/mission_planner/relative_waypoints.h`
is an offline, tested building block only: **the mission node does not use it**.
Offsets are relative to one captured origin in fixed local axes, not body or
yaw-rotated axes. It does not provide mission execution, obstacle avoidance, or
flight-safety checks.

## Autonomous mission design constraints

The pinned Fast-Drone-250 `ff3d5ab` controller and this package are alternatives,
not components to run simultaneously. The pinned `px4ctrl` accepts TAKEOFF in
`MANUAL_CTRL`, but not in `AUTO_HOVER`; switching to hover before sending the
takeoff message does not satisfy the requested one-trigger workflow. Its
`AUTO_TAKEOFF` branch does not check RC or odometry on every iteration, and its
RC-centering check evaluates channel 0 four times. Do not rely on these
behaviors as a takeover interlock.

The intended direct-waypoint implementation should use a separate, opt-in
controller, with no EGO or `px4ctrl` setpoint publisher. It must stream a safe
hold setpoint before the operator can select OFFBOARD, wait for a separate
one-shot start signal, and refuse to restart a flight automatically after a
process restart or a manual mode exit. Its frame is the MAVROS local frame;
waypoint offsets are relative to the captured takeoff position, not body axes.
Landing at the final waypoint must be confirmed using actual PX4 state rather
than assuming a mode request succeeded.

`include/mission_planner/waypoint_mission.h` is a test-only, ROS-independent
state machine. `waypoint_sim_node` connects it to MAVROS for simulation only;
it requires both `enable_simulation:=true` and `/use_sim_time:=true`, and
limits the position-setpoint slew rate. Those flags are **not** a physical
isolation mechanism: never connect this prototype to a real flight controller.
The tests use mocked MAVROS services and feedback, not PX4 flight dynamics.

This design is **not implemented** by the existing `mission_manager_node`. In
particular, that node requests OFFBOARD itself, has no automatic landing, and
uses different abort behavior. Before any hardware use, verify the RC mapping,
takeover, estimator validity and the exact vehicle's PX4 offboard-loss and
landing behavior. PX4 v1.13 uses `COM_OF_LOSS_T`, `COM_OBL_ACT` and
`COM_OBL_RC_ACT`; their configured values, not the mere availability of the
parameters, determine the actual response. These requirements are not
validated by the offline waypoint tests.

The simulation node waits for fresh MAVROS state, pose, estimator status, RC,
battery and extended state plus `vins_mavros_bridge/valid`. The simulation RC
check assumes the first four channels are centered at 1500; this is not a
validated hardware mapping or failsafe. Pose, RC and bridge have a 0.5 s
receive timeout; slower state, estimator, battery and extended-state messages
use a configurable 3 s timeout. These values are simulation defaults, not
validated real-flight safety limits. The node streams a ground hold before
an external simulated operator changes the flight mode to OFFBOARD; it does not
request OFFBOARD. A single `rosservice call /waypoint_sim/start` requests
arming and executes the configured route. It requests `AUTO.LAND` at the final
waypoint and waits for both landed and disarmed feedback. On timeout it holds
briefly, then stops the stream; on lost inputs or manual mode exit it stops
immediately. The actual PX4 response depends on its failsafe parameters.
All setpoint publishers, including px4ctrl, EGO trackers and the older
mission node, must be stopped before launching this node.

```bash
# In an isolated ROS 1 simulation only; /use_sim_time must already be true.
roslaunch mission_planner waypoint_sim.launch enable_simulation:=true
rosservice call /waypoint_sim/start
```

The launch has no built-in simulator, simulated RC or bridge. Never run this
against a hardware MAVROS connection. A real PX4 SITL flight and failure tests
were run against PX4 v1.13.2 in an isolated ROS Noetic/Gazebo container. They
covered prestreaming, an external OFFBOARD request, one start request, arming,
two relative waypoints, `AUTO.LAND`, landed/disarmed completion, simulated RC
message loss, and an external `AUTO.LAND` mode exit. The test injected a
constant `vins_mavros_bridge/valid` value and centered RC messages; it did not
test VIO, a real receiver, a manual RC switch, PX4's configured hardware
failsafes, or any physical vehicle.

The SITL probe had to set `COM_RC_IN_MODE=4`, `COM_RCL_EXCEPT=4`, and
`NAV_RCL_ACT=0` so a simulated vehicle without a receiver would stay
controllable. Those values are test-environment overrides only and must never
be copied to an aircraft.

## Inputs and outputs

- Subscribes to `/mavros/state` (`mavros_msgs/State`).
- Subscribes to `/mavros/local_position/pose` (`geometry_msgs/PoseStamped`).
- Publishes the only mission position setpoint stream to `/mavros/setpoint_position/local`.
- Publishes a latched state string on `/mission/state`.
- Exposes `/mission/start` and `/mission/return` as `std_srvs/Trigger` services.

The mission start service captures the current local pose, pre-streams the takeoff setpoint, requests `OFFBOARD`, then arms after PX4 reports the requested mode. It climbs to the configured relative altitude, flies along local +X until the configured horizontal displacement is reached, and holds at the search waypoint. Call `/mission/return` to return horizontally to the captured takeoff position at the same altitude. Landing remains manual.

## SITL-only initial validation

Build this package in a ROS Noetic workspace with MAVROS dependencies available, then launch PX4 SITL and MAVROS with a valid local-position estimate before starting the mission node:

```bash
roslaunch mission_planner waypoint_mission.launch
rostopic echo /mavros/state
rostopic echo /mavros/local_position/pose
rostopic info /mavros/setpoint_position/local
rosservice call /mission/start
rostopic echo /mission/state
rosservice call /mission/return
```

The default search displacement is 11 m, with a 1.5 m takeoff rise. Both are private launch parameters and should first be exercised in SITL.

## Safety limits

- The node does not start, arm, or request a flight mode until `/mission/start` is explicitly called.
- Stale local pose or FCU disconnect moves the mission to `ABORTED` and requests the configured fallback mode (`POSCTL` by default), while continuing to stream the last setpoint until PX4 reports the fallback mode. Verify the fallback and RC takeover behavior for the exact PX4 build and estimator setup.
- If the local estimate is lost, the vehicle may not be able to safely hold or return. Maintain a tested RC takeover path and do not use this node on hardware until the SITL failure cases and vehicle-specific failsafes are validated.
- This baseline has no target detector, relative target pose, obstacle avoidance, geofence, battery handling, or automatic landing. Do not connect a vision controller as a second publisher to the same setpoint topic.
- The mission coordinate axes are those of MAVROS local position. Confirm the local frame orientation and +X direction in SITL before interpreting the displacement as a physical search direction.