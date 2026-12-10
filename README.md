# UTAT-UAS-Onboarding-Project

A ROS 2 (Jazzy) **Python package that flies a PX4 multirotor autonomously in
simulation** using offboard control.

This is the UTAT UAS **onboarding project**: a small, self-contained ROS 2 node that
demonstrates the core skills the team uses every day, talking to PX4 over the
uXRCE-DDS bridge, commanding offboard flight, and flying precise patterns. It is a
learning exercise, not production flight software.

## What it does

The node (`uas_onboarding/mission_node.py`) is a finite state machine that:

| Capability | How it's done |
|---|---|
| Take off | Streams offboard heartbeats, switches to OFFBOARD, arms, climbs to `takeoff_height` |
| Fly to a **local** coordinate | Position setpoints in PX4's local NED frame (`l <north> <east> <height>`) |
| Fly to a **global** coordinate | lat/lon converted to local NED with PX4's own map projection (`g <lat> <lon> <height>`) |
| Land | `VEHICLE_CMD_NAV_LAND`, then waits for landed and disarmed |
| Preprogrammed square | `PREPROGRAMMED_SQUARE_NE` in `patterns.py` |
| Runtime-generated square | Built from wherever the drone is when you ask, with side length as an option |
| Shape of choice | Five-point star (plus a circle) |
| Bonus | Interactive mode: takes off, hovers and waits for you to pick a pattern |

It runs in two modes (ROS parameter `mode`):
- **interactive** (default): takes off, hovers, and waits for you to pick a pattern from the terminal menu or a topic. *This is the bonus requirement.*
- **demo**: takes off, flies every pattern in turn, then lands.

## How it works

```
Your terminal / topic command
        |  text command
        v
handle_text_command()  -->  actions queue  -->  _start_action()
                                                     | generates NED waypoints
                                                     v
   Phase state machine:  WAIT_FOR_VEHICLE -> ARMING -> TAKEOFF -> MISSION -> LANDING -> DONE
                                                     |  10 Hz timer (_tick)
                                                     v
        publishers:  /fmu/in/offboard_control_mode  (heartbeat)
                      /fmu/in/trajectory_setpoint    (where to go)
                      /fmu/in/vehicle_command        (arm / land / mode)
                                                     v
        subscribers:  /fmu/out/vehicle_local_position, vehicle_status, vehicle_land_detected
                      (it commands the drone AND watches the real state)
```

Key design points:

- **State machine, not a script**: each phase is a small handler, so the node is
  easy to reason about and extend.
- **Command *and* observe**: it never assumes; it checks PX4's reported state
  before acting (armed? in offboard? preflight passed? landed?).
- **Safety first**: waits for preflight checks, stops if the pilot takes over or a
  failsafe drops it out of offboard, refuses GPS targets beyond `max_global_distance`,
  and uses timeouts/watchdogs so it never hangs.
- **Configurable, not hard-coded**: all behavior is ROS parameters; PX4 topic names
  are resolved at runtime (PX4 1.16+ adds `_v1` version suffixes that change between
  releases).

## Layout

The repository root is the ROS 2 package (`package.xml`, `setup.py`, etc. live at
the top level). The `uas_onboarding/` folder is the importable Python package.

```
uas_onboarding/                    the Python package
  mission_node.py                  node: state machine, PX4 I/O, menu
  patterns.py                      square / star / circle waypoint generators
  geo.py                           lat/lon <-> local NED (PX4's map projection)
config/mission.yaml                example parameters
test/test_geo_patterns.py          unit tests (no ROS needed)
package.xml                        ROS 2 package manifest
setup.py / setup.cfg               ament_python build config
resource/                          ament resource index marker
```

## Requirements

- ROS 2 **Jazzy**
- PX4 **1.17** with `px4_msgs` built from the same version
- The **Micro XRCE-DDS Agent** bridge (PX4 <-> ROS 2)
- A PX4 SITL simulator (Gazebo), or a real drone

## Build

Place this package in `~/uas_ws/src/` next to `px4_msgs`. `px4_msgs` must match your
PX4 version (1.17), or the message fields won't line up.

```bash
cd ~/uas_ws
colcon build --packages-select px4_msgs uas_onboarding   # px4_msgs only needed the first time
source install/setup.bash
```

## Run

Three terminals:

```bash
# 1. agent (PX4 <-> ROS 2 bridge)
MicroXRCEAgent udp4 -p 8888

# 2. sim (headless, as in your setup)
cd ~/PX4-Autopilot && HEADLESS=1 make px4_sitl gz_x500

# 3. this node
source ~/uas_ws/install/setup.bash
ros2 run uas_onboarding mission                          # interactive (bonus)
ros2 run uas_onboarding mission --ros-args -p mode:=demo # whole demo, then land
```

Watch it in QGroundControl as usual.

### Interactive commands

Type these at the `pattern>` prompt. Commands queue up and run in order.

```
1 | square             preprogrammed square
2 | runtime [side]     square from the current position, e.g. "2 8"
3 | star [radius]      e.g. "star 3"
4 | circle [radius]
5 | global             fly the global_waypoints list
d | demo               everything in order, then land
l <n> <e> <height>     local goto, e.g. "l 10 -5 6"
g <lat> <lon> <height> global goto, e.g. "g 47.397832 8.545594 6"
land | q               land and exit
```

`ros2 launch` gives the node no keyboard input, so the same commands also work over a
topic:

```bash
ros2 topic pub --once /uas_onboarding/command std_msgs/String "{data: 'star 3'}"
```

## Parameters

`mode` (interactive|demo), `takeoff_height` (5 m), `acceptance_radius` (0.4 m),
`square_side` (5 m), `shape_radius` (4 m), `max_global_distance` (300 m: refuses GPS
targets farther than this), `global_waypoints` (flat list of lat, lon, height triples;
the default is a ~10 m square next to PX4 SITL's default home in Zurich, so change it
if your world's home is elsewhere).

## Notes

* **Topic names.** PX4 1.16+ adds version suffixes to some topics (e.g.
  `/fmu/out/vehicle_status_v1`). The node finds the real names at startup and prints
  them, so nothing is hard-coded. If it warns that it can't see the topics, start the
  agent and sim first.
* **Frames.** PX4 local frame is NED: z is *down*, so 5 m up is z = -5. Heights you
  type are positive up.
* **Safety.** If you switch modes in QGC, or PX4 hits a failsafe mid-flight, the node
  stops sending commands and hands control back to PX4 rather than fighting it.
* **Tests:** `cd ~/uas_ws/src/uas_onboarding && python3 -m pytest test/`
