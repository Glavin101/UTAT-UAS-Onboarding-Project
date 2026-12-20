# UTAT UAS Onboarding Project

A ROS 2 (Jazzy) Python package for flying a PX4 multirotor in offboard mode.
It is the UTAT UAS onboarding project: a small node that talks to PX4 over the
uXRCE-DDS bridge, commands offboard flight, and flies patterns. It is a learning
exercise, not production flight software.

## What it does

`uas_onboarding/mission_node.py` is a state machine that:

| Capability | How it is done |
|---|---|
| Take off | Streams offboard heartbeats, switches to OFFBOARD, arms, climbs to `takeoff_height` |
| Fly to a local coordinate | Position setpoint in PX4 local NED frame (`l <north> <east> <height>`) |
| Fly to a global coordinate | Converts lat/lon to local NED with the same map projection PX4 uses (`g <lat> <lon> <height>`) |
| Land | Sends `VEHICLE_CMD_NAV_LAND`, then waits for landed and disarmed |
| Preprogrammed square | Fixed corners in `PREPROGRAMMED_SQUARE_NE` (`patterns.py`) |
| Runtime square | Built from the current position, with side length as an option |
| Star or circle | Centred on the current position, with radius as an option |
| Interactive mode | Takes off, hovers, and waits for commands from the terminal or the `/uas_onboarding/command` topic |

Modes (ROS parameter `mode`):
- `interactive` (default): takes off, hovers, and waits for commands from the
  terminal menu or the `/uas_onboarding/command` topic.
- `demo`: takes off, flies the demo actions in order (preprogrammed square, local
  goto, runtime square, star, global waypoints), then lands. Circle is only
  available interactively.

## How it works

The node runs a 10 Hz timer. Text commands go into an actions queue; when the
current target is reached, the next action turns into NED waypoints and the node
flies them one by one. Phases: `WAIT_FOR_VEHICLE -> ARMING -> TAKEOFF ->
MISSION -> LANDING -> DONE`.

It publishes to `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint`
and `/fmu/in/vehicle_command`, and subscribes to
`/fmu/out/vehicle_local_position`, `/fmu/out/vehicle_status` and
`/fmu/out/vehicle_land_detected`. The node looks up versioned topic names at
startup (see Notes).

## Layout

The repository root is the ROS 2 package (`package.xml`, `setup.py`, etc. live at
the top level). The `uas_onboarding/` folder is the importable Python package.

```
uas_onboarding/                    Python package
  mission_node.py                  node: state machine, PX4 I/O, menu
  patterns.py                      square, star and circle waypoint generators
  geo.py                           global and local NED projection
config/mission.yaml                example parameters
test/test_geo_patterns.py          unit tests for geo and patterns
package.xml                        ROS 2 package manifest
setup.py, setup.cfg                ament_python build config
resource/uas_onboarding            ament resource index marker
```

## Requirements

- ROS 2 Jazzy
- PX4 1.17 with `px4_msgs` built from the same version
- Micro XRCE-DDS Agent (PX4 <-> ROS 2 bridge)
- A PX4 SITL simulator or a real drone

## Build

Place this package in `~/uas_ws/src/` next to `px4_msgs`. `px4_msgs` must match your
PX4 version (1.17), or the message fields will not line up.

```bash
cd ~/uas_ws
colcon build --packages-select px4_msgs uas_onboarding
source install/setup.bash
```

## Run

Three terminals:

```bash
# 1. agent (PX4 <-> ROS 2 bridge)
MicroXRCEAgent udp4 -p 8888

# 2. sim (headless)
cd ~/PX4-Autopilot && HEADLESS=1 make px4_sitl gz_x500

# 3. this node
source ~/uas_ws/install/setup.bash
ros2 run uas_onboarding mission                          # interactive
ros2 run uas_onboarding mission --ros-args -p mode:=demo # demo sequence, then land
```

### Interactive commands

Type these at the `pattern>` prompt. Commands queue up and run in order.

```
1 | square             preprogrammed square
2 | runtime [side]     square from the current position, e.g. "2 8"
3 | star [radius]      e.g. "star 3"
4 | circle [radius]
5 | global             fly the global_waypoints list
d | demo               demo actions, then land
l <n> <e> <height>     local goto, e.g. "l 10 -5 6"
g <lat> <lon> <height> global goto, e.g. "g 47.397832 8.545594 6"
land | q               land and exit
h | help               show this menu
```

`ros2 launch` gives the node no keyboard input, so the same commands also work over a
topic:

```bash
ros2 topic pub --once /uas_onboarding/command std_msgs/String "{data: 'star 3'}"
```

## Parameters

`mode` (interactive|demo), `takeoff_height` (5 m), `acceptance_radius` (0.4 m),
`square_side` (5 m), `shape_radius` (4 m), `max_global_distance` (300 m: refuses
global targets farther than this from the current position), `global_waypoints`
(flat list of lat, lon, height triples; the default is about a 10 m square next to
PX4 SITL's default home in Zurich, so change it if your world's home is elsewhere),
`topic_discovery_timeout` (5 s: how long to wait for PX4 topics at startup).

## Notes

* **Topic names.** PX4 1.16+ adds version suffixes to some topics (e.g.
  `/fmu/out/vehicle_status_v1`). The node looks up the versioned names at startup,
  prints them, and falls back to the unversioned names if it cannot see them. If
  it warns that it cannot see the topics, start the agent and sim first.
* **Frames.** PX4 local frame is NED: z is down, so 5 m up is z = -5. Heights you
  type are positive up.
* **Safety.** If you switch modes in QGC or PX4 enters a failsafe mid-flight, the
  node stops commanding after about 1 s and exits; PX4 stays in control. Ctrl-C
  stops the node; if the drone is still flying, take over in QGroundControl.

## Limits

- Single vehicle only: `target_system` and `target_component` are hard-coded to 1.
- Position setpoints only (`OffboardControlMode.position` is the only mode enabled).
- Global targets need PX4 to publish a global origin (`xy_global` and `z_global`);
  otherwise they are refused.
- Global targets farther than `max_global_distance` from the current position are
  refused.
- Arming gives up after about 15 s; landing exits after about 90 s.
- Interactive terminal input needs a TTY; under `ros2 launch` use the command topic.
- The tests cover only `geo.py` and `patterns.py`; the node itself is not tested.

## Tests

```bash
cd ~/uas_ws/src/uas_onboarding
python3 -m pytest test/
```

The tests need pytest (`python3-pytest` on Ubuntu) and no ROS.
