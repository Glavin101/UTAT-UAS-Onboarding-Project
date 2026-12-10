#!/usr/bin/env python3
"""UTAT UAS onboarding project: autonomous offboard control of a PX4 multirotor.

The node can
  * take off,
  * fly to a location in local (NED) coordinates,
  * fly to a location in global (lat/lon/alt) coordinates,
  * land,
and on top of that flies a preprogrammed square, a square generated at
runtime, a star and a circle.

Two modes (ROS parameter `mode`):
  interactive (default)  take off, hover, and wait for you to pick a pattern
                         from the terminal menu or the ~/command topic (bonus)
  demo                   take off, fly every pattern in turn, then land

Run:
  ros2 run uas_onboarding mission                      # interactive
  ros2 run uas_onboarding mission --ros-args -p mode:=demo

Frames: PX4 local frame is NED (x = north, y = east, z = down), so a height of
5 m above the origin is z = -5. All internal waypoints are NED tuples.
"""

import math
import re
import sys
import threading
import time
from collections import deque
from enum import Enum

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)

from . import patterns
from .geo import LocalProjection

NAN = float('nan')
TIMER_PERIOD_S = 0.1  # 10 Hz; PX4 needs offboard heartbeats faster than 2 Hz

MENU = """
================ UAS onboarding: pick a pattern ================
  1 | square            preprogrammed square (hard-coded local coords)
  2 | runtime [side]    square generated now from the current position
  3 | star [radius]     five-point star around the current position
  4 | circle [radius]   circle around the current position
  5 | global            fly the global (lat/lon) waypoint list
  d | demo              run everything in order, then land
  l <north> <east> <height>    go to a local position (metres, height up)
  g <lat> <lon> <height>       go to a global position (height above home)
  land | q          land and exit          h | help   show this menu
=================================================================
"""


class Phase(Enum):
    WAIT_FOR_VEHICLE = 'waiting for vehicle'
    ARMING = 'arming'
    TAKEOFF = 'taking off'
    MISSION = 'mission'
    LANDING = 'landing'
    DONE = 'done'


class MissionNode(Node):

    def __init__(self):
        super().__init__('uas_onboarding_mission')

        # ---------------- parameters ----------------
        self.declare_parameter('mode', 'interactive')          # interactive | demo
        self.declare_parameter('takeoff_height', 5.0)          # m above home
        self.declare_parameter('acceptance_radius', 0.4)       # m, waypoint reached
        self.declare_parameter('square_side', 5.0)             # m, runtime square
        self.declare_parameter('shape_radius', 4.0)            # m, star / circle
        self.declare_parameter('max_global_distance', 300.0)   # m, safety limit
        # Flat list: [lat, lon, height_above_home, lat, lon, height, ...]
        # Default: a ~10 m square next to PX4 SITL's default home in Zurich.
        self.declare_parameter('global_waypoints', [
            47.397832, 8.545594, 6.0,
            47.397832, 8.545727, 6.0,
            47.397742, 8.545727, 6.0,
            47.397742, 8.545594, 6.0,
        ])
        self.declare_parameter('topic_discovery_timeout', 5.0)  # s

        self.mode = self.get_parameter('mode').value
        self.takeoff_height = float(self.get_parameter('takeoff_height').value)
        self.acceptance_radius = float(self.get_parameter('acceptance_radius').value)
        self.square_side = float(self.get_parameter('square_side').value)
        self.shape_radius = float(self.get_parameter('shape_radius').value)
        self.max_global_distance = float(self.get_parameter('max_global_distance').value)
        self.global_waypoints = self._parse_global_list(
            self.get_parameter('global_waypoints').value)

        if self.mode not in ('interactive', 'demo'):
            raise ValueError(f"mode must be 'interactive' or 'demo', got {self.mode!r}")

        # ---------------- PX4 topics ----------------
        # PX4 1.16+ appends a version suffix to some topic names
        # (e.g. /fmu/out/vehicle_status_v1), and the suffix changes between
        # releases, so look the real names up instead of hard-coding them.
        topics = self._resolve_px4_topics(
            float(self.get_parameter('topic_discovery_timeout').value))

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, topics['offboard_control_mode'], qos)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, topics['trajectory_setpoint'], qos)
        self.command_pub = self.create_publisher(
            VehicleCommand, topics['vehicle_command'], qos)

        self.create_subscription(
            VehicleLocalPosition, topics['vehicle_local_position'], self._on_local_position, qos)
        self.create_subscription(
            VehicleStatus, topics['vehicle_status'], self._on_status, qos)
        self.create_subscription(
            VehicleLandDetected, topics['vehicle_land_detected'], self._on_land_detected, qos)

        # Text commands over ROS too, so the menu also works under `ros2 launch`
        # (which has no terminal input):
        #   ros2 topic pub --once /uas_onboarding/command std_msgs/String "{data: 'star 3'}"
        self.create_subscription(String, '/uas_onboarding/command', self._on_command_msg, 10)

        # ---------------- vehicle state ----------------
        self.local_pos = None        # latest VehicleLocalPosition
        self.status = None           # latest VehicleStatus
        self.landed = True
        self.projection = None       # LocalProjection, set once PX4 has a global origin

        # ---------------- mission state ----------------
        self.phase = Phase.WAIT_FOR_VEHICLE
        self.phase_ticks = 0         # ticks spent in the current phase
        self.home_ne = (0.0, 0.0)    # where we took off, local NED
        self.hold_yaw = 0.0          # heading kept for the whole flight
        self.target = None           # current setpoint (n, e, d)
        self.target_label = ''
        self.target_hits = 0         # consecutive ticks within acceptance radius
        self.waypoints = deque()     # (n, e, d, label) still to fly
        self.actions = deque()       # high-level actions, e.g. ('pattern', 'star', None)
        self.actions_lock = threading.Lock()
        self.not_offboard_ticks = 0
        self.done = False

        self.timer = self.create_timer(TIMER_PERIOD_S, self._tick)

        if self.mode == 'demo':
            self._queue_demo()
            self.get_logger().info('Demo mode: will fly every pattern, then land.')
        else:
            self.get_logger().info('Interactive mode: will take off, then wait for a command.')

    # ================================================================
    # Topic discovery
    # ================================================================
    def _resolve_px4_topics(self, timeout_s):
        bases = {
            'offboard_control_mode': '/fmu/in/offboard_control_mode',
            'trajectory_setpoint': '/fmu/in/trajectory_setpoint',
            'vehicle_command': '/fmu/in/vehicle_command',
            'vehicle_local_position': '/fmu/out/vehicle_local_position',
            'vehicle_status': '/fmu/out/vehicle_status',
            'vehicle_land_detected': '/fmu/out/vehicle_land_detected',
        }
        deadline = time.monotonic() + timeout_s
        while True:
            names = {n for n, _ in self.get_topic_names_and_types()}
            found = {k: _match_topic(base, names) for k, base in bases.items()}
            if all(found.values()) or time.monotonic() > deadline:
                break
            time.sleep(0.2)

        resolved = {}
        missing = []
        for key, base in bases.items():
            resolved[key] = found[key] or base
            if not found[key]:
                missing.append(base)
            self.get_logger().info(f'{key:24s} -> {resolved[key]}')
        if missing:
            self.get_logger().warn(
                'Could not see these PX4 topics yet: ' + ', '.join(missing) +
                '. Is the PX4 sim running and is MicroXRCEAgent udp4 -p 8888 up? '
                'Using the unversioned names.')
        return resolved

    # ================================================================
    # Subscriptions
    # ================================================================
    def _on_local_position(self, msg):
        self.local_pos = msg
        if self.projection is None and msg.xy_global and msg.z_global:
            self.projection = LocalProjection(msg.ref_lat, msg.ref_lon, msg.ref_alt)
            self.get_logger().info(
                f'Global origin: lat {msg.ref_lat:.7f}, lon {msg.ref_lon:.7f}, '
                f'alt {msg.ref_alt:.1f} m AMSL')

    def _on_status(self, msg):
        self.status = msg

    def _on_land_detected(self, msg):
        self.landed = bool(msg.landed)

    def _on_command_msg(self, msg):
        self.handle_text_command(msg.data)

    # ================================================================
    # Helpers: vehicle state
    # ================================================================
    def _position(self):
        p = self.local_pos
        return p.x, p.y, p.z

    def _is_armed(self):
        return (self.status is not None and
                self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED)

    def _is_offboard(self):
        return (self.status is not None and
                self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def _local_position_ok(self):
        p = self.local_pos
        return p is not None and p.xy_valid and p.z_valid

    # ================================================================
    # Helpers: publishing
    # ================================================================
    def _now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _publish_offboard_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = self._now_us()
        self.offboard_mode_pub.publish(msg)

    def _publish_setpoint(self, n, e, d):
        msg = TrajectorySetpoint()
        msg.position = [float(n), float(e), float(d)]
        msg.velocity = [NAN, NAN, NAN]        # position control only
        msg.acceleration = [NAN, NAN, NAN]
        msg.jerk = [NAN, NAN, NAN]
        msg.yaw = float(self.hold_yaw)
        msg.yawspeed = NAN
        msg.timestamp = self._now_us()
        self.setpoint_pub.publish(msg)

    def _send_command(self, command, **params):
        msg = VehicleCommand()
        msg.command = command
        for i in range(1, 8):
            setattr(msg, f'param{i}', float(params.get(f'param{i}', 0.0)))
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self._now_us()
        self.command_pub.publish(msg)

    def _engage_offboard_and_arm(self):
        # param1 = 1: custom mode enabled, param2 = 6: PX4 main mode OFFBOARD
        self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)

    # ================================================================
    # Main loop (10 Hz)
    # ================================================================
    def _set_phase(self, phase):
        if phase != self.phase:
            self.get_logger().info(f'Phase: {self.phase.value} -> {phase.value}')
        self.phase = phase
        self.phase_ticks = 0

    def _tick(self):
        self.phase_ticks += 1
        handler = {
            Phase.WAIT_FOR_VEHICLE: self._tick_wait_for_vehicle,
            Phase.ARMING: self._tick_arming,
            Phase.TAKEOFF: self._tick_flying,
            Phase.MISSION: self._tick_flying,
            Phase.LANDING: self._tick_landing,
            Phase.DONE: lambda: None,
        }[self.phase]
        handler()

    def _tick_wait_for_vehicle(self):
        ready = (self._local_position_ok() and self.status is not None
                 and self.status.pre_flight_checks_pass)
        if not ready:
            if self.phase_ticks % 50 == 0:  # every 5 s
                self.get_logger().info(
                    'Waiting for PX4: local position '
                    f'{"OK" if self._local_position_ok() else "not valid"}, '
                    f'preflight checks '
                    f'{"pass" if self.status and self.status.pre_flight_checks_pass else "not passed"}')
            return
        n, e, d = self._position()
        self.home_ne = (n, e)
        self.hold_yaw = self.local_pos.heading if math.isfinite(self.local_pos.heading) else 0.0
        self.target = (n, e, d)  # hold where we are on the ground while arming
        self._set_phase(Phase.ARMING)

    def _tick_arming(self):
        # PX4 refuses to enter offboard unless it is already receiving setpoints,
        # so stream for 1 s first, then ask for offboard + arm (retrying every 1 s).
        self._publish_offboard_heartbeat()
        self._publish_setpoint(*self.target)

        if self._is_offboard() and self._is_armed():
            n, e = self.home_ne
            self._set_target((n, e, -self.takeoff_height), 'takeoff')
            self.get_logger().info(f'Armed in offboard. Taking off to {self.takeoff_height:.1f} m')
            self._set_phase(Phase.TAKEOFF)
            return

        if self.phase_ticks >= 10 and self.phase_ticks % 10 == 0:
            self._engage_offboard_and_arm()
        if self.phase_ticks > 150:
            self.get_logger().error(
                'Could not arm / enter offboard within 15 s. Check QGroundControl for the '
                'reason (e.g. a failed preflight check). Giving up.')
            self._finish()

    def _tick_flying(self):
        self._publish_offboard_heartbeat()

        # Safety: if someone switches mode in QGC or PX4 triggers a failsafe,
        # stop commanding instead of fighting it.
        if not self._is_offboard():
            self.not_offboard_ticks += 1
            if self.not_offboard_ticks > 10:
                self.get_logger().error(
                    'Vehicle left offboard mode (pilot takeover or failsafe). '
                    'Stopping the mission; PX4 is in control.')
                self._finish()
                return
        else:
            self.not_offboard_ticks = 0

        self._publish_setpoint(*self.target)

        if not self._target_reached():
            return

        # Current target reached -> next waypoint, next action, or hover.
        if self.waypoints:
            n, e, d, label = self.waypoints.popleft()
            self._set_target((n, e, d), label)
            return

        if self.phase == Phase.TAKEOFF:
            self.get_logger().info('Takeoff complete.')
            self._set_phase(Phase.MISSION)
            if self.mode == 'interactive':
                self._start_input_thread()
            return

        action = self._next_action()
        if action is not None:
            self._start_action(action)

    def _tick_landing(self):
        if self.landed and not self._is_armed():
            self.get_logger().info('Landed and disarmed. Mission complete.')
            self._finish()
        elif self.phase_ticks % 50 == 0:
            self.get_logger().info('Landing...')
        if self.phase_ticks > 900:  # 90 s
            self.get_logger().warn('Landing is taking unusually long; exiting anyway.')
            self._finish()

    def _finish(self):
        self._set_phase(Phase.DONE)
        self.done = True

    # ================================================================
    # Waypoint following
    # ================================================================
    def _set_target(self, ned, label):
        self.target = tuple(float(v) for v in ned)
        self.target_label = label
        self.target_hits = 0
        n, e, d = self.target
        self.get_logger().info(f'-> {label}: N {n:6.2f}  E {e:6.2f}  height {-d:5.2f} m')

    def _target_reached(self):
        if self.target is None or self.local_pos is None:
            return False
        n, e, d = self._position()
        tn, te, td = self.target
        dist = math.sqrt((n - tn) ** 2 + (e - te) ** 2 + (d - td) ** 2)
        if dist < self.acceptance_radius:
            self.target_hits += 1
        else:
            self.target_hits = 0
        return self.target_hits >= 3  # inside the radius for 0.3 s

    def _queue_waypoints(self, wps, name):
        for i, (n, e, d) in enumerate(wps, 1):
            self.waypoints.append((n, e, d, f'{name} {i}/{len(wps)}'))

    # ================================================================
    # Actions (what to fly next)
    # ================================================================
    def _queue_demo(self):
        with self.actions_lock:
            self.actions.extend([
                ('pattern', 'square', None),
                # local goto somewhere new, so the runtime square is visibly
                # generated from wherever the drone happens to be
                ('local', -4.0, -3.0, -self.takeoff_height),
                ('pattern', 'runtime', None),
                ('pattern', 'star', None),
                ('pattern', 'global', None),
                ('land',),
            ])

    def _next_action(self):
        with self.actions_lock:
            return self.actions.popleft() if self.actions else None

    def _push_action(self, action):
        with self.actions_lock:
            self.actions.append(action)

    def _start_action(self, action):
        """Turn a high-level action into waypoints, using the position *now*."""
        kind = action[0]
        n, e, _ = self._position()
        hold_d = self.target[2]  # keep the current commanded height

        if kind == 'land':
            self.get_logger().info('Landing.')
            self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self._set_phase(Phase.LANDING)
            return

        if kind == 'local':
            _, tn, te, td = action
            self._queue_waypoints([(tn, te, td)], 'local goto')
            return

        if kind == 'global':
            _, lat, lon, height = action
            wp = self._global_to_local(lat, lon, height)
            if wp is not None:
                self._queue_waypoints([wp], 'global goto')
            return

        if kind == 'pattern':
            _, name, arg = action
            if name == 'square':
                wps = patterns.preprogrammed_square(self.takeoff_height)
                self.get_logger().info('Pattern: preprogrammed square')
            elif name == 'runtime':
                side = arg if arg is not None else self.square_side
                wps = patterns.square_from(n, e, hold_d, side)
                self.get_logger().info(
                    f'Pattern: runtime square, side {side:.1f} m, '
                    f'starting at N {n:.2f} E {e:.2f}')
            elif name == 'star':
                r = arg if arg is not None else self.shape_radius
                wps = patterns.star(n, e, hold_d, r)
                self.get_logger().info(f'Pattern: star, radius {r:.1f} m')
            elif name == 'circle':
                r = arg if arg is not None else self.shape_radius
                wps = patterns.circle(n, e, hold_d, r)
                self.get_logger().info(f'Pattern: circle, radius {r:.1f} m')
            elif name == 'global':
                self.get_logger().info(
                    f'Pattern: {len(self.global_waypoints)} global waypoints')
                wps = []
                for lat, lon, height in self.global_waypoints:
                    wp = self._global_to_local(lat, lon, height)
                    if wp is None:
                        return  # refuse the whole list if any point is bad
                    wps.append(wp)
            else:
                self.get_logger().warn(f'Unknown pattern {name!r}')
                return
            self._queue_waypoints(wps, name)

    def _global_to_local(self, lat, lon, height_above_home):
        if self.projection is None:
            self.get_logger().error(
                'PX4 has no global position origin yet (no GPS fix in the sim?). '
                'Cannot fly to global coordinates.')
            return None
        tn, te, _ = self.projection.to_local(lat, lon, self.projection.ref_alt)
        n, e, _ = self._position()
        dist = math.hypot(tn - n, te - e)
        if dist > self.max_global_distance:
            self.get_logger().error(
                f'Global target ({lat:.7f}, {lon:.7f}) is {dist:.0f} m away, more than '
                f'max_global_distance = {self.max_global_distance:.0f} m. Refusing.')
            return None
        self.get_logger().info(
            f'Global ({lat:.7f}, {lon:.7f}, {height_above_home:.1f} m) '
            f'= local N {tn:.2f} E {te:.2f}')
        return tn, te, -height_above_home

    @staticmethod
    def _parse_global_list(flat):
        flat = list(flat)
        if len(flat) % 3 != 0:
            raise ValueError('global_waypoints must be a flat list of lat, lon, height triples')
        return [tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)]

    # ================================================================
    # Text commands (terminal menu and /uas_onboarding/command topic)
    # ================================================================
    def handle_text_command(self, text):
        """Parse one command line. Returns False if it was not understood."""
        words = text.strip().lower().split()
        if not words:
            return True
        cmd, args = words[0], words[1:]

        def number(i, default=None):
            return float(args[i]) if len(args) > i else default

        try:
            if cmd in ('h', 'help', '?'):
                print(MENU, flush=True)
            elif cmd in ('1', 'square'):
                self._push_action(('pattern', 'square', None))
            elif cmd in ('2', 'runtime'):
                self._push_action(('pattern', 'runtime', number(0)))
            elif cmd in ('3', 'star'):
                self._push_action(('pattern', 'star', number(0)))
            elif cmd in ('4', 'circle'):
                self._push_action(('pattern', 'circle', number(0)))
            elif cmd in ('5', 'global'):
                self._push_action(('pattern', 'global', None))
            elif cmd in ('d', 'demo'):
                self._queue_demo()
            elif cmd in ('l', 'local') and len(args) == 3:
                n, e, h = (float(a) for a in args)
                self._push_action(('local', n, e, -h))
            elif cmd in ('g', 'goto') and len(args) == 3:
                lat, lon, h = (float(a) for a in args)
                self._push_action(('global', lat, lon, h))
            elif cmd in ('land', 'q', 'quit', 'exit'):
                self._push_action(('land',))
            else:
                self.get_logger().warn(f'Did not understand {text!r}. Type h for help.')
                return False
        except ValueError:
            self.get_logger().warn(f'Bad number in {text!r}. Type h for help.')
            return False
        if cmd not in ('h', 'help', '?'):
            self.get_logger().info(f'Queued: {text.strip()}')
        return True

    def _start_input_thread(self):
        print(MENU, flush=True)
        if not sys.stdin or not sys.stdin.isatty():
            self.get_logger().info(
                'No terminal input available; send commands with\n'
                '  ros2 topic pub --once /uas_onboarding/command std_msgs/String '
                '"{data: \'star\'}"')
            return
        threading.Thread(target=self._input_loop, daemon=True).start()

    def _input_loop(self):
        while not self.done:
            try:
                line = input('pattern> ')
            except (EOFError, KeyboardInterrupt):
                return
            self.handle_text_command(line)
            if line.strip().lower() in ('land', 'q', 'quit', 'exit'):
                return


def _match_topic(base, names):
    """Return `base` or its highest-versioned form (`base_vN`) if present in `names`."""
    if base in names:
        best, best_v = base, 0
    else:
        best, best_v = None, -1
    pattern = re.compile(re.escape(base) + r'_v(\d+)$')
    for name in names:
        m = pattern.match(name)
        if m and int(m.group(1)) > best_v:
            best, best_v = name, int(m.group(1))
    return best


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().warn('Ctrl-C: stopping. If still flying, take over in QGroundControl.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
