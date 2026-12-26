"""ActuCore motus.control/1 twist sink for the wheeled base (DDS domain 42).

The ROS2 callback coalesces commands, giving stops priority. A worker may take an
already verified route but never enables, prepares or switches controllers.
"""
import copy
import json
import hashlib
import math
import threading
import time
import xml.etree.ElementTree as ET

from common.control import ControlSink
from base_limits import LINEAR_LIMIT, ANGULAR_LIMIT, SPEED_FRACTIONS

DEFAULT_SPEED_PRESET = 'low'
# Orbbec Gemini 335L software D2C registration introduces ~500 ms capture-to-publish
# latency before VOP/navi; keep max_obs_age_ms above the measured ~700-800 ms pipeline.
MAX_OBS_AGE_MS = 1000
WATCHDOG_MS = 300
INPUT_DEPTH = 8  # 20 Hz for the full 300 ms command lifetime plus two frames


def _control_topic(args):
    """Core also supplies the first element as input_topic for multi-wire cards."""
    topic = args.get('input_topic')
    if 'input_topics' in args:
        topics = args['input_topics']
        if (not isinstance(topics, list) or len(topics) != 1
                or ('input_topic' in args and topic != topics[0])):
            raise ValueError('Connect exactly one control/velocity source')
        topic = topics[0]
    if not isinstance(topic, str) or not topic.strip() or topic != topic.strip():
        raise ValueError('Connect a control/velocity source: input_topic is required')
    return topic


def _validated_speed_preset(value):
    if not isinstance(value, str) or value not in SPEED_FRACTIONS:
        choices = ', '.join(SPEED_FRACTIONS)
        raise ValueError(f'base_servo.speed_preset must be one of: {choices}')
    fraction = SPEED_FRACTIONS[value]
    return value, round(LINEAR_LIMIT * fraction, 6), round(ANGULAR_LIMIT * fraction, 6)


def _validated_dry_run(value):
    if not isinstance(value, bool):
        raise ValueError('base_servo.dry_run must be a boolean')
    return value


def footprint_from_model(urdf):
    """Nominal chassis envelope from the live vendor model, never display URDF.

    Support the commissioned model's upright cylinder only. Other geometry
    needs explicit support; never guess mesh dimensions or use wheel centres.
    """
    if (not isinstance(urdf, str) or len(urdf) > 5_000_000
            or '<!DOCTYPE' in urdf.upper() or '<!ENTITY' in urdf.upper()):
        raise ValueError('missing or unsafe runtime chassis model')
    roots = ET.fromstring(urdf).findall("link[@name='base_link']")
    if len(roots) != 1 or len(roots[0].findall('collision')) != 1:
        raise ValueError('one base_link collision required')
    collision = roots[0].find('collision')
    origin = collision.find('origin')
    xyz = [float(x) for x in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
    rpy = [float(x) for x in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
    cylinder = collision.find('geometry/cylinder')
    if (len(xyz) != 3 or len(rpy) != 3 or cylinder is None
            or any(not math.isfinite(x) for x in xyz + rpy)
            or abs(rpy[0]) > 1e-6 or abs(rpy[1]) > 1e-6):
        raise ValueError('upright chassis collision cylinder required')
    radius, length = float(cylinder.get('radius', 'nan')), float(cylinder.get('length', 'nan'))
    if (not math.isfinite(radius) or not math.isfinite(length)
            or not .1 <= radius <= 2 or not 0 < length <= 3
            or abs(xyz[0]) >= radius or abs(xyz[1]) >= radius):
        raise ValueError('invalid chassis collision dimensions')
    return {'shape': 'box', 'half_width': radius + abs(xyz[1]),
            'half_length': radius,
            'front': radius + xyz[0], 'rear': radius - xyz[0], 'height': None,
            'source': 'vendor-spec', 'arms': 'at-rest', 'scope': 'chassis',
            'runtime_urdf_sha256': hashlib.sha256(urdf.encode('utf-8')).hexdigest(),
            'provenance': '/humanoid_description base_link collision cylinder; '
                          'nominal chassis model, not measured full-body clearance; no planner padding'}


def footprint_from_polygon(points, padding=0.):
    """Bound the live factory costmap polygon, explicitly as an estimate."""
    if isinstance(points, str):
        if len(points) > 8192:
            raise ValueError('oversized footprint')
        points = json.loads(points)
    if (not isinstance(points, list) or not 3 <= len(points) <= 64
            or isinstance(padding, bool) or not isinstance(padding, (int, float))
            or not math.isfinite(padding) or not 0 <= padding <= .5):
        raise ValueError('invalid footprint')
    if any(not isinstance(p, (list, tuple)) or len(p) != 2
           or any(isinstance(x, bool) or not isinstance(x, (int, float))
                  or not math.isfinite(x) or abs(x) > 3 for x in p) for p in points):
        raise ValueError('invalid footprint vertices')
    xs, ys = zip(*points)
    if not min(xs) < 0 < max(xs) or not min(ys) < 0 < max(ys):
        raise ValueError('footprint must contain the base origin')
    return {'shape': 'box', 'half_width': max(abs(min(ys)), abs(max(ys))) + padding,
            'half_length': (max(xs) - min(xs)) / 2 + padding,
            'front': max(xs) + padding, 'rear': -min(xs) + padding, 'height': None,
            'source': 'estimate', 'arms': 'at-rest',
            'provenance': '/lqr_path_track/local_costmap/footprint + footprint_padding; '
                          'factory planner envelope, not measured full-body clearance'}


def build_descriptor(footprint=None, *, linear_limit=LINEAR_LIMIT, angular_limit=ANGULAR_LIMIT, dry_run=False):
    descriptor = {'control_interface': 'motus.control/1', 'mode': 'twist', 'dof': 6,
            'joint_names': ['vx', 'vy', 'vz', 'wx', 'wy', 'wz'],
            'units': {'linear': 'm/s', 'angular': 'rad/s', 'time': 's'},
            'frame': 'base_link',
            'limits': {'lower': [-linear_limit, -linear_limit, 0., 0., 0., -angular_limit],
                       'upper': [linear_limit, linear_limit, 0., 0., 0., angular_limit],
                       'max_delta_per_step': [.05, .05, 1e-6, 1e-6, 1e-6, .1],
                       'zero_immediate': True},
            'groups': [{'name': 'base', 'offset': 0, 'count': 6, 'unit': 'm/s', 'resource': 'base'}],
            'rate': {'expected_hz': 10., 'max_hz': 20., 'watchdog_ms': WATCHDOG_MS,
                     'max_command_ttl_ms': WATCHDOG_MS, 'max_obs_age_ms': MAX_OBS_AGE_MS},
            'force_torque': None}
    if dry_run:
        descriptor['dry_run'] = True
    if footprint:
        descriptor['footprint'] = footprint
    return descriptor


class BaseServo:
    PREFIX = 'base_servo'

    def __init__(self, bundle, node, config=None):
        cfg = dict(config or {})
        self.bundle, self.node = bundle, node
        self._lock = bundle.tracker.lock
        self._speed_preset, self._linear_limit, self._angular_limit = _validated_speed_preset(
            cfg.get('speed_preset', DEFAULT_SPEED_PRESET))
        self._dry_run = _validated_dry_run(cfg.get('dry_run', True))
        self._subscription = None
        self._subscription_generation = 0
        self._thread = None
        self._closed = threading.Event()
        self._latest = None
        self._paused = True
        self._topic = ''
        self._sink = None
        self._lease = None
        self._error = None
        self._last = None
        self._applied = 0
        self._dry_run_applied = 0
        self._last_dry_run = None
        self._epoch = None
        self._session = 0

    def tool(self):
        preset_desc = '、'.join(
            f'{name}={LINEAR_LIMIT * frac:g} m/s / {ANGULAR_LIMIT * frac:g} rad/s'
            for name, frac in SPEED_FRACTIONS.items()
        )
        tool = {'name': self.PREFIX, 'type': 'actuator', 'multiInstance': False,
                'description': (f'≤{LINEAR_LIMIT:g} m/s、{ANGULAR_LIMIT:g} rad/s；断流300ms发零速。'
                                'ActuCore navi速度流经上位机MPC执行，保持BaseArm；支持速度档位与dry_run空跑，与其他底盘动作互斥。'),
                'topic_in': [{'format': 'control/velocity', 'desc': '6维机身速度[vx,vy,vz,wx,wy,wz]；m/s、rad/s'}],
                'inputSchema': {'type': 'object', 'required': ['action'],
                    'properties': {'action': {'type': 'string', 'enum': ['start', 'stop', 'pause', 'resume', 'config', 'info']},
                                   'input_topic': {'type': 'string'}},
                    'x-resource': 'base', 'x-is-dangerous': True,
                    'x-action-params': {'pause': {'params': [], 'description': '暂停速度流并发零速'},
                                        'resume': {'params': [], 'description': '恢复接收新的速度指令'},
                                        'config': {'params': ['speed_preset'],
                                                   'description': '更新速度档位，切换后暂停并等待恢复'}},
                    'x-hooks': {'on_interrupt_motion': {'action': 'pause'},
                                'on_interrupt_all': {'action': 'pause'}}},
                'configSchema': {'type': 'object', 'properties': {
                    'speed_preset': {'type': 'string', 'default': self._speed_preset,
                                     'enum': list(SPEED_FRACTIONS),
                                     'description': f'底盘速度档位：{preset_desc}；切档先停车，随后重启 navi 读取新上限。'},
                    'dry_run': {'type': 'boolean', 'default': self._dry_run,
                                'description': '空跑时仅校验、限幅与计数。切换后伺服暂停，恢复须重新确认控制权并发送新帧。'}}}}
        action_settings = copy.deepcopy(tool['configSchema']['properties'])
        for field in action_settings.values():
            field.pop('default', None)
        tool['inputSchema']['properties'].update(action_settings)
        return tool

    def _new_sink(self):
        sink = ControlSink(self._descriptor(), self._apply,
                           reject_raw_bounds=True,
                           hold_on_command_expiry=True, require_live_lease=True, require_observation=True,
                           future_tolerance_ms=0, min_stamp_ms=int(time.time() * 1000),
                           on_watchdog=self._watchdog, on_abort=self._watchdog)
        sink.rebase([0.] * 6)
        return sink

    def _watchdog(self):
        self._hold()
        self._sink.rebase([0.] * 6)

    def _descriptor(self):
        return build_descriptor(
            self.bundle.peripherals.footprint(),
            linear_limit=self._linear_limit,
            angular_limit=self._angular_limit,
            dry_run=self._dry_run,
        )

    def _configure(self, args, topic=None):
        """A live change must fence queued/in-flight frames and confirm the hold."""
        with self._lock:
            if self._closed.is_set():
                raise RuntimeError('driver is shutting down')
            subscription = self._subscription
            if subscription is not None and topic is not None and topic != self._topic:
                raise RuntimeError('stop before changing input_topic')
            preset, linear, angular = _validated_speed_preset(
                self._speed_preset if args.get('speed_preset') is None else args['speed_preset'])
            dry_run = _validated_dry_run(
                self._dry_run if args.get('dry_run') is None else args['dry_run'])
            if (preset, dry_run) == (self._speed_preset, self._dry_run):
                return
        if subscription is not None:
            # Reuse the cancellation path for pending enable calls and failed
            # zero sends. Do not discard the old lease before trying to stop.
            self.preempt()
        with self._lock:
            if self._subscription is not subscription or not self._paused:
                raise RuntimeError('base servo changed while configuring; check info')
            self._speed_preset, self._linear_limit, self._angular_limit = preset, linear, angular
            self._dry_run = dry_run

    def info(self):
        with self._lock:
            startup = self.bundle.spatial.startup_status()
            state = ('idle' if self._subscription is None else 'paused' if self._paused
                     else 'loading' if (not self._dry_run and startup['state'] == 'loading') else 'running')
            return {'state': state,
                    'input': self._topic,
                    'speed_preset': self._speed_preset,
                    'dry_run': self._dry_run,
                    'control_interface': self._descriptor(),
                    'applied': self._applied,
                    'dry_run_applied': self._dry_run_applied,
                    'last_dry_run': list(self._last_dry_run) if self._last_dry_run is not None else None,
                    'last': self._last, 'error': self._error,
                    'startup': startup, 'control_ownership': self.bundle.control_ownership()}

    def _lifecycle_reply(self):
        status = self.info()
        # A previous stream fault is diagnostic, not a failure of the current
        # successful lifecycle action. info() retains the original error.
        previous_error = status.pop('error', None)
        if previous_error:
            status['last_stream_error'] = previous_error
        return status

    def _start_reply(self):
        status = self._lifecycle_reply()
        return {**status, 'state': 'ready', 'stream_state': status['state']}

    def _start_locked(self, args, topic):
        if self._subscription is not None:
            if self._thread is None or not self._thread.is_alive():
                raise RuntimeError('base servo worker stopped; stop before restarting')
            self._configure(args, topic)
            return self._start_reply()

        # A rejected start is not a config action. Do not persist an attempted
        # dry_run=False, even when setup fails after validating the settings.
        previous = self._speed_preset, self._linear_limit, self._angular_limit, self._dry_run
        try:
            self._configure(args, topic)
            b = self.bundle
            defer = False
            if not self._dry_run:
                joining = b.spatial.chassis_start_in_progress()
                boot_pending = b.spatial.boot_remote_pending()
                if b._transition is not None and not (joining or boot_pending):
                    raise RuntimeError('base is busy; stop the current action first')
                defer = ('base' in b.tracker._active or b.spatial.mapping_active() or boot_pending
                         or (b.spatial.unresolved() and not joining))
                b.state.require_motion_enabled()
                if b.state.motion_send_uncertain:
                    raise RuntimeError('base servo stop unconfirmed; inspect the controller')
                if not defer and not joining and b.spatial.startup_status()['state'] != 'loading':
                    self._require_ready()
            from std_msgs.msg import String
            sink = self._new_sink()
            if self._thread is None or not self._thread.is_alive():
                worker = threading.Thread(target=self._run, daemon=True, name='base-servo')
                worker.start()
                self._thread = worker
            self._subscription_generation += 1
            generation = self._subscription_generation
            self._subscription = self.node.create_subscription(
                String, topic, lambda msg: self._receive(msg, generation), INPUT_DEPTH)
            self._topic, self._paused, self._sink = topic, defer, sink
            self._epoch = b._stop_epoch
            reply = self._start_reply()
            if defer:
                reply['message'] = 'Input connected and paused; resume after the current base operation finishes.'
            return reply
        except Exception:
            self._speed_preset, self._linear_limit, self._angular_limit, self._dry_run = previous
            self.mark_paused()
            if self._subscription is not None:
                self.node.destroy_subscription(self._subscription)
                self._subscription = None
            self._topic = ''
            raise

    def dispatch(self, action, args):
        try:
            if action == 'info':
                return self.info()
            if action == 'config':
                self._configure(args)
                return self.info()
            if action == 'start':
                with self._lock:
                    return self._start_locked(args, _control_topic(args))
            if action in ('pause', 'stop'):
                self.preempt()
                if action == 'stop':
                    with self._lock:
                        if self._subscription is not None:
                            self.node.destroy_subscription(self._subscription)
                            self._subscription = None
                        self._topic = ''
                    # Runtime diagnostics may retain a previous stream error.
                    # Returning info() here makes MCP mark this successful stop
                    # as isError; keep those diagnostics on the info action.
                    return {'state': 'idle'}
                return self._lifecycle_reply()
            if action == 'resume':
                with self._lock:
                    if self._subscription is None:
                        raise RuntimeError('start with input_topic first')
                    if self._thread is None or not self._thread.is_alive():
                        raise RuntimeError('base servo worker stopped; stop before restarting')
                    if not self._paused:
                        return self._lifecycle_reply()
                    if not self._dry_run:
                        self.bundle.state.require_motion_enabled()
                        if self.bundle.state.motion_send_uncertain:
                            raise RuntimeError('base servo stop unconfirmed; inspect the controller')
                    joining_start = self.bundle.spatial.chassis_start_in_progress()
                    if ((self.bundle._transition is not None and not joining_start)
                            or 'base' in self.bundle.tracker._active
                            or self.bundle.spatial.mapping_active()
                            or self.bundle.spatial.boot_remote_pending()
                            or (self.bundle.spatial.unresolved() and not joining_start)):
                        raise RuntimeError('base is busy; stop the current action first')
                    if not self._dry_run and not joining_start:
                        self._require_ready()
                    self._sink = self._new_sink()
                    self._lease = None
                    self._latest = None
                    self._paused, self._error = False, None
                    self._epoch = self.bundle._stop_epoch
                    return self.info()
            raise ValueError('unknown action')
        except Exception as exc:
            return {'state': 'error', 'error': str(exc).encode('unicode_escape').decode('ascii')[:400]}

    def _receive(self, message, generation=None):
        session = self._session
        if self._paused:
            return
        received_ms = int(time.time()*1000)
        try:
            if len(message.data) > 16384:
                return
            command = json.loads(message.data)
            if not isinstance(command, dict):
                return
        except (ValueError, TypeError, RecursionError):
            return
        with self._lock:
            if (not self._paused and self._subscription is not None and session == self._session
                    and (generation is None or generation == self._subscription_generation)):
                # A stop wins the cycle. Otherwise keep only the newest frame.
                # A rejection must never fall back to earlier motion.
                if self._latest is None or self._latest[0].get('values') != [0.] * 6:
                    self._latest = command, received_ms

    @staticmethod
    def _raw_error(command, received_ms, descriptor):
        # Core omits frame on normal twists but may echo control_interface.
        echo = command.get('control_interface', {})
        if (not isinstance(echo, dict) or any(
                spec.get(key, descriptor.frame) != descriptor.frame
                for spec in (command, echo) for key in ('frame', 'frame_id'))):
            return 'expected base_link frame'
        for key in ('stamp_ms', 'obs_stamp_ms'):
            value = command.get(key)
            if type(value) in (int, float) and value > received_ms:
                return f'{key} is in the future'
        return None

    def _submit(self, pending, sink, session):
        command, received_ms = pending
        with self._lock:
            if self._session != session or self._sink is not sink or self._paused:
                return
            error = self._raw_error(command, received_ms, sink.descriptor)
            if error:
                self._last = {'verdict': 'rejected', 'reason': error}
                self._watchdog()
                return
            self._command = command
            self._command_session = session
            self._executed = None
        outcome = sink.submit(command)
        with self._lock:
            if self._session != session or self._sink is not sink or self._paused:
                return
            self._last = {'verdict': outcome.verdict.value, 'reason': outcome.reason}
            if not outcome.applied:
                self._watchdog()
                return
            if self._executed is None:
                self._last = {'verdict': 'dropped', 'reason': 'expired before output'}
            sink.rebase(self._executed or [0.] * 6)

    def _run(self):
        while not self._closed.wait(.05):
            session = self._session
            try:
                with self._lock:
                    if self._paused or self._subscription is None:
                        continue
                    session = self._session
                    if self._epoch != self.bundle._stop_epoch:
                        self.preempt()
                        continue
                    pending, self._latest = self._latest, None
                    if not self._dry_run and self._lease is None:
                        startup = self.bundle.spatial.startup_status()
                        if startup['state'] == 'loading':
                            continue  # discard frames issued during another card's startup
                        if startup['state'] == 'error':
                            raise RuntimeError(startup.get('error') or 'chassis startup failed')
                    sink = self._sink
                    sink.tick()
                if pending:
                    self._submit(pending, sink, session)
                with self._lock:
                    if self._sink is sink and not self._paused:
                        sink.tick()
                        if self._lease is not None:
                            self._require_ready()
            except Exception as exc:
                with self._lock:
                    if self._session != session:
                        continue
                    self._error = str(exc).encode('unicode_escape').decode('ascii')[:400]
                    self.mark_paused()
                    aid = getattr(exc, 'action_id', None) or (self._lease[0] if self._lease else None)
                    self._lease = None
                # Keep the tracked action until the bundle's guarded stop.
                if aid is not None:
                    self.bundle.pause('base_servo_failure', status='error', expected=('base', aid))

    def _require_ready(self):
        """Under tracker.lock: no native command, enable, mode switch or route handoff."""
        b = self.bundle
        reason = b.control_blocker()
        if (reason or b.spatial.mapping_active() or b.spatial.boot_remote_pending()
                or b.spatial.base_preparation_required):
            raise RuntimeError(reason or 'base servo control is busy')
        b.require_base_control(self.PREFIX)
        if self._lease is not None:
            if not b.tracker.current('base', self._lease[0]):
                raise InterruptedError('base servo ownership was cancelled')
            if b.ros1.connection != (True, self._lease[2]):
                raise ConnectionError('connection changed during base servo')
        if not b.chassis.upper_route_ready() or b.state.read('base_velocity_source')[0] != 'nav_mpc_move_base':
            raise RuntimeError('base servo requires an established upper velocity route')
        b.upper_bridge.require_servo_ready()
        battery = b.peripherals.snapshot('battery')
        if not battery['valid'] or battery['main_soc_percent'] <= 0:
            raise RuntimeError('base servo main battery missing, stale or empty')
        b.sensors.require_servo_odometry(stationary=self._lease is None,
                                         linear_limit=LINEAR_LIMIT, angular_limit=ANGULAR_LIMIT)

    def _reserve(self):
        # Deliberately enter only the existing guarded publication step. The
        # general start_motion path may enable motors or release a soft stop.
        return self.bundle._publish_motion_locked(
            'base', self.PREFIX, (3,), lambda: self.bundle.twist('/cmd_vel'), self._current,
            {'automatic': False, 'mode': 3}, notify=False)

    def _current(self):
        if (self._paused or self._closed.is_set() or self._epoch != self.bundle._stop_epoch
                or self._command_session != self._session):
            raise InterruptedError('base servo superseded by stop')

    def _fresh(self):
        self._current()
        command = self._command
        now = time.time()*1000
        return (0 <= now-command['stamp_ms'] < min(command['ttl_ms'], WATCHDOG_MS)
                and 0 <= now-command['obs_stamp_ms'] < MAX_OBS_AGE_MS)

    def _apply(self, values, _gripper=None):
        with self._lock:
            if not self._fresh():
                self._hold()
                return
            scale = min(1., self._linear_limit / max(math.hypot(values[0], values[1]), 1e-12))
            x, y, yaw = values[0]*scale, values[1]*scale, values[5]
            if self._dry_run:
                self._last_dry_run = [x, y, yaw]
                self._dry_run_applied += 1
            elif self._lease is None and not any(values):
                self._executed = [0.] * 6
                return  # a stop must not acquire control
            else:
                self._require_ready()
                if self._lease is None:
                    self._lease = self._reserve()
                    self._require_ready()
                if not self._fresh():
                    self._hold()
                    return
                try:
                    self.bundle.twist('/cmd_vel', x=x, y=y, yaw=yaw)
                except Exception:
                    self.bundle.state.motion_send_uncertain = True
                    self.bundle.state.motion_blocked = True
                    raise
            self._executed = [x, y, 0., 0., 0., yaw]
            self._applied += 1

    def _hold(self):
        # Watchdog hold is resumable on a new fresh frame. Explicit pause is
        # latched separately. Do not publish zeros over another base owner's task.
        if self._lease is not None:
            aid = self._lease[0]
            if self.bundle.tracker.current('base', aid):
                try:
                    self.bundle.twist('/cmd_vel')
                except Exception:
                    self.bundle.state.motion_send_uncertain = True
                    self.bundle.state.motion_blocked = True
                    raise
                self.bundle.tracker.finish('base', aid, self.PREFIX, 'cancelled', {'reason': 'servo_hold'})
            self._lease = None

    def mark_paused(self):
        # Called by bundle.pause while holding tracker.lock; no IO here.
        self._paused = True
        self._latest = None
        self._session += 1

    def preempt(self):
        with self._lock:
            self.mark_paused()
            aid = self._lease[0] if self._lease else None
            token = self.bundle._transition
            pending = token if token is not None and token.get('tool') in (
                self.PREFIX, 'base_servo_prewarm') else None
            try:
                self._hold()
                failed = False
            except Exception:
                failed = True
        if pending is not None:
            # A zero/target lease does not exist yet while enable is pending.
            # Cancel the transition through the bundle's remote-resume ordering,
            # rather than reporting paused before an older enable is resolved.
            result = self.bundle.pause('base_servo_preparation_stopped', expected_transition=pending)
            if result.get('error'):
                raise RuntimeError(result['error'])
        if failed:
            self.bundle.pause('base_servo_stop_send_failed', status='error', expected=('base', aid))
            raise RuntimeError('base servo zero velocity send failed; inspect stop confirmation')

    def close(self):
        self._closed.set()
        self.preempt()
        if self._subscription is not None:
            self.node.destroy_subscription(self._subscription)
            self._subscription = None
        if self._thread is not None:
            self._thread.join(timeout=1)
