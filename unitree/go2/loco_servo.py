"""Go2 standard quadruped, MCF firmware. See LOCO_SERVO.md for limits."""

import copy
import json
import math
import threading
import time

from common.control import ControlSink, parse_descriptor
from servo_feedback import Feedback


ZERO = (0.,) * 6
NAVI = "mcp__actucore__navi"
LEASE_MS = 500
OPTIONS = {"dry_run": True, "rotate_only": False}
META = {"instance_id", "input_topic", "input_topics", "_tool_name", "config"}


class _Cancelled(Exception):
    """An interrupt superseded an in-flight read-only status check."""


def descriptor(settings):
    # #982's Go2 observations and vendor dimensions, without a planner margin.
    # The floor is advisory. Never amplify a slow command to the measured floor.
    vx = 0. if settings["rotate_only"] else .6
    return {
        "control_interface": "motus.control/1", "frame": "base_link",
        "mode": "twist", "dof": 6, "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "footprint": {"source": "vendor-spec", "half_width": .155, "half_length": .35},
        "limits": {"lower": [-vx, 0, 0, 0, 0, -1.], "upper": [vx, 0, 0, 0, 0, 1.],
                   "zero_immediate": True, "min_magnitude": [.25 if vx else 0., 0, 0, 0, 0, 0],
                   "max_delta_per_step": [.25, 1e-6, 1e-6, 1e-6, 1e-6, .2]},
        "rate": {"expected_hz": 10, "max_hz": 20, "watchdog_ms": LEASE_MS,
                 "max_command_ttl_ms": LEASE_MS, "max_obs_age_ms": LEASE_MS},
        "dry_run": settings["dry_run"], "force_torque": None,
    }


def _settings(current, args):
    nested = args.get("config", {})
    if not isinstance(nested, dict):
        raise ValueError("config 必须是对象")
    result = current.copy()
    for fields in (nested, {key: v for key, v in args.items() if key not in META}):
        for key, value in fields.items():
            if key not in OPTIONS or type(value) is not bool:
                raise ValueError(f"无效设置 {key}，仅支持布尔 dry_run 和 rotate_only")
            if key in nested and value is not nested[key]:
                raise ValueError(f"设置冲突 {key}")
            result[key] = value
    return result


def _topic(args):
    many = args.get("input_topics", [])
    if not isinstance(many, list) or len(many) > 1:
        raise ValueError("仅允许一路 control/velocity")
    topics = many + ([args["input_topic"]] if "input_topic" in args else [])
    if (not topics or any(not isinstance(t, str) or not t.strip() or t.strip() != t for t in topics)
            or len(set(topics)) != 1):
        raise ValueError("请将 Navi 底盘 control/velocity 单独接入")
    return topics[0]


def _clients():
    # Dedicated clients on the bundle's already initialised DDS domain. A Move
    # must not queue behind video/audio RPCs or consume another RPC's late reply.
    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
    from unitree_sdk2py.go2.sport.sport_client import SportClient
    sport, switch = SportClient(), MotionSwitcherClient()
    for client in (sport, switch):
        client.SetTimeout(.05)
        client.Init()
    return sport, switch


class LocoServo:
    def __init__(self, config, executor, loco):
        self.feedback = Feedback()
        self._configured = _settings(OPTIONS, {k: v for k, v in config.items() if k != "enabled"})
        self._settings = self._configured
        self._executor = executor
        self._loco = loco
        self._sdk = None
        self._lock = threading.RLock()
        self._interrupt = threading.Event()
        self._other_calls = 0
        self._oa_owner = False
        self.spatial = None
        self._node = self._sink = None
        self._topic = ""
        self._state = "idle"
        self._fault = None
        self._stop_due = False
        self._last = None
        self._sent = self._simulated = self._refused = 0
        self._output = ZERO
        self._expires_ms = None
        self._barrier = 0
        self._closed = False

    def get_tool(self):
        return {
            "name": "loco_servo", "type": "actuator", "multiInstance": False,
            "description": "Go2 底盘伺服，接 Navi 速度流，默认空跑。实走限标准四足 mcf。",
            "topic_in": [{"format": "control/velocity", "desc": "Navi 底盘 twist，前后 m/s，转向 rad/s"}],
            "inputSchema": {"type": "object", "required": ["action"],
                            "properties": {"action": {"type": "string", "enum": [
                                "start", "pause", "resume", "stop", "info"]},
                                "input_topic": {"type": "string"},
                                "input_topics": {"type": "array", "items": {"type": "string"}}},
                            "x-resource": "base", "x-is-dangerous": True,
                            "x-action-params": {"pause": {"params": [], "description": "暂停并请求停车"}},
                            "x-hooks": {k: {"action": "pause"} for k in
                                        ("on_interrupt_motion", "on_interrupt_all")}},
            "configSchema": {"type": "object", "properties": {
                key: {"type": "boolean", "scope": "instance", "description": text,
                      "default": self._settings[key]}
                for key, text in (("dry_run", "空跑，仅校验并计数。停止后设置，下次启动生效。"),
                                  ("rotate_only", "仅转向，拒绝带平移的整帧。需重启 Navi 重新协商。"))}},
        }

    def start(self):
        # Bundle startup does not open a subscription or create a motion client.
        pass

    def stop(self):
        self._interrupt.set()
        with self._lock:
            if self._closed:
                return
            self._closed = True
        result = self.dispatch("stop", {})
        if result["state"] == "error":
            print(f"[go2] {result['message']}", flush=True)

    def call_other(self, name, action, call, args=None):
        """Reserve ownership across a competing MCP call, including timed moves."""
        motion = name in ("loco", "gesture", "acrobatics", "switch_gait",
                          "motion_switcher", "obstacles_avoid")
        navigating = name == "spatial" and (action.startswith("navigate_") or action == "resume_nav")
        if not (motion or navigating) or action in (
                "start", "stop", "info", "get_status", "check_mode", "auto_recovery_get"):
            return call()
        duration = (args or {}).get("duration")
        emergency = name in ("loco", "gesture", "acrobatics", "switch_gait") and (
            action in ("stop_move", "damp") or
            action == "move" and type(duration) in (int, float) and duration == 0)
        if emergency:
            self._interrupt.set()
        with self._lock:
            if not emergency and self._loco.stop_failed:
                return {"ret": -1, "state": "error", "message": "上一段移动停车未确认"}
            if not self._settings["dry_run"] and self._state in ("running", "error"):
                if not emergency:
                    return {"state": "error", "message": "伺服尚未释放底盘，请先停止伺服"}
                # Never issue a parallel StopMove ahead of an emergency Damp.
                self._state, self._fault = "error", f"已被 {action} 中断，请停止伺服"
                if action != "damp" and self.feedback.locked:
                    return {"state": "error", "message": "阻尼或站立锁定，未发 StopMove"}
            elif emergency and self._settings["dry_run"]:
                self._interrupt.clear()
            self._other_calls += 1
            if name == "obstacles_avoid" and action in (
                    "take_control", "move", "move_to_increment", "move_to_absolute"):
                self._oa_owner = True  # This card exposes no release acknowledgement.
        try:
            result = call()
            with self._lock:
                if (emergency and isinstance(result, dict) and type(result.get("ret")) is int
                        and result["ret"] == 0 and self._state == "error"):
                    self._output, self._stop_due = ZERO, False
            return result
        finally:
            with self._lock:
                self._other_calls -= 1

    def _info(self):
        return {"state": self._state, "message": self._fault, "input": self._topic,
                "topic_in": [{"topic": self._topic, "format": "control/velocity"}],
                "stop_pending": self._stop_due and self._state == "error",
                "last_command": copy.deepcopy(self._last), "last_output": list(self._output),
                "move_sent": self._sent, "dry_run_commands": self._simulated,
                "refused": self._refused, "feedback": self.feedback.inspect(self._stop_due),
                "control_interface": descriptor(self._settings), **self._settings}

    def dispatch(self, action, args):
        if action in ("stop", "pause"):
            self._interrupt.set()  # visible even while CheckMode holds the lock
        with self._lock:
            if action == "info":
                return self._info()
            if action == "config":
                candidate = _settings(self._settings, args)
                if self._state != "idle" and candidate != self._settings:
                    raise ValueError("请先停止伺服再修改设置")
                if self._state == "idle":
                    self._settings = self._configured = candidate
                return {"ok": True, **candidate}
            if action in ("start", "resume"):
                try:
                    if self._closed or self._state != ("idle" if action == "start" else "paused"):
                        raise ValueError(self._fault or "请先确认当前伺服状态")
                    self._interrupt.clear()
                    if action == "start":
                        topic = _topic(args)
                        settings = _settings(self._settings, args)
                    else:
                        settings = self._settings
                    if not settings["dry_run"]:
                        if (self._other_calls or self._loco.motion_busy() or self._oa_owner
                                or self.spatial is not None and self.spatial.navigation_busy()):
                            raise ValueError("其他底盘控制尚未释放")
                        if self._sdk is None:
                            self._sdk = _clients()
                        self._check_ready()
                    if self._interrupt.is_set():
                        raise ValueError("启动或恢复已被中断")
                    if action == "start":
                        self._subscribe(topic, settings)
                    self._barrier = int(time.time() * 1000)
                    self._state = "running"
                    return {"state": "ready" if action == "start" else "running",
                            "input": self._topic, "control_interface": descriptor(settings)}
                except Exception as exc:
                    return {"state": "error", "message": str(exc)}
            if action not in ("stop", "pause"):
                return None
            if self._state == "idle" or (action == "pause" and self._state != "running"):
                return self._info()
            self._state = "paused"
            if not self._brake() or action == "pause":
                return self._info()
            node, self._node = self._node, None
            self._done.set()
            self._topic, self._state, self._fault, self._sink = "", "idle", None, None
            self._settings = self._configured
        self._executor.remove_node(node)
        node.destroy_node()
        return {"state": "idle"}

    def _subscribe(self, topic, settings):
        from rclpy.node import Node
        from std_msgs.msg import String
        limits = parse_descriptor(descriptor(settings))
        sink = ControlSink(limits, self._accept, on_watchdog=self._brake,
                           hold_on_command_expiry=True, require_observation=True,
                           future_tolerance_ms=0, require_live_lease=True, max_ttl_ms=LEASE_MS)
        sink.rebase(ZERO)
        node = Node("go2_navi_velocity")
        done = threading.Event()
        try:
            node.create_subscription(String, topic, lambda msg: self._receive(node, msg), 1)
            self._executor.add_node(node)
            threading.Thread(target=self._watch, args=(node, done), daemon=True,
                             name="go2_navi_watchdog").start()
        except Exception:
            done.set()
            self._executor.remove_node(node)
            node.destroy_node()
            raise
        self._settings, self._topic, self._node, self._sink, self._done = settings, topic, node, sink, done
        self._last = None
        self._sent = self._simulated = self._refused = 0

    def _check_ready(self):
        code, mode = self._sdk[1].CheckMode()
        if (type(code) is not int or code != 0 or not isinstance(mode, dict)
                or str(mode.get("form")) != "0" or mode.get("name") != "mcf"):
            raise ValueError("无法确认标准四足 mcf 运控模式")
        issues = self.feedback.inspect(self._stop_due)["issues"]
        if issues:
            raise ValueError("，".join(issues))

    def _watch(self, node, done):
        # ROS callback stalls (including a dead executor) cannot stop this clock.
        while not done.wait(.02):
            with self._lock:
                if self._node is node and self._state == "running":
                    try:
                        self._tick()
                    except Exception as exc:
                        self._fail(str(exc))

    def _tick(self):
        if self._stop_due:
            issues = self.feedback.inspect(True)["issues"]
            if issues:
                self._fail("，".join(issues))
                return
        was_active = self._expires_ms is not None
        result = self._sink.tick()
        if result:
            self._last = {"verdict": result.verdict.name, "reason": result.reason}
        return was_active and result is not None

    def _brake(self):
        if self._stop_due:
            try:
                if self.feedback.locked:
                    raise RuntimeError("阻尼或站立锁定，未发 StopMove")
                ret = self._sdk[0].StopMove()
                if type(ret) is not int or ret != 0:
                    raise RuntimeError(f"StopMove 返回 {ret}")
            except Exception as exc:
                self._state, self._fault = "error", f"停车未确认，{exc}"
                return False
            self._stop_due = False
        self._output = ZERO
        self._expires_ms = None
        self._sink.rebase(ZERO)
        return True

    def _fail(self, reason):
        self._state, self._fault = "error", reason
        if not self._brake():
            self._fault = f"{reason}，{self._fault}"

    def _receive(self, node, msg):
        with self._lock:
            if node is not self._node or self._state != "running" or self._interrupt.is_set():
                return
            try:
                # If this callback discovers expiry before the timer, finish
                # the hold first. Never issue a new Move in the same callback.
                if self._tick() or self._state != "running":
                    self._refused += 1
                    return
                frame = json.loads(msg.data)
                self._validate(frame)
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                self._refused += 1
                self._last = {"verdict": "REJECTED", "reason": str(exc)}
                return
            try:
                self._frame = frame
                outcome = self._sink.submit(frame)
                self._last = {"verdict": outcome.verdict.name, "reason": outcome.reason,
                              "seq": frame["seq"], "output": list(self._output)}
                if not outcome.applied:
                    self._refused += 1
                else:
                    self._expires_ms = outcome.expires_at_ms if any(self._output) else None
            except _Cancelled as exc:
                self._refused += 1
                self._last = {"verdict": "DROPPED", "reason": str(exc)}
            except Exception as exc:
                self._refused += 1
                if self._state != "error":
                    self._fail(str(exc))
                self._last = {"verdict": "ERROR", "reason": self._fault}

    def receive_fault(self, error):
        self._interrupt.set()
        with self._lock:
            if self._state == "running":
                self._fail(f"ROS 收取指令失败，{type(error).__name__}")

    def _validate(self, frame):
        if not isinstance(frame, dict) or frame.get("source") != NAVI:
            raise ValueError("只接受 Navi 底盘源")
        limits = self._sink.descriptor
        # Core echoes the negotiated descriptor periodically, falls back to
        # the four layout fields without a binding and omits it on other ticks.
        echo = frame.get("control_interface", {})
        if not isinstance(echo, dict):
            raise ValueError("control_interface 回显必须为对象")
        for fields in (frame, echo):
            if fields.get("frame", limits.frame) != limits.frame:
                raise ValueError("仅支持 base_link 车身坐标系")
            if "units" in fields:
                units = fields["units"]
                if (not isinstance(units, dict) or not units
                        or any(k not in limits.units or v != limits.units[k] for k, v in units.items())):
                    raise ValueError("单位应为 m/s、rad/s 和 s")
            if fields.get("joint_names", list(limits.joint_names)) != list(limits.joint_names):
                raise ValueError("速度轴顺序不匹配")
        if (echo.get("control_interface", "motus.control/1") != "motus.control/1"
                or echo.get("mode", limits.mode) != limits.mode or echo.get("dof", limits.dof) != limits.dof):
            raise ValueError("control_interface 回显与底盘协议不匹配")
        if type(frame.get("seq")) is not int or frame["seq"] < 0 or "gripper" in frame:
            raise ValueError("无效序号或夹爪字段")
        stamp = frame.get("stamp_ms")
        if type(stamp) is not int or stamp <= self._barrier:
            raise ValueError("启动或恢复前的指令")
        obs = frame.get("obs_stamp_ms")
        if type(obs) is not int or obs > stamp:
            raise ValueError("观测时间缺失、无效或晚于指令")
        # ControlSink bounds the shaped values. A malformed *raw* request must
        # never become a valid one just because the first step is small.
        values = frame.get("values")
        if not isinstance(values, list) or len(values) != 6:
            raise ValueError("需要六轴 twist")
        for axis, value, lo, hi in zip(limits.joint_names, values, limits.lower, limits.upper):
            if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
                raise ValueError(f"{axis} 无效或超过 [{lo}, {hi}]")

    def _accept(self, values, gripper):
        if self._settings["dry_run"]:
            self._simulated += 1
        elif not any(values):
            if not self._brake():
                raise RuntimeError(self._fault)
        else:
            self._check_ready()
            # CheckMode can cross the *previous* output's deadline while the
            # timer is waiting for our lock. Don't let submit replace that lease.
            if self._expires_ms is not None and time.monotonic() * 1000 >= self._expires_ms:
                if not self._brake():
                    raise RuntimeError(self._fault)
                raise _Cancelled("运控检查期间上一帧已过期，先停车")
            frame = self._frame
            now = int(time.time() * 1000)
            if not (0 <= now - frame["stamp_ms"] < frame["ttl_ms"]
                    and 0 <= now - frame["obs_stamp_ms"] < LEASE_MS):
                raise RuntimeError("运控检查后指令或观测已过期")
            if self._interrupt.is_set():
                raise _Cancelled("运控检查期间被中断")
            self._stop_due = True  # A transport failure can mean an uncertain send.
            ret = self._sdk[0].Move(values[0], 0., values[5])
            if type(ret) is not int or ret != 0:
                raise RuntimeError(f"Move 返回 {ret}")
            self._sent += 1  # _CallNoReply confirms a local send only.
        self._output = values
