"""Canvas-facing Q1 twist subscriber. All physical I/O stays in the vendor process."""
from copy import deepcopy
import json
import math
import re
import threading
import time
from uuid import uuid4

from common.control import ControlSink, parse_descriptor
from common.vendor_runtime import action_schema, tool
from loco import FIELDS, MAX_YAW_DEG_S, MIN_YAW_DEG_S

# Q1 Explorer manual §2.3, standing dimensions 88 × 39 × 18 cm.
# The static rectangle does not account for sway, swing or accessories.
X, Y, W = FIELDS["vx"][2], FIELDS["vy"][2], math.radians(MAX_YAW_DEG_S)
MIN = round(math.radians(MIN_YAW_DEG_S), 12)
ZERO = (0.,) * 6
WATCHDOG_MS = 300
INTERFACE = {
    "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
    "frame": "base_link", "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
    "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
    "limits": {"lower": [-X, -Y, 0, 0, 0, -W], "upper": [X, Y, 0, 0, 0, W],
               "min_magnitude": [MIN, MIN, 0, 0, 0, MIN],
               # One minimum increment per update, a software policy, not measured acceleration.
               "max_delta_per_step": [MIN] * 6, "zero_immediate": True},
    "rate": {"max_hz": 20, "expected_hz": 10, "watchdog_ms": WATCHDOG_MS,
             "max_command_ttl_ms": WATCHDOG_MS, "max_obs_age_ms": 500},
    "footprint": {"half_width": .195, "half_length": .09, "source": "estimate"},
    "force_torque": None,
    "groups": [{"name": "base", "offset": 0, "count": 6, "resource": "base"}],
}
CONTRACT = parse_descriptor(INTERFACE)


def input_topic(args):
    topics = args.get("input_topics", [])
    if not isinstance(topics, list) or len(topics) > 1:
        raise ValueError("只允许连接一路 control/velocity")
    if "input_topic" in args:
        topics = [*topics, args["input_topic"]]
    if not topics or not all(isinstance(x, str) and re.fullmatch(r"(/[a-zA-Z_]\w*)+", x, re.ASCII)
                             and "camera_rgb" not in x.split("/") for x in topics) or len(set(topics)) != 1:
        raise ValueError("请连接唯一的绝对 control/velocity 话题")
    return topics[0]


def validate_values(values):
    # The baseline ControlSink checks bounds *after* clamping. Never turn an
    # out-of-range request into a valid step, nor raise a small request to a gait.
    if not isinstance(values, (list, tuple)) or len(values) != 6:
        raise ValueError("需要六轴 twist")
    for axis, value, upper in zip(CONTRACT.joint_names, values, CONTRACT.upper):
        if type(value) not in (int, float) or not -upper <= value <= upper or 0 < abs(value) < MIN:
            raise ValueError(f"{axis} 必须为零或绝对值在 [{MIN:g}, {upper:g}] 内，锁定轴仅允许零")


class TwistGate:
    """The only source/sequence arbiter. Preserve its monotonic lease through IPC."""

    def __init__(self):
        self.ready_ms = math.ceil(time.time() * 1000)
        self.sink = ControlSink(CONTRACT, lambda *_: None, require_observation=True,
                                future_tolerance_ms=0, min_stamp_ms=self.ready_ms,
                                max_ttl_ms=WATCHDOG_MS, require_live_lease=True, hold_on_command_expiry=True)
        self.rebase()
        self.last = {}
        self.next_step = 0.

    def rebase(self, values=ZERO):
        self.values = values
        self.sink.rebase(values)

    def tick(self):
        outcome = self.sink.tick()
        if outcome is not None:
            self.rebase()
            self.last = {"verdict": outcome.verdict.value, "reason": outcome.reason}

    def submit(self, message):
        self.tick()
        if not isinstance(message, dict) or "gripper" in message:
            raise ValueError("需要底盘控制对象")
        validate_values(message.get("values"))
        if message.get("frame", "base_link") != "base_link" or message.get("units", INTERFACE["units"]) != INTERFACE["units"]:
            raise ValueError("速度必须使用 base_link 机身系、m/s 和 rad/s")
        echo = message.get("control_interface", {})
        if not isinstance(echo, dict) or any(echo.get(k, INTERFACE[k]) != INTERFACE[k] for k in
                                              ("control_interface", "mode", "dof", "joint_names", "frame", "units")):
            raise ValueError("上游控制描述与 Q1 不一致")
        if type(message.get("seq")) is not int or message["seq"] < 0 or not str(message.get("source", "")).strip():
            raise ValueError("缺少来源或有效序号")
        if type(message.get("stamp_ms")) in (int, float) and message["stamp_ms"] < self.ready_ms:
            raise ValueError("速度帧早于本次就绪时间")
        result = self.sink.submit(message)
        self.last = {"verdict": result.verdict.value, "reason": result.reason,
                     "source": message.get("source"), "seq": message["seq"]}
        if not result.applied:
            return None
        # A reversal may clamp to a small residual of the *old* sign. Brake
        # that axis before reversing and rebase to the actual outgoing vector.
        values = tuple(0. if v * desired <= 0 or abs(v) < MIN else v
                       for v, desired in zip(result.values, message["values"]))
        now = time.monotonic()
        if now < self.next_step:
            values = tuple(0. if not v or old * v <= 0 else min((old, v), key=abs)
                           for old, v in zip(self.values, values))
        else:
            self.next_step = now + 1 / INTERFACE["rate"]["max_hz"]
        if values != result.values:
            self.last.update(verdict="clamped", reason="反向、过小或过快的速度步进已受限")
        self.rebase(values)
        return result.expires_at_ms / 1000


class LocoServoCard:
    PREFIX = "loco_servo"

    def __init__(self, ros, link, allow_live):
        self.ros, self.link = ros, link
        self.allow_live = allow_live is True
        self.lock = threading.RLock()
        self.topic = self.node = self.gate = self.token = None
        self.state = "idle"
        self.vendor = {}
        self.after_stop = "idle"
        self.shutdown = False

    def get_tool(self):
        schema = action_schema({"info": ([], "查看空跑、控制源、限速、反馈与停车状态"),
                                "pause": ([], "停车并暂停消费速度帧")}, {})
        schema["properties"]["action"]["enum"] += ["start", "stop", "resume"]
        schema.update({"x-resource": list(CONTRACT.resources), "x-is-dangerous": True,
                       "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                                   "on_interrupt_all": {"action": "pause"}}})
        card = tool(self.PREFIX, "actuator", "启元 Q1 探索版底盘速度伺服，连接 Navi，默认空跑。",
                    schema, topic_in=[{"format": "control/velocity",
                                       "desc": "单路机身速度，前进、左移为 m/s，左转为 rad/s"}])
        card["configSchema"] = {"type": "object", "properties": {
            "dry_run": {"type": "boolean", "scope": "instance", "default": True, "title": "仅空跑（下次启动生效）"},
            "confirm": {"type": "boolean", "scope": "instance", "default": False, "title": "确认已获得本次实机运动授权"},
        }}
        return card

    def start(self):
        # Registration alone must not even subscribe.
        pass

    def stop(self):
        with self.lock:
            self.shutdown = True
            self._close("idle")

    def _status(self):
        return {"state": self.state, "input_topic": self.topic, "control_interface": deepcopy(INTERFACE),
                "dry_run": self.token is None, "allow_live": self.allow_live,
                "last_command": self.gate.last if self.gate else {},
                "target": list(self.gate.values if self.gate else ZERO),
                "sink": self.gate.sink.stats() if self.gate else {}, "vendor": self.vendor}

    def _request(self, action, **payload):
        try:
            self.vendor = self.link.request("servo", (self.token, action, payload), .3)
        except Exception as exc:
            self.vendor = {"state": "unknown", "message": f"厂家通信异常 {exc}"}
        if self.vendor.get("ok") is not True:
            self.state = "error"
            return False
        return True

    def _receive(self, gate, data):
        with self.lock:
            if self.gate is not gate or self.state != "running":
                return
            try:
                if len(data) > 8192:
                    raise ValueError("速度帧过大")
                deadline = gate.submit(json.loads(data))
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                gate.last = {"verdict": "rejected", "reason": str(exc)}
                return
            if self.token and deadline is not None:
                if not self._request("frame", values=gate.values, expires=deadline,
                                     source=gate.last["source"], seq=gate.last["seq"]):
                    gate.rebase()
                elif self.vendor["state"] == "priming":
                    gate.rebase()

    def _subscribe(self, topic, gate):
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        node = self.ros.rclpy.create_node("primebot_q1_servo", context=self.ros.ctx_core,
                                         start_parameter_services=False)
        try:
            types = dict(node.get_topic_names_and_types()).get(topic, [])
            if set(types) - {"std_msgs/msg/String"}:
                raise ValueError(f"{topic} 已绑定非 String 话题")
            node.create_subscription(String, topic, lambda msg: self._receive(gate, msg.data),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

            def tick():
                with self.lock:
                    if self.gate is gate:
                        gate.tick()

            node.create_timer(.02, tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.ros.executor_core.add_node(node)
            self.node = node
        except Exception:
            node.destroy_node()
            raise

    def _close(self, state):
        self.gate = None
        if self.token:
            if self._request("close"):
                if self.vendor.get("state") == "stopping":
                    self.after_stop, state = state, "stopping"
                else:
                    self.token = None
            else:
                state = "error"
        if self.node:
            node, self.node = self.node, None
            self.ros.executor_core.remove_node(node)
            node.destroy_node()
        self.state = state
        if state == "idle":
            self.topic = None
        return self._status()

    def dispatch(self, action, args):
        with self.lock:
            if action in ("info", self.PREFIX):
                if self.token:
                    if self._request("info") and self.state == "stopping" and self.vendor.get("state") == "idle":
                        self.token, self.state = None, self.after_stop
                        if self.state == "idle":
                            self.topic = None
                return self._status()
            if action in ("pause", "stop"):
                return self._close("paused" if action == "pause" and self.topic else "idle")
            if action == "resume":
                if self.state != "paused":
                    return {"state": "error", "message": "未暂停"}
                # A resume never grants physical motion. Live operation requires a new explicit start.
                args = {"input_topic": self.topic}
            elif action != "start":
                return None
            if self.shutdown or self.node or self.token:
                return {"state": "error", "message": "请先停止现有会话，并核对停车状态"}
            dry, confirm = args.get("dry_run", True), args.get("confirm", False)
            if type(dry) is not bool or type(confirm) is not bool or (not dry and not (confirm and self.allow_live)):
                return {"state": "error", "message": "实机需要部署授权和布尔值 dry_run=false、confirm=true"}
            if getattr(self.ros, "executor_core", None) is None or getattr(self.ros, "ctx_core", None) is None:
                return {"state": "error", "message": "Core ROS 2 未就绪"}
            try:
                topic = input_topic(args)
                gate = TwistGate()
                self._subscribe(topic, gate)
            except Exception as exc:
                return {"state": "error", "message": str(exc)}
            self.vendor = {}
            if not dry:
                self.token = uuid4().hex
                if not self._request("open"):
                    failure = self.vendor
                    if failure.get("state") != "unknown":
                        self.token = None
                    self._close("error")
                    return {"state": "error", "message": failure.get("message", "厂家连接未就绪"),
                            "vendor": failure}
                # Discard any preflight callback queued while the native status RPC was pending.
                gate.ready_ms = math.ceil(time.time() * 1000)
            self.gate, self.topic, self.state = gate, topic, "running"
            return self._status()
