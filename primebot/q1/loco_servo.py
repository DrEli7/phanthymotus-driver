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
# Allow a frame that triggers a stop to return the result of DELETE as well.
# Only the original packet lease can authorise publishing a nonzero velocity.
IPC_TIMEOUT = 4.
CONFIRM_TTL = 120
INTERFACE = {
    "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
    "frame": "base_link", "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
    "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
    "limits": {"lower": [-X, -Y, 0, 0, 0, -W], "upper": [X, Y, 0, 0, 0, W],
               # Inherited loco software thresholds, not a measured gait deadband.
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
                             for x in topics) or len(set(topics)) != 1:
        raise ValueError("请连接唯一的绝对 control/velocity 话题")
    return topics[0]


def check_deadband(values):
    for axis, value in zip(CONTRACT.joint_names, values):
        if 0 < abs(value) < MIN:
            raise ValueError(f"{axis} 非零幅度不得小于 {MIN:g}")


class TwistGate:
    """The only source/sequence arbiter. Preserve its monotonic lease through IPC."""

    def __init__(self):
        self.sink = ControlSink(CONTRACT, lambda *_: None, require_observation=True,
                                future_tolerance_ms=0, reject_raw_bounds=True, min_stamp_ms=math.ceil(time.time() * 1000),
                                max_ttl_ms=WATCHDOG_MS, require_live_lease=True, hold_on_command_expiry=True)
        self.condition = threading.Condition()
        self.cancelled = threading.Event()
        self.pending = None
        self.holder = None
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

    def validate(self, message):
        if not isinstance(message, dict) or "gripper" in message:
            raise ValueError("需要底盘控制对象")
        rejected = self.sink.validate(message, record_rejection=True)
        if rejected is not None:
            self.last = {"verdict": rejected.verdict.value, "reason": rejected.reason}
            return False
        check_deadband(message["values"])
        echo = message.get("control_interface", {})
        if not isinstance(echo, dict) or echo.get("control_interface", INTERFACE["control_interface"]) != INTERFACE["control_interface"]:
            raise ValueError("上游控制描述与 Q1 不一致")
        for fields in (message, echo, message.get("header", {})):
            if not isinstance(fields, dict):
                raise ValueError("速度帧头无效")
            if (fields.get("frame_id", "base_link") != "base_link"
                    or fields.get("format", "control/velocity") != "control/velocity"
                    or any(fields.get(k, INTERFACE[k]) != INTERFACE[k] for k in
                           ("mode", "dof", "joint_names", "frame", "units"))):
                raise ValueError("仅接收 base_link 机身系、m/s 和 rad/s 的底盘速度")
        source = message["source"].strip()
        priority = message.get("priority", 0)
        if type(priority) not in (float, int) or not math.isfinite(priority):
            raise ValueError("优先级无效")
        if message["seq"] < 0 or not source:
            raise ValueError("缺少来源或有效序号")
        if source.endswith("_head"):
            raise ValueError("不能使用 Navi 头部速度帧")
        return True

    def braking(self, message):
        return not any(message["values"]) or any(old and old * new <= 0
                                                 for old, new in zip(self.values, message["values"]))

    def enqueue(self, message):
        if not self.validate(message):
            return
        # validate() deliberately doesn't arbitrate. Protect the one waiting
        # slot using the last *applied* source's watchdog window, including
        # when that source lowers its own priority on the braking frame.
        source, priority = message["source"], int(message.get("priority", 0))
        if self.holder:
            owner, level, until_ms = self.holder
            if source != owner and priority < level and int(time.monotonic() * 1000) <= until_ms:
                self.last = {"verdict": "dropped", "reason": "低优先级帧不能占用待发指令位置"}
                return
        previous = self.pending
        if previous and self.sink.validate(previous) is None:
            if source == previous["source"]:
                if message["seq"] <= previous["seq"]:
                    return
            elif priority < int(previous.get("priority", 0)):
                return
            if self.braking(previous) and any(message["values"]):
                return
        self.pending = message
        self.condition.notify()

    def submit(self, message):
        self.tick()
        if not self.validate(message):
            return None
        now = time.monotonic()
        # Admission only. Never scale an already clamped vector a second time.
        if now < self.next_step and any(abs(new) > abs(old) for old, new in zip(self.values, message["values"])):
            if not self.braking(message):
                self.last = {"verdict": "dropped", "reason": "速度步进频率超过 20 Hz"}
                return None
            # A mixed overspeed/stop must never suppress the stop.
            message = dict(message, values=ZERO)
        result = self.sink.submit(message)
        self.last = {"verdict": result.verdict.value, "reason": result.reason,
                     "source": message.get("source"), "seq": message["seq"]}
        if not result.applied:
            return None
        self.holder = (message["source"], int(message.get("priority", 0)),
                       int(time.monotonic() * 1000) + CONTRACT.watchdog_ms)
        # A reversal may clamp to a small residual of the *old* sign. Brake
        # that axis before reversing and rebase to the actual outgoing vector.
        values = tuple(0. if v * desired <= 0 or abs(v) < MIN else v
                       for v, desired in zip(result.values, message["values"]))
        self.next_step = now + 1 / INTERFACE["rate"]["max_hz"]
        if values != result.values:
            self.last.update(verdict="clamped", reason="反向或小于机型死区的残差归零")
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
        self.settings = {}
        self.confirmations = {}

    def get_tool(self):
        schema = action_schema({"info": ([], "查看空跑、控制源、限速、反馈与停车状态"),
                                "pause": ([], "停车并暂停消费速度帧")}, {})
        schema["properties"]["action"]["enum"] += ["config", "start", "stop", "resume"]
        schema.update({"x-resource": list(CONTRACT.resources), "x-is-dangerous": True,
                       "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                                   "on_interrupt_all": {"action": "pause"}}})
        card = tool(self.PREFIX, "actuator", "启元 Q1 探索版底盘速度伺服，连接 Navi，默认空跑。",
                    schema, topic_in=[{"format": "control/velocity",
                                       "desc": "单路机身速度，前进、左移为 m/s，左转为 rad/s"}])
        card["configSchema"] = {"type": "object", "properties": {
            "dry_run": {"type": "boolean", "scope": "instance", "default": True, "title": "仅空跑（下次启动生效）"},
            "confirm": {"type": "boolean", "scope": "instance", "default": False, "title": "确认已获得本次实机运动授权"},
            "confirmation_id": {"type": "string", "scope": "instance", "title": "本次实机确认编号（空跑留空）",
                                "description": "获得现场授权后，从本卡详情的描述中复制。仅在两分钟内启动一次有效。"},
        }}
        return card

    def start(self):
        # Registration alone must not even subscribe.
        pass

    def stop(self):
        self._cancel_frames()
        with self.lock:
            self.shutdown = True
            self._close("idle")

    def _status(self, instance=""):
        live = self.token is not None and self.state == "running"
        description = "启元 Q1 探索版底盘速度伺服，默认空跑。"
        code = None
        if self.allow_live and instance and not self.shutdown and not self.gate and not self.token:
            now = time.monotonic()
            self.confirmations = {k: v for k, v in self.confirmations.items() if now < v[1]}
            if instance not in self.confirmations:
                self.confirmations[instance] = uuid4().hex[:12], now + CONFIRM_TTL
            code, expiry = self.confirmations[instance]
            description += f" 本卡本次实机确认编号 {code}，剩余 {math.ceil(expiry-now)} 秒。编号不能替代现场授权。"
        gate = self.gate
        if gate:
            with gate.condition:
                last, target, stats = gate.last.copy(), list(gate.values), gate.sink.stats()
        else:
            last, target, stats = {}, list(ZERO), {}
        return {"state": self.state, "input_topic": self.topic, "control_interface": deepcopy(INTERFACE),
                "description": description, "confirmation_id": code, "allow_live": self.allow_live,
                "dry_run": not live, "live_session_reserved": self.token is not None,
                "last_command": last, "target": target, "sink": stats, "vendor": self.vendor}

    def _confirmed(self, instance, code):
        expected, expiry = self.confirmations.get(instance, (None, 0.))
        return bool(self.allow_live and code and code == expected and time.monotonic() < expiry)

    def _config(self, instance, args):
        # Core pushes this both on save and before start/pause/resume. Only a
        # start can consume a confirmation. Config must never prevent a pause.
        dry, confirm, code = args.get("dry_run", True), args.get("confirm", False), args.get("confirmation_id", "")
        self.settings[instance] = None
        if type(dry) is not bool or type(confirm) is not bool or not isinstance(code, str):
            return {"state": "error", "message": "请使用布尔值 dry_run、confirm 和文本确认编号"}
        self.settings[instance] = dry, confirm, code
        valid = not dry and confirm and self._confirmed(instance, code)
        return {"state": "configured", "dry_run": dry, "confirm": confirm, "confirmation_valid": valid,
                "message": "仅保存下次启动设置，不改变本次运行状态"}

    def _request(self, action, **payload):
        try:
            options = {"cancelled": self.gate.cancelled} if action == "frame" else {}
            self.vendor = self.link.request("servo", (self.token, action, payload), IPC_TIMEOUT, **options)
        except Exception as exc:
            self.vendor = {"state": "unknown", "message": f"厂家通信异常 {exc}"}
        if self.vendor.get("ok") is not True:
            self.state = "error"
            if self.gate:
                with self.gate.condition:
                    self.gate.rebase()
                    self.gate.pending = None
                    self.gate.condition.notify()
            return False
        return True

    def _receive(self, gate, data):
        # The Core executor never takes the IPC/dispatch lock. At most one
        # packet can wait while the vendor is busy. Preserve pending brakes.
        with gate.condition:
            if gate.cancelled.is_set() or self.gate is not gate or self.state != "running":
                return
            try:
                if len(data) > 8192:
                    raise ValueError("速度帧过大")
                message = json.loads(data)
                if not self.token:
                    gate.submit(message)
                    return
                gate.enqueue(message)
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                gate.last = {"verdict": "rejected", "reason": str(exc)}
                return

    def _forward(self, gate):
        while True:
            with gate.condition:
                while self.gate is gate and self.state == "running" and gate.pending is None:
                    gate.condition.wait()
                if self.gate is not gate or self.state != "running":
                    return
            with self.lock:
                if gate.cancelled.is_set() or self.gate is not gate or self.state != "running":
                    return
                with gate.condition:
                    message, gate.pending = gate.pending, None
                    # Recheck sequence, remaining TTL and observation age at
                    # dequeue. Superseded frames never advance the slew baseline.
                    deadline = gate.submit(message)
                    if deadline is None:
                        continue
                    values = gate.values
                if not self._request("frame", values=values, expires=deadline,
                                     source=message["source"], seq=message["seq"]):
                    return
                if self.vendor.get("state") == "priming":
                    with gate.condition:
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
                with gate.condition:
                    if self.gate is gate:
                        gate.tick()

            node.create_timer(.02, tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.ros.executor_core.add_node(node)
            self.node = node
        except Exception:
            node.destroy_node()
            raise

    def _cancel_frames(self):
        # A pause can arrive while a frame is waiting for the shared vendor
        # pipe. Invalidate it before waiting for the dispatch lock.
        gate = self.gate
        if gate:
            gate.cancelled.set()

    def _close(self, state):
        self.confirmations.clear()
        self.settings.clear()
        if self.gate:
            gate = self.gate
            with gate.condition:
                self.gate = gate.pending = None
                gate.condition.notify()
        if self.token:
            if self._request("close"):
                if self.vendor.get("state") == "stopping":
                    self.after_stop, state = state, "stopping"
                elif self.vendor.get("state") == "idle":
                    self.token = None
                else:
                    state = "error"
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
        if action in ("pause", "stop"):
            self._cancel_frames()
        with self.lock:
            instance = args.get("instance_id", "")
            if action in ("pause", "stop"):
                return self._close("paused" if action == "pause" and self.topic else "idle")
            if not isinstance(instance, str):
                return {"state": "error", "message": "实例编号无效"}
            if action == "config":
                return self._config(instance, args)
            if action in ("info", self.PREFIX):
                if self.token:
                    if self._request("info") and self.state == "stopping" and self.vendor.get("state") == "idle":
                        self.token, self.state = None, self.after_stop
                        if self.state == "idle":
                            self.topic = None
                return self._status(instance)
            if action == "resume":
                if self.state != "paused":
                    return {"state": "error", "message": "未暂停"}
                # A resume never grants physical motion. Live operation requires a new explicit start.
                args = {"input_topic": self.topic}
            elif action != "start":
                return None
            if self.shutdown or self.gate or self.node or self.token:
                return {"state": "error", "message": "请先停止现有会话，并核对停车状态"}
            settings = self.settings.pop(instance, (True, False, "")) if action == "start" else (True, False, "")
            dry, confirm, code = settings or (True, False, "")
            valid = confirm and self._confirmed(instance, code)
            self.confirmations.clear()
            if settings is None or any(k in args for k in ("dry_run", "confirm", "confirmation_id")):
                return {"state": "error", "message": "请通过画布实例 config 保存启动参数"}
            if not dry and not valid:
                return {"state": "error", "message": "实机需要部署和现场授权、confirm=true 及本卡详情中的有效确认编号"}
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
                    return {**self._status(), "state": "error", "message": failure.get("message", "厂家连接未就绪"),
                            "vendor": failure}
            # Include the entire activation millisecond in the discarded window.
            gate.sink.rearm(min_stamp_ms=int(time.time() * 1000) + 1)
            self.gate, self.topic, self.state = gate, topic, "running"
            if self.token:
                try:
                    threading.Thread(target=self._forward, args=(gate,), name="q1_servo_ipc", daemon=True).start()
                except Exception as exc:
                    self._cancel_frames()
                    self.topic = None
                    return {**self._close("error"), "state": "error", "message": f"启动速度转发线程失败 {exc}"}
            return self._status()
