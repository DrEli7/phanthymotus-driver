"""Exercise the real bundle, command callback, ControlSink and raw DDS taps.

Run from the driver root with python3 -m pytest unitree/go2/tests.
All ROS and Unitree entry points are replaced before importing main.
"""

import importlib
import json
import queue
import sys
import threading
import time
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS
from unittest.mock import Mock, call

import pytest
import yaml

from common import logsafe
from common.control import sink


ROOT = Path(__file__).resolve().parents[1]
TOPIC = "/actucore/navi/cmd"


class Node:
    def __init__(self, name):
        self.name = name
        self.closed = False

    def create_subscription(self, kind, topic, callback, depth):
        assert depth == 1
        self.callback = callback

    def get_logger(self):
        return Mock()

    def create_publisher(self, *args):
        return Mock()

    def destroy_node(self):
        self.closed = True


def bundle(m, **overrides):
    plugins = {key: {"enabled": True} for key in ("state", "loco", "motion_switcher", "obstacles_avoid")}
    plugins.update(overrides)
    return m.Go2DeviceBundle({"plugins": plugins}, "go2", Mock(), Mock())


@pytest.fixture()
def rig(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT))
    for module in ("rclpy", "rclpy.executors", "rclpy.node", "rclpy.qos", "std_msgs",
                   "std_msgs.msg", "audio_msgs", "audio_msgs.msg", "unitree_sdk2py",
                   "unitree_sdk2py.core", "unitree_sdk2py.core.channel",
                   "unitree_sdk2py.idl.unitree_go.msg.dds_"):
        monkeypatch.setitem(sys.modules, module, ModuleType(module))
    sys.modules["rclpy.node"].Node = Node
    qos = sys.modules["rclpy.qos"]
    qos.QoSProfile = NS
    qos.ReliabilityPolicy = qos.HistoryPolicy = qos.DurabilityPolicy = Mock()
    sys.modules["std_msgs.msg"].String = NS
    sys.modules["audio_msgs.msg"].AudioChunk = NS
    channel = sys.modules["unitree_sdk2py.core.channel"]
    channel.ChannelFactoryInitialize = channel.ChannelSubscriber = Mock()
    dds = sys.modules["unitree_sdk2py.idl.unitree_go.msg.dds_"]
    dds.LowState_ = dds.SportModeState_ = object
    monkeypatch.setattr(logsafe, "install", Mock())
    modules = ("main", "device", "rpc_proxy", "servo_feedback", "loco_servo")
    for module in modules:
        monkeypatch.delitem(sys.modules, module, raising=False)
    main, device, proxy, feedback, servo = map(importlib.import_module, modules)
    clock = NS(t=100000, time=lambda: clock.t / 1000, monotonic=lambda: clock.t / 1000)
    for module in (device, servo, feedback, sink):
        monkeypatch.setattr(module, "time", clock)
    sdk = Mock()
    sdk.Move.return_value = sdk.StopMove.return_value = 0
    mode = Mock()
    mode.CheckMode.return_value = (0, {"form": "0", "name": "mcf"})
    monkeypatch.setattr(servo, "_clients", Mock(return_value=(sdk, mode)))
    monkeypatch.setattr(servo.LocoServo, "_watch", lambda *args: None)
    app = bundle(main)
    app._rpc_proxy.StopMove.return_value = app._rpc_proxy.Move.return_value = 0
    card = app._servo
    nodes = {p._node.name: p._node for p in app._plugins if isinstance(getattr(p, "_node", None), Node)}
    r = NS(clock=clock, main=main, device=device, proxy=proxy, module=servo, app=app, card=card,
           sdk=sdk, mode=mode, nodes=nodes, seq=0, stamp=0)
    r.dispatch = lambda action, **args: app.dispatch("loco_servo", {"action": action, **args})
    r.info = lambda: r.dispatch("info")
    try:
        yield r
    finally:
        card.stop()
        for module in modules:
            sys.modules.pop(module, None)


def sample(r, *, soc=90, remote=None, stamp=None, **changes):
    r.stamp += 1
    n = r.stamp if stamp is None else stamp
    common = {"error_code": 100, "mode": 0, "gait_type": 0, "progress": 0.,
              "imu_state": NS(gyroscope=[0., 0., 0.]),
              "stamp": NS(sec=1, nanosec=n), "velocity": [0., 0., 0.], "yaw_speed": 0.}
    # These are the same callbacks registered with ChannelSubscriber. Skip
    # only the unrelated outbound ROS relays, not the raw data consumption.
    sport = r.nodes["go2_loco_state"]
    sport._last_pub_time = r.clock.monotonic()
    sport._on_state(NS(**{**common, **changes}))
    low = r.nodes["go2_low_state"]
    low._last_bms_time = low._last_imu_time = low._last_joints_time = low._last_remote_time = r.clock.monotonic()
    low._on_state(NS(tick=n, bms_state=NS(soc=soc),
                     wireless_remote=bytearray(40) if remote is None else remote))


def live(r, **args):
    sample(r)
    sample(r)
    result = r.dispatch("start", dry_run=False, input_topic=TOPIC, **args)
    assert result["state"] == "ready", result


def send(r, vx=.3, wz=0., node=None, **changes):
    r.seq += 1
    r.clock.t += 4
    frame = dict(schema="motus.control/1", dof=6, mode="twist", source="mcp__actucore__navi",
                 priority=50, stamp_ms=r.clock.t, obs_stamp_ms=r.clock.t, seq=r.seq,
                 ttl_ms=300, values=[vx, 0, 0, 0, 0, wz])
    frame.update(changes)
    if changes.get("obs_stamp_ms") == "missing":
        del frame["obs_stamp_ms"]
    (node or r.card._node).callback(NS(data=json.dumps(frame)))


def test_registration_defaults_and_disabled(rig):
    r = rig
    cfg = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]
    assert cfg["loco_servo"] == {"enabled": True, "dry_run": True, "rotate_only": False}
    assert "loco_servo" in {t["name"] for t in yaml.safe_load((ROOT / "driver.yaml").read_text())["cards"]}
    assert "COPY loco_servo.py servo_feedback.py /work/" in (ROOT / "Dockerfile").read_text()
    for app in (r.app, bundle(r.main, loco_servo=cfg["loco_servo"])):
        tools = [t for t in app.get_all_tools() if t["name"] == "loco_servo"]
        assert len(tools) == 1
        tool = tools[0]
        assert tool["topic_in"][0]["format"] == "control/velocity"
        assert list(tool["inputSchema"]["x-action-params"]) == ["pause"]
        assert tool["configSchema"]["properties"]["dry_run"]["default"] is True
    for key in ("loco_servo", "loco", "state", "motion_switcher"):
        assert bundle(r.main, **{key: {"enabled": False}})._servo is None
    r.app.start_all()
    assert r.info()["state"] == "idle"
    assert r.dispatch("start", input_topics=[TOPIC])["control_interface"]["dry_run"] is True
    send(r)
    assert r.info()["dry_run_commands"] == 1
    r.app.stop_all()
    r.module._clients.assert_not_called()
    assert not r.app._rpc_proxy.mock_calls


@pytest.mark.parametrize("args", [
    {}, {"input_topic": ""}, {"input_topics": [TOPIC, "/other"]},
    {"input_topic": TOPIC, "input_topics": ["/other"]}, {"input_topics": TOPIC},
    {"input_topic": TOPIC, "dry_run": "false"},
    {"input_topic": TOPIC, "require_standing": False},
    {"input_topic": TOPIC, "config": {"dry_run": True}, "dry_run": False},
])
def test_bad_start(rig, args):
    assert rig.dispatch("start", **args)["state"] == "error"
    assert rig.info()["state"] == "idle" and not rig.sdk.mock_calls


@pytest.mark.parametrize("change", [
    {"values": [12, 0, 0, 0, 0, 0]}, {"values": [0, .01, 0, 0, 0, 0]},
    {"values": [0, 0, 0, 0, 0, 1.1]}, {"values": [True, 0, 0, 0, 0, 0]},
    {"values": [float("nan"), 0, 0, 0, 0, 0]}, {"stamp_ms": 160004, "obs_stamp_ms": 160004},
    {"stamp_ms": 100000}, {"obs_stamp_ms": "missing"}, {"obs_stamp_ms": 99504},
    {"source": "mcp__actucore__navi_head"}, {"ttl_ms": 501}, {"seq": -1}, {"seq": False},
    {"gripper": 1}, {"mode": "pose"}, {"schema": "other"}, {"dof": 5},
])
def test_bad_frame_cannot_be_step_limited_into_a_move(rig, change):
    live(rig)
    send(rig, **change)
    assert rig.info()["refused"] == 1
    assert not rig.sdk.mock_calls


@pytest.mark.parametrize("change", [
    {"frame": "map"}, {"frame": None}, {"units": {"angular": "deg/s"}},
    {"control_interface": {"frame": "map"}},
    {"control_interface": {"units": {"linear": "cm/s"}}},
    {"control_interface": {"units": {"angular": "deg/s"}}},
    {"control_interface": {"units": {"time": "ms"}}},
    {"control_interface": {"units": "rad/s"}},
    {"control_interface": {"joint_names": ["vy", "vx", "vz", "wx", "wy", "wz"]}},
    {"control_interface": {"mode": "joint_velocity"}},
    {"control_interface": None},
])
def test_contradictory_twist_metadata(rig, change):
    r = rig
    live(r)
    send(r, **change)
    assert not r.sdk.mock_calls
    assert r.info()["last_command"]["verdict"] == "REJECTED"


def test_core_full_minimal_and_no_echo(rig):
    r = rig
    live(r)
    desc = r.info()["control_interface"]
    minimal = {k: desc[k] for k in ("control_interface", "mode", "dof", "joint_names")}
    send(r, control_interface=desc)
    send(r, control_interface=minimal)
    send(r)
    send(r, frame="base_link", units={"linear": "m/s", "angular": "rad/s"})
    assert r.sdk.Move.call_count == 4 and r.info()["refused"] == 0


@pytest.mark.parametrize("ttl,late,stop_ret", [(200, 0, 0), (200, 1, 0), (200, 1, 3104), (300, 25, 3104)])
def test_expired_previous_lease_before_next_timer(rig, ttl, late, stop_ret):
    r = rig
    live(r)
    send(r, ttl_ms=ttl)
    r.sdk.StopMove.return_value = stop_ret
    r.clock.t += ttl + late - 4  # send advances another 4 ms
    send(r)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["stop_pending"] is bool(stop_ret)
    send(r, vx=.6)
    assert r.sdk.Move.call_count == (1 if stop_ret else 2)
    assert r.sdk.Move.call_args == call(.25, 0., 0.)


def test_previous_lease_expires_inside_mode_check(rig):
    r = rig
    live(r)
    send(r, ttl_ms=200)
    r.clock.t += 185
    def delayed_check():
        r.clock.t += 15
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = delayed_check
    send(r, vx=.6)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["last_command"]["verdict"] == "DROPPED"
    send(r, vx=.6)
    assert r.sdk.mock_calls[-1] == call.Move(.25, 0., 0.)


def test_step_and_zero_axes_and_full_stop(rig):
    r = rig
    live(r)
    send(r, .6, 1.)
    send(r, .6, 1.)
    send(r, 0., .4)
    send(r, .6, 0.)
    send(r, 0., 0.)
    send(r, .6, -1.)
    assert r.sdk.mock_calls == [call.Move(.25, 0., .2), call.Move(.5, 0., .4),
                                call.Move(0., 0., .4), call.Move(.25, 0., 0.),
                                call.StopMove(), call.Move(.25, 0., -.2)]
    assert r.info()["move_sent"] == 5


def test_expiry_rebases_and_latches_failed_stop(rig):
    r = rig
    live(r)
    send(r)
    r.clock.t += 325
    r.sdk.StopMove.return_value = 3104
    r.card._tick()
    send(r)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["stop_pending"] is True
    for verb in ("pause", "resume", "start"):
        assert r.dispatch(verb)["state"] == "error"
    assert r.app.dispatch("loco", {"action": "move"})["state"] == "error"
    assert r.dispatch("stop")["state"] == "error"
    r.sdk.StopMove.return_value = 0
    assert r.dispatch("stop") == {"state": "idle"}
    live(r)
    send(r)
    assert r.sdk.mock_calls[-1] == call.Move(.25, 0., 0.)


def test_watchdog_and_zero_brake_once(rig):
    r = rig
    live(r)
    send(r, obs_stamp_ms=r.clock.t - 480)
    r.clock.t += 20
    r.card._tick()
    assert r.sdk.mock_calls[-1] == call.StopMove()
    send(r)
    r.sdk.StopMove.side_effect = ValueError("RPC disconnected")
    send(r, 0)
    assert r.info()["stop_pending"]
    assert r.sdk.StopMove.call_count == 2
    send(r)
    assert r.sdk.Move.call_count == 2


def test_pause_sequence_replay_control_plane_and_old_callback(rig):
    r = rig
    live(r)
    send(r)
    send(r, seq=1)
    send(r, seq=1, source="mcp__actucore__navi_head")
    assert r.dispatch("pause")["state"] == "paused"
    assert r.dispatch("resume")["state"] == "running"
    send(r, stamp_ms=r.clock.t)
    send(r, seq=1)
    assert r.sdk.Move.call_count == 1
    send(r)
    assert r.sdk.Move.call_count == 2
    old = r.card._node
    assert r.dispatch("stop")["state"] == "idle" and old.closed
    live(r)
    send(r, node=old)
    assert r.sdk.Move.call_count == 2
    assert r.dispatch("stop")["state"] == "idle"
    r.dispatch("config", config={"dry_run": True})
    r.dispatch("start", input_topic=TOPIC)
    with pytest.raises(ValueError):
        r.dispatch("config", dry_run=False)
    send(r)
    assert r.info()["dry_run_commands"] == 1 and r.sdk.Move.call_count == 2


def test_rotate_only_rejects_translation(rig):
    r = rig
    live(r, rotate_only=True)
    assert r.info()["control_interface"]["limits"]["upper"][0] == 0
    send(r, .3, .3)
    send(r, 0., .3)
    assert r.sdk.mock_calls == [call.Move(0., 0., .2)]


@pytest.mark.parametrize("change", [
    {"soc": 20}, {"soc": None}, {"remote": [0, 0, 1, 0] + [0] * 36}, {"remote": []},
    {"error_code": 1002}, {"error_code": 1001}, {"error_code": 999}, {"mode": 6},
    {"gait_type": 3}, {"progress": 1.}, {"velocity": [0., -.02, 0.]}, {"velocity": []},
    {"velocity": [float("inf"), 0., 0.]}, {"yaw_speed": None}, {"yaw_speed": .02},
])
def test_bad_feedback_never_sends_rpc(rig, change):
    r = rig
    sample(r)
    sample(r, **change)
    assert r.dispatch("start", input_topic=TOPIC, dry_run=False)["state"] == "error"
    assert not r.sdk.mock_calls and r.info()["feedback"]["issues"]
    json.dumps(r.info(), allow_nan=False)


def test_missing_nonprogressing_and_stale_feedback(rig):
    r = rig
    assert r.dispatch("start", input_topic=TOPIC, dry_run=False)["state"] == "error"
    sample(r)
    sample(r, stamp=1)
    assert r.dispatch("start", input_topic=TOPIC, dry_run=False)["state"] == "error"
    sample(r)
    r.clock.t += 501
    assert r.dispatch("start", input_topic=TOPIC, dry_run=False)["state"] == "error"
    assert not r.sdk.mock_calls


@pytest.mark.parametrize("code", [1001, 1002])
def test_stale_leg_lock_never_released_by_stop(rig, code):
    r = rig
    live(r)
    send(r)
    sample(r, error_code=code)
    r.clock.t += 600
    r.card._tick()
    assert r.dispatch("stop")["state"] == "error"
    assert r.info()["stop_pending"]
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.)]
    sample(r)
    assert r.dispatch("stop")["state"] == "idle"
    assert r.sdk.mock_calls[-1] == call.StopMove()


@pytest.mark.parametrize("mode", [(0, {"name": "normal", "form": "0"}),
                                  (0, {"name": "mcf", "form": "1"}), (3104, None)])
def test_wrong_or_unavailable_mode(rig, mode):
    rig.mode.CheckMode.return_value = mode
    assert rig.dispatch("start", input_topic=TOPIC, dry_run=False)["state"] == "error"
    assert not rig.sdk.mock_calls


def test_late_mode_and_move_failure(rig):
    r = rig
    live(r)
    def delay():
        r.clock.t += 301
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = delay
    send(r)
    assert r.info()["state"] == "error" and not r.sdk.mock_calls
    r.dispatch("stop")
    r.mode.CheckMode.side_effect = None
    live(r)
    r.sdk.Move.side_effect = ValueError("send failed")
    send(r)
    send(r)
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]
    assert r.info()["state"] == "error"


def test_other_owners_and_manual_stop(rig):
    r = rig
    r.app.dispatch("loco", {"action": "move", "vx": .3})
    sample(r)
    sample(r)
    assert r.dispatch("start", input_topic=TOPIC, dry_run=False)["state"] == "error"
    r.app.dispatch("loco", {"action": "stop_move"})
    live(r)
    send(r)
    for name, action in (("motion_switcher", "select_mode"), ("obstacles_avoid", "move"),
                         ("gesture", "sit"), ("loco", "move"), ("switch_gait", "free_walk")):
        assert r.app.dispatch(name, {"action": action})["state"] == "error"
    assert r.card.call_other("spatial", "navigate_to_tag", lambda: None)["state"] == "error"
    assert r.app.dispatch("loco", {"action": "stop_move"}) == {"ret": 0}
    send(r)
    assert r.sdk.Move.call_count == 1
    assert r.dispatch("stop")["state"] == "idle"
    r.card.spatial = NS(navigation_busy=lambda: True)
    assert r.dispatch("start", input_topic=TOPIC, dry_run=False)["state"] == "error"


def test_timeout_reply_cannot_confirm_manual_stop(rig):
    p = object.__new__(rig.proxy.RpcProxy)
    p._lock = threading.Lock()
    p._serial = 0
    p._cmd_q, p._result_q = queue.Queue(), queue.Queue()
    assert p._call("sport", "Move", timeout=.001) is None
    p._result_q.put({"request": 1, "result": 0})
    p._result_q.put({"request": 2, "result": 3104})
    assert p.StopMove() == 3104
    assert [p._cmd_q.get()["request"] for _ in range(2)] == [1, 2]


def test_stop_while_checking_mode_cannot_submit_move(rig):
    r = rig
    live(r)
    waiting = threading.Event()
    entered = threading.Event()
    def check():
        entered.set()
        assert waiting.wait(timeout=3)
        return 0, {"name": "mcf", "form": "0"}
    r.mode.CheckMode.side_effect = check
    thread = threading.Thread(target=send, args=(r,))
    thread.start()
    assert entered.wait(timeout=3)
    release = threading.Timer(.05, waiting.set)
    release.start()
    assert r.dispatch("pause")["state"] == "paused"
    thread.join(timeout=3)
    assert not r.sdk.mock_calls


def test_inconsistent_yaw_blocks_more_motion(rig):
    r = rig
    live(r)
    send(r)
    sample(r, yaw_speed=.4, imu_state=NS(gyroscope=[0., 0., -.3]))
    send(r)
    assert r.info()["state"] == "error" and "冲突" in r.info()["message"]
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]


def test_dry_by_default_after_one_live_start(rig):
    r = rig
    live(r)
    r.dispatch("stop")
    assert r.dispatch("start", input_topic=TOPIC)["control_interface"]["dry_run"] is True
    send(r)
    assert r.info()["dry_run_commands"] == 1 and not r.sdk.mock_calls


@pytest.mark.parametrize("duration", [-1, .15])
def test_manual_stop_cannot_be_overtaken_by_a_move(rig, duration):
    r = rig
    r.device.time = time
    order, started, release = [], threading.Event(), threading.Event()
    def move(*args):
        started.set()
        assert release.wait(timeout=3)
        order.append("Move")
        return 0
    r.app._rpc_proxy.Move.side_effect = move
    r.app._rpc_proxy.StopMove.side_effect = lambda: order.append("StopMove") or 0
    sender = threading.Thread(target=r.app.dispatch,
                              args=("loco", {"action": "move", "duration": duration, "vx": .1}))
    sender.start()
    assert started.wait(timeout=3)
    timer = threading.Timer(.05, release.set)
    timer.start()
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    sender.join(timeout=3)
    timer.join(timeout=3)
    deadline = time.monotonic() + 1
    while r.card._loco.motion_busy() and time.monotonic() < deadline:
        time.sleep(.001)
    assert order == ["Move", "StopMove"]
    assert not r.card._loco.motion_busy()


def test_timed_move_propagates_failed_final_stop(rig):
    r = rig
    r.device.time = time
    r.app._rpc_proxy.StopMove.return_value = 3104
    result = r.app.dispatch("loco", {"action": "move", "duration": .001, "vx": .1})
    assert result["ret"] == 3104 and r.card._loco.motion_busy()
    assert r.app.dispatch("loco", {"action": "move", "vx": .2})["ret"] != 0
    assert r.app.dispatch("gesture", {"action": "sit"})["ret"] != 0
    assert r.app._rpc_proxy.mock_calls == [call.Move(.1, 0., 0.), call.StopMove()]
    r.app._rpc_proxy.StopMove.return_value = 0
    assert r.app.dispatch("loco", {"action": "stop_move"})["ret"] == 0
    assert r.app.dispatch("loco", {"action": "move", "vx": .2})["ret"] == 0


def test_failed_continuous_thread_start_cancels_reservation(rig, monkeypatch):
    r = rig
    monkeypatch.setattr(threading.Thread, "start", Mock(side_effect=RuntimeError("spawn failed")))
    with pytest.raises(RuntimeError):
        r.app.dispatch("loco", {"action": "move", "duration": -1, "vx": .2})
    assert not r.card._loco.motion_busy()
    assert not r.app._rpc_proxy.mock_calls


def test_receiving_error_disarms_active_stream(rig):
    r = rig
    live(r)
    send(r)
    r.card.receive_fault(RuntimeError("executor stopped"))
    send(r)
    assert r.info()["state"] == "error"
    assert r.sdk.mock_calls == [call.Move(.25, 0., 0.), call.StopMove()]


def test_real_yaml_and_legacy_mount_at_bundle_entry(rig, monkeypatch, tmp_path):
    r = rig
    class Peripheral:
        def __init__(self, *args, **kwargs):
            pass

        def get_tool(self):
            return {"name": "fixture", "type": "sensor"}

    for name in ("MicPlugin", "SpeakerPlugin", "CameraPlugin", "AsrPlugin"):
        monkeypatch.setattr(r.device, name, Peripheral)
    for name, plugins in (("ext_devices", ("ExtMicPlugin", "ExtCameraPlugin")),
                          ("vision_capture", ("VisionCapturePlugin",)), ("lidar", ("LidarPlugin",)),
                          ("spatial", ("SpatialPlugin",)), ("controlled_spatial", ("ControlledSpatialPlugin",))):
        monkeypatch.setitem(sys.modules, name, NS(**dict.fromkeys(plugins, Peripheral)))
    monkeypatch.delenv("CONFIG_PATH", raising=False)
    cfg = r.main._load_config()
    def registered():
        app = r.main.Go2DeviceBundle(r.main._load_config(), "go2", Mock(), Mock())
        return [t["name"] for t in app.get_all_tools()].count("loco_servo")
    assert registered() == 1
    path = tmp_path / "config.yaml"
    monkeypatch.setenv("CONFIG_PATH", str(path))
    del cfg["plugins"]["loco_servo"]
    path.write_text(yaml.safe_dump(cfg))
    assert registered() == 1
    cfg["plugins"]["controlled_spatial"]["enabled"] = True
    path.write_text(yaml.safe_dump(cfg))
    assert registered() == 0
    cfg["plugins"]["controlled_spatial"]["enabled"] = False
    cfg["plugins"]["loco_servo"] = {"enabled": False}
    path.write_text(yaml.safe_dump(cfg))
    assert registered() == 0


@pytest.mark.parametrize("action", ["damp", "stop_move", "move"])
def test_loco_interrupt_is_not_blocked_by_live_servo(rig, action):
    r = rig
    live(r)
    send(r)
    r.app._rpc_proxy.Damp.return_value = 0
    result = r.app.dispatch("loco", {"action": action, "duration": 0})
    assert result["ret"] == 0
    assert r.info()["state"] == "error"
    send(r)
    assert r.sdk.Move.call_count == 1 and r.sdk.StopMove.call_count == 0
    assert r.app._rpc_proxy.mock_calls == ([call.Damp()] if action == "damp" else [call.StopMove()])


def test_motor_sdk_timeout_removes_only_matching_future(monkeypatch):
    name = "unitree_sdk2py.rpc.request_future"
    monkeypatch.setitem(sys.modules, "unitree_sdk2py.idl.unitree_api.msg.dds_", NS(Response_=object))
    monkeypatch.setitem(sys.modules, "unitree_sdk2py.utils.future", NS(Future=object, FutureResult=object))
    spec = importlib.util.spec_from_file_location(name, ROOT / "unitree_sdk2py/rpc/request_future.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    pending = mod.RequestFutureQueue()
    one, two = object(), object()
    pending.Set(1, one)
    pending.Set(2, two)
    pending.Remove(1)
    pending.Remove(1)
    assert pending.Get(1) is None and pending.Get(2) is two


def test_transient_feedback_during_read_is_checked_before_emission(rig):
    r = rig
    live(r)
    def check():
        sample(r, soc=5)
        return 0, {"form": "0", "name": "mcf"}
    r.mode.CheckMode.side_effect = check
    send(r)
    assert r.info()["state"] == "error" and not r.sdk.mock_calls


def test_manual_control_cannot_run_concurrently_with_live_start(rig):
    r = rig
    sample(r)
    sample(r)
    def pending_call():
        return r.dispatch("start", input_topic=TOPIC, dry_run=False)
    result = r.card.call_other("loco", "move", pending_call)
    assert result["state"] == "error" and not r.sdk.mock_calls
    r.app.dispatch("obstacles_avoid", {"action": "take_control"})
    assert pending_call()["state"] == "error"


def test_bad_cancellation_before_check_and_existing_locks(rig):
    r = rig
    live(r)
    send(r)
    sample(r, error_code=1002)
    result = r.app.dispatch("loco", {"action": "stop_move"})
    assert result["state"] == "error"
    assert r.info()["stop_pending"] and not r.app._rpc_proxy.mock_calls
    r.app.stop_all()
    assert not r.sdk.StopMove.called and not r.app._rpc_proxy.mock_calls
