"""Native pose, standard contract and passive WebSocket speed feedback."""

import asyncio
import json
import math
import threading
import time
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest
from aiohttp import web

from common.odom import parse_interface
from common.vendor_runtime import DriverBundle, load_config
from rokae.helios.battery import HeliosBattery
from rokae.helios.chassis_pose_pb2 import UiDatagram
from rokae.helios.feedback import SharedStreamFeedback
from rokae.helios.odometry import HeliosOdometry, SpeedParser, chassis_feedback, odometry_cards, parse_speed_frame
from rokae.helios.sdk_odometry import SdkOdometryClient
from test_helios_joints import wait_for


CONFIG = {"battery_state_url": "ws://127.0.0.1/ws/AGVInfo"}
DRIVER = Path(__file__).resolve().parents[1] / "rokae/helios"


def frame(x=0, y=0, yaw=0, stamp=1000, speed=None):
    state = {"pose": {"x": x, "y": y, "theta": yaw}, "timeStamp": stamp}
    if speed is not None:
        state["speed"] = dict(zip(("vx", "vy", "w"), speed))
    return UiDatagram(current_state=state).SerializeToString()


def observe(plugin, x, y, yaw, stamp=1000, speed=None):
    stream = plugin.client.stream
    with stream._lock:
        stream._running = stream._connected = True
        stream._users.add(plugin.client)
        stream._latest["speed_feedback"] = (parse_speed_frame(frame(x, y, yaw, stamp, speed)),
                                            time.monotonic(), 1234567890000)


def test_wire_projection_speed_does_not_depend_on_map_pose():
    assert parse_speed_frame(frame() + b"\x78\x01") == {"source_stamp_ms": 1000, "speed": None}
    assert parse_speed_frame(b"\x42\x00") is None  # battery-only datagram
    assert parse_speed_frame(frame(stamp=0))["source_stamp_ms"] is None
    raw = UiDatagram(current_state={"timeStamp": 2, "speed": {"vx": 0.2}}).SerializeToString()
    assert parse_speed_frame(raw)["speed"] == [0.2, 0, 0]
    with pytest.raises(ValueError):
        parse_speed_frame(b"\xff")


def test_source_timestamp_replay_and_new_connection():
    parse = SpeedParser()
    assert parse(frame(stamp=10))
    assert parse(frame(stamp=10)) is None
    assert parse(frame(stamp=9)) is None
    assert parse(frame(stamp=11))
    parse.reset()
    assert parse(frame(stamp=1))


def native_pose(x=10, y=-4, yaw=0.6):
    pose = {"x": x, "y": y, "yaw": yaw, "stamp_ms": 1234567890005,
            "source_stamp_ns": 1234567890002000000}
    return SimpleNamespace(installed=True, snapshot=lambda: dict(pose),
                           start=lambda: None, stop=lambda: None)


def test_both_ports_preserve_vendor_pose_and_independent_velocity():
    card = HeliosOdometry(CONFIG, native=native_pose())
    display, standard = [], []
    card._publishers = [SimpleNamespace(publish=display.append),
                        SimpleNamespace(publish=standard.append)]
    card._message_type = SimpleNamespace
    observe(card, 50, 60, math.pi / 2, speed=(0.1, -0.02, 0.3))
    card._publish()
    value = json.loads(display[-1].data)
    sample = json.loads(standard[-1].data)
    assert value["position"] == [10, -4, None] and value["rpy"] == [None, None, 0.6]
    assert value["available"]
    assert sample["schema"] == "motus.odom/1" and sample["frame"] == "body"
    assert sample["twist"] == [0.1, -0.02, None, None, None, 0.3]
    assert sample["pose"]["position"] == {"x": 10, "y": -4, "z": 0.0}
    assert sample["pose"]["frame_id"].endswith("/odom")
    assert sample["pose"]["orientation"]["z"] == pytest.approx(math.sin(.3))
    assert sample["stamp_ms"] == 1234567890000
    assert sample["pose"]["stamp_ms"] == 1234567890005
    assert sample["vendor"]["pose_source_stamp_ns"] == 1234567890002000000
    interface = parse_interface(card.dispatch("info", {})["odom_interface"])
    assert interface.provides == ("vx", "vy", "wz") and interface.pose_drift == "unbounded"
    stream = card.client.stream
    with stream._lock:
        value, received, wall = stream._latest["speed_feedback"]
        stream._latest["speed_feedback"] = (value, received - 10, wall)
    expired = card.odom_payload(card.payload())
    assert expired["pose"] == sample["pose"] and expired["twist"] == [None] * 6


def test_missing_sdk_does_not_publish_map_localization_as_odom():
    native = SimpleNamespace(installed=False, snapshot=lambda: None)
    card = HeliosOdometry(CONFIG, native=native)
    observe(card, 100, 200, 0.6, speed=(0, 0, 0))
    value = card.payload()
    assert value["position"] is None and value["pose_state"] == "sdk_unavailable"
    sample = card.odom_payload(value)
    assert sample["pose"] is None and sample["twist"] == [0, 0, None, None, None, 0]
    assert parse_interface(card.dispatch("info", {})["odom_interface"]).pose_drift == "none"


def test_speed_presence_preserves_measured_zero_and_drops_bad_axes():
    assert parse_speed_frame(frame(speed=(0, 0, 0)))["speed"] == [0, 0, 0]
    assert parse_speed_frame(frame(speed=(float("nan"), 0.02, float("inf"))))["speed"] == [
        None, 0.02, None]
    assert parse_speed_frame(frame(stamp=0, speed=(1, 0, 1)))["speed"] is None
    # UiDatagram field 5 is control_speed. Its payload is never feedback.
    assert parse_speed_frame(b"\x2a\x00") is None


def test_sdk_reader_ignores_duplicate_and_malformed_observations():
    client = SdkOdometryClient(CONFIG, 1.0)

    async def read():
        pipe = asyncio.StreamReader()
        pose = {"x": 1.0, "y": -2.0, "yaw": 0.5, "source_stamp_ns": 200}
        for data in (pose, {**pose, "x": 9}, {**pose, "x": float("inf"), "source_stamp_ns": 201},
                     {**pose, "x": True, "yaw": False, "source_stamp_ns": 202},
                     {**pose, "x": "8", "source_stamp_ns": 203}):
            pipe.feed_data(b"MOTUS_ODOM " + json.dumps(data).encode() + b"\n")
        pipe.feed_eof()
        await client._read(SimpleNamespace(stdout=pipe))

    asyncio.run(read())
    assert client.snapshot()["x"] == 1.0
    assert client.snapshot()["source_stamp_ns"] == 200
    client.stop()
    assert client.snapshot() is None


@pytest.mark.parametrize("setting,expected", [
    ("bundled", True), ("legacy", True), ({}, True), ({"enabled": False}, False),
    ({"enabled": "false"}, False), (False, False), (None, False),
])
def test_navi_preview_registration(monkeypatch, setting, expected):
    monkeypatch.delenv("CONFIG_PATH", raising=False)
    config = load_config(str(DRIVER / "main.py"))
    if setting == "legacy":
        config.pop("loco_servo")
    elif setting != "bundled":
        config["loco_servo"] = setting
    bus = SimpleNamespace(executor_core=object(), ctx_core=object())
    client = chassis_feedback(config)["speed_feedback"]
    bundle = DriverBundle(odometry_cards(config, "test_robot", bus, client=client))
    tools = bundle.get_all_tools()
    assert [tool["name"] for tool in tools] == (["loco_state", "loco_servo"] if expected else ["loco_state"])
    if expected:
        assert [port["format"] for port in tools[-1]["topic_in"]] == ["control/velocity"]
        assert "footprint" not in bundle.dispatch("loco_servo", {"action": "info"})["control_interface"]
    else:
        assert bundle.dispatch("loco_servo", {"action": "info"}) is None
    assert not client.stream._users


def test_preview_uses_only_the_core_subscription_and_cached_observations(monkeypatch):
    bus = SimpleNamespace(executor_core=object(), ctx_core=object())
    active = {}

    def ros_subscription(executor, context):
        assert (executor, context) == (bus.executor_core, bus.ctx_core)

        def subscribe(topic, receive):
            active[topic] = receive
            return lambda: active.pop(topic)

        return subscribe

    monkeypatch.setattr("rokae.helios.odometry.ros_subscription", ros_subscription)
    client = chassis_feedback(CONFIG)["speed_feedback"]
    odom, preview = odometry_cards(CONFIG, "test_robot", bus, client=client)
    odom._native = native_pose()
    bundle = DriverBundle([odom, preview])

    def call(action, **args):
        return bundle.dispatch("loco_servo", {"action": action, **args})

    topic = "/actucore/navi/cmd"
    preview.start()
    assert call("info")["feedback"]["state"] == "idle"
    assert call("start", input_topics=[topic, "/other"])["state"] == "error"
    assert call("start", input_topic=topic, dry_run=False)["state"] == "error"
    assert not active
    assert call("start", input_topic=topic)["state"] == "ready"
    assert not client.stream._users
    observe(odom, 90, 80, 0, speed=(.02, -.03, 0))
    now = time.time_ns() // 1_000_000
    active[topic](json.dumps({"schema": "motus.control/1", "source": "mcp__actucore__navi",
                              "mode": "twist", "dof": 6, "seq": 1, "values": [.2, 0, 0, 0, 0, .1],
                              "stamp_ms": now, "obs_stamp_ms": now, "ttl_ms": 200}))
    info = call("info")
    assert info["accepted"] == 1 and info["dry_run"] and info["physical_output"] is False
    assert info["input_topic"] == topic and info["topic_in"] == [{"format": "control/velocity", "topic": topic}]
    assert info["preview"] == [.1, 0, 0, 0, 0, .1]
    assert info["control_interface"]["limits"]["upper"][1] == 0
    feedback = info["feedback"]
    assert feedback["available"] and feedback["state"] == "online"
    assert [feedback[k] for k in ("vx", "vy", "wz")] == [.02, -.03, 0]
    assert feedback["units"] == {"vx": "m/s", "vy": "m/s", "wz": "rad/s"}
    assert feedback["source_stamp_ms"] == 1000 and feedback["received_at_ms"] == 1234567890000
    assert 0 <= feedback["age_ms"] <= feedback["stale_after_ms"] == 1000
    assert feedback["pose"]["x_m"] == 10 and feedback["pose"]["yaw_rad"] == .6
    assert feedback["pose"]["received_at_ms"] == 1234567890005
    assert call("stop")["state"] == "idle"
    assert not active and client.stream._users == {client}


def test_preview_hides_expired_speed_and_preserves_independent_pose():
    card = HeliosOdometry(CONFIG, native=native_pose())
    stream = card.client.stream
    stream._running = stream._connected = True
    stream._users.add(card.client)
    assert stream._parse(frame(stamp=10, speed=(.2, .3, -.1)))
    sample, ts, wall = stream._latest["speed_feedback"]
    stream._latest["speed_feedback"] = (sample, ts - 10, wall)
    assert stream._parse(frame(stamp=10, speed=(0, 0, 0))) is None
    assert stream._parse(b"\x2a\x00") is None  # control_speed cannot refresh measured velocity
    stale = card.preview_feedback()
    assert stale["state"] == "stale" and stale["age_ms"] >= 10000
    assert not stale["available"] and stale["vx"] is stale["vy"] is stale["wz"] is None
    assert stale["pose"]["state"] == "online"
    assert stream._parse(frame(stamp=11, speed=(0, 0, 0)))
    assert card.preview_feedback()["available"]
    stream._connected = False
    assert card.preview_feedback()["state"] == "reconnecting"
    assert card.preview_feedback()["vx"] is None


@pytest.mark.parametrize("second,conflicts", [
    ((.3, 0, 0), ["vx"]), ((0, -.2, .1), ["vy", "wz"]), ((0, 0, float("nan")), ["wz"]),
    (None, ["vx", "vy", "wz"]),
])
def test_same_stamp_conflict_revokes_speed_until_a_newer_sample(second, conflicts):
    client = chassis_feedback(CONFIG)["speed_feedback"]
    stream = client.stream
    stream._running = stream._connected = True
    stream._users.add(client)
    bus = SimpleNamespace(executor_core=object(), ctx_core=object())
    odom, preview = odometry_cards(CONFIG, "test_robot", bus, client=client)
    odom._native = native_pose()
    bundle = DriverBundle([odom, preview])
    original = frame(stamp=1000, speed=(0, 0, 0))
    assert stream._parse(original)
    received = stream._latest[client.key][1:]
    assert stream._parse(original) is None
    assert odom.preview_feedback()["available"] and stream._latest[client.key][1:] == received
    assert stream._parse(frame(stamp=1000, speed=second)) is None
    for duplicate in (original, frame(stamp=1000, speed=second), frame(stamp=999, speed=(0, 0, 0)),
                      frame(stamp=0, speed=(.1, .2, .3))):
        assert stream._parse(duplicate) is None
        feedback = bundle.dispatch("loco_servo", {"action": "info"})["feedback"]
        assert feedback["state"] == "conflict" and not feedback["available"]
        assert not client.snapshot()["available"]
        assert feedback["vx"] is feedback["vy"] is feedback["wz"] is None
        assert feedback["conflict_axes"] == conflicts and feedback["source_stamp_ms"] == 1000
        assert stream._latest[client.key][1:] == received
        standard = odom.odom_payload(odom.payload())
        assert standard["twist"] == [None] * 6 and standard["vendor"]["speed_state"] == "conflict"
        assert standard["pose"]["position"]["x"] == 10
    assert stream._parse(frame(stamp=1001, speed=(.1, 0, 0)))
    fresh = odom.preview_feedback()
    assert fresh["state"] == "online" and fresh["available"] and fresh["vx"] == .1
    assert fresh["conflict_axes"] == []
    assert stream._parse(frame(stamp=1001, speed=(.2, 0, 0))) is None
    assert odom.preview_feedback()["state"] == "conflict"
    stream._on_connect()
    assert not odom.preview_feedback()["available"]
    assert stream._parse(frame(stamp=1, speed=(0, 0, 0)))
    assert odom.preview_feedback()["vx"] == 0


def test_preview_invalid_frame_cannot_leave_the_previous_speed_online():
    card = HeliosOdometry(CONFIG, native=native_pose())
    stream = card.client.stream
    stream._running = stream._connected = True
    stream._users.add(card.client)
    assert stream._parse(frame(stamp=1, speed=(0, 0, 0)))
    with pytest.raises(ValueError):
        stream._parse(b"\x42\x00")  # bad battery JSON, independent of the speed sample
    assert card.preview_feedback()["available"]
    with pytest.raises(ValueError):
        stream._parse(b"\xff")
    feedback = card.preview_feedback()
    assert feedback["state"] == "invalid" and not feedback["available"]
    assert feedback["vx"] is feedback["vy"] is feedback["wz"] is None
    assert stream._parse(frame(stamp=1, speed=(0, 0, 0))) is None
    assert card.preview_feedback()["state"] == "invalid"
    assert stream._parse(frame(stamp=2, speed=(0, 0, 0)))
    assert card.preview_feedback()["available"]


@pytest.mark.parametrize("stamp,speed,state,axes", [
    (10, None, "missing_speed", (None, None, None)),
    (0, (.1, .2, .3), "invalid_timestamp", (None, None, None)),
    (10, (float("inf"), -.2, float("nan")), "invalid_axis", (None, -.2, None)),
    (10, (0, 0, 0), "online", (0, 0, 0)),
])
def test_preview_axis_diagnostics_without_vmr(stamp, speed, state, axes):
    card = HeliosOdometry(CONFIG, native=SimpleNamespace(installed=False, snapshot=lambda: None))
    observe(card, 90, 80, 0, stamp, speed)
    feedback = card.preview_feedback()
    assert feedback["state"] == state and feedback["available"] == (state == "online")
    assert tuple(feedback[k] for k in ("vx", "vy", "wz")) == axes
    assert feedback["invalid_axes"] == (["vx", "wz"] if state == "invalid_axis" else [])
    assert feedback["pose"]["state"] == "sdk_unavailable" and feedback["pose"]["x_m"] is None
    json.dumps(feedback, allow_nan=False)


def test_schema_and_independent_bundle_lifecycle():
    plugin = HeliosOdometry(CONFIG, "test_robot", native=native_pose())
    battery = HeliosBattery(CONFIG)
    bundle = DriverBundle([battery, plugin])
    tool = next(t for t in bundle.get_all_tools() if t["name"] == "loco_state")
    assert tool["type"] == "sensor" and not tool["multiInstance"]
    assert "configSchema" not in tool
    assert tool["topic_out"] == [
        {"topic": "/test_robot/loco/state", "format": "data/json"},
        {"topic": "/test_robot/state/odom", "format": "state/odom"},
    ]
    observe(plugin, 1, 2, .3, speed=(0, 0, 0))
    assert bundle.dispatch("loco_state", {})["data"]["available"]
    assert bundle.dispatch("loco_state", {"action": "info"})["topic_out"] == tool["topic_out"]
    assert bundle.dispatch("odometry", {}) is None
    bundle.dispatch("battery", {"action": "stop"})
    assert plugin.payload()["available"]
    with pytest.raises(ValueError):
        plugin.dispatch("move", {})
    for config in [{"odometry_publish_hz": 0}, {"odometry_publish_hz": 31},
                   {"odometry_stale_timeout_s": -1}]:
        with pytest.raises(ValueError):
            HeliosOdometry({**CONFIG, **config})


@contextmanager
def pose_server():
    state = {"mode": "valid", "connections": 0, "requests": [], "stamp": 100}
    ready = threading.Event()
    loop = asyncio.new_event_loop()

    async def handle(request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        state["connections"] += 1
        try:
            while not ws.closed:
                await ws.send_bytes(b"\x42\x00")
                if state["mode"] == "valid":
                    state["stamp"] += 1
                    await ws.send_bytes(frame(1, 2, .3, state["stamp"], speed=(0, 0, 0)))
                elif state["mode"] == "close":
                    await ws.close()
                    break
                try:
                    msg = await ws.receive(timeout=.02)
                    if msg.type in (web.WSMsgType.TEXT, web.WSMsgType.BINARY):
                        state["requests"].append(msg.data)
                except asyncio.TimeoutError:
                    pass
        except (ConnectionError, RuntimeError):
            pass
        return ws

    async def setup():
        app = web.Application()
        app.router.add_get('/ws/AGVInfo', handle)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, "127.0.0.1", 0)
        await site.start()
        state["url"] = f"ws://127.0.0.1:{site._server.sockets[0].getsockname()[1]}/ws/AGVInfo"
        state["runner"] = runner
        ready.set()

    def run():
        asyncio.set_event_loop(loop)
        loop.run_until_complete(setup())
        loop.run_forever()
        loop.close()

    worker = threading.Thread(target=run, daemon=True)
    worker.start()
    assert ready.wait(3)
    try:
        yield state
    finally:
        asyncio.run_coroutine_threadsafe(state["runner"].cleanup(), loop).result(timeout=5)
        loop.call_soon_threadsafe(loop.stop)
        worker.join(timeout=2)


def test_live_socket_is_passive_expires_on_unrelated_data_and_recovers():
    with pose_server() as server:
        client = SharedStreamFeedback(server["url"], {"speed_feedback": SpeedParser()}, binary=True,
                                      stale_timeout_s=.15, reconnect_delay_s=.05).view("speed_feedback", .15)
        plugin = HeliosOdometry(CONFIG, client=client, native=native_pose())
        try:
            plugin.dispatch("start", {})
            wait_for(lambda: plugin.payload()["available"])
            assert plugin.payload()["position"] == [10, -4, None]
            server["mode"] = "unrelated"
            wait_for(lambda: not plugin.payload()["available"])
            assert plugin.payload()["velocity"] == [None, None, None]
            wait_for(lambda: server["connections"] >= 2)
            server["mode"] = "valid"
            wait_for(lambda: plugin.payload()["available"])
            server["mode"] = "close"
            wait_for(lambda: not plugin.payload()["available"])
            server["mode"] = "valid"
            wait_for(lambda: plugin.payload()["available"])
            assert plugin.dispatch("stop", {})["state"] == "idle"
            assert plugin.payload()["available"]
            plugin.dispatch("start", {})
            wait_for(lambda: plugin.payload()["available"])
            assert plugin.payload()["position"] == [10, -4, None]
            assert server["requests"] == []
        finally:
            plugin.stop()


def test_battery_and_loco_state_share_one_chassis_subscription():
    views = chassis_feedback(CONFIG)
    battery, speed = views["batteries"], views["speed_feedback"]
    stream = battery.stream
    assert speed.stream is stream
    started = []
    stream.start = lambda: started.append("start")
    stream.stop = lambda: started.append("stop")
    battery.start()
    speed.start()
    battery.stop()
    assert started == ["start", "start"]  # loco_state still holds the connection
    speed.stop()
    assert started[-1] == "stop"

    stream.acquire(speed)
    stream._running = stream._connected = True
    assert stream._parse(frame(stamp=5, speed=(0.1, 0, 0)))
    assert speed.snapshot()["speed_feedback"]["speed"] == [0.1, 0, 0]
    assert battery.snapshot()["state"] == "idle" and battery.snapshot()["batteries"] == []
