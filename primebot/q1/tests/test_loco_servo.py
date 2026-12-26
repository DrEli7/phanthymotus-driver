"""Q1 Navi regression: run without ROS, devices or a vendor SDK."""
import json
from copy import deepcopy
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import time
from types import SimpleNamespace as N
from unittest.mock import Mock
from contextlib import suppress

import pytest
import yaml

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))
from common.vendor_runtime import DriverBundle
from loco_servo import INTERFACE, LocoServoCard, TwistGate, ZERO
from servo_motion import PRIORITY, SOURCE, ServoMotion
from vendor_link import LinkSession, VendorLink

TOPIC = "/actucore/navi/cmd"


def command(seq, vx=.2, vy=0., wz=0., **override):
    now = int(time.time() * 1000)
    return dict({"schema": "motus.control/1", "mode": "twist", "dof": 6,
                 "seq": seq, "source": "mcp__actucore__navi", "priority": 50, "stamp_ms": now,
                 "obs_stamp_ms": now, "ttl_ms": 200, "values": [vx, vy, 0, 0, 0, wz]}, **override)


@pytest.fixture
def clock(monkeypatch):
    now = [100.]
    monkeypatch.setattr(time, "time", lambda: now[0])
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    return now


def test_manifest():
    assert yaml.safe_load((HERE / "config.yaml").read_text(encoding="utf-8"))["loco_servo"] == {
        "enabled": True, "allow_live": False}
    assert {"name": "loco_servo", "type": "actuator"} in yaml.safe_load(
        (HERE / "driver.yaml").read_text(encoding="utf-8"))["cards"]
    docker = (HERE / "Dockerfile").read_text(encoding="utf-8")
    for expected in ("loco_servo.py", "servo_motion.py", "GetCurrentInputSource", "McLocomotionVelocity"):
        assert expected in docker


@pytest.mark.parametrize("args", [
    {}, {"input_topic": "relative"}, {"input_topic": "/camera_rgb/depth"},
    {"input_topic": TOPIC, "input_topics": [TOPIC, "/another"]},
    {"input_topic": TOPIC, "input_topics": ["/another"]},
    {"input_topics": TOPIC}, {"input_topic": TOPIC, "dry_run": 0},
    {"input_topic": TOPIC, "dry_run": False, "confirm": True},
])
def test_bad_binding_or_no_privilege(args):
    link = Mock()
    card = LocoServoCard(Mock(), link, False)
    card._subscribe = Mock()
    assert card.dispatch("start", args)["state"] == "error"
    card._subscribe.assert_not_called()
    link.request.assert_not_called()


def test_canvas_and_rearm(clock):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    bundle = DriverBundle([card])
    bundle.start_all()
    tool, = bundle.get_all_tools()
    assert tool["topic_in"][0]["format"] == "control/velocity"
    assert set(tool["inputSchema"]["x-action-params"]) == {"info", "pause"}
    call = lambda action, **kwargs: bundle.dispatch("loco_servo", dict(action=action, **kwargs))
    assert call("info")["control_interface"]["footprint"]["half_width"] == .195
    assert call("start", input_topic=TOPIC, dry_run=False)["state"] == "error"
    assert call("start", input_topics=[TOPIC], input_topic=TOPIC)["dry_run"] is True
    first = card.gate
    frame = json.dumps(command(1, .5, wz=.6, control_interface=INTERFACE))
    card._receive(first, frame)
    assert call("info")["target"] == [.2, 0., 0., 0., 0., .2]
    assert call("pause")["state"] == "paused"
    clock[0] += .1
    assert call("resume")["dry_run"] is True
    card._receive(first, json.dumps(command(2)))
    card._receive(card.gate, frame)
    assert card.gate.last["verdict"] == "rejected"
    assert call("info")["target"] == list(ZERO)
    for bad in ("[]", "{", "x" * 9000):
        card._receive(card.gate, bad)
        assert card.gate.last["verdict"] == "rejected"
    bundle.stop_all()
    assert call("start", input_topic=TOPIC)["state"] == "error"
    card.link.request.assert_not_called()


def test_stop_partial_stop_reverse_and_expiry(clock):
    gate = TwistGate()
    for i, target in enumerate((.2, .4, .5)):
        assert gate.submit(command(i, .5, .2, .4)) is not None
        assert gate.values[0] == target
        clock[0] += .1
    gate.submit(command(4, -.5, 0., .4))
    assert gate.values == (0., 0., 0., 0., 0., .4)
    clock[0] += .1
    gate.submit(command(5, -.5, 0., .4))
    assert gate.values[0] == -.2
    gate.submit(command(6, 0.))
    assert gate.values == ZERO
    clock[0] += .1
    gate.submit(command(7, .4, ttl_ms=50))
    clock[0] += .06
    gate.tick()
    assert gate.values == ZERO and gate.sink.holding
    assert gate.submit(command(7)) is None
    assert gate.submit(command(8, source="other", priority=40)) is None
    assert gate.submit(command(8, .5)) is not None
    assert gate.values[0] == .2


@pytest.mark.parametrize("bad", [
    {"vx": .51}, {"vx": .01}, {"vy": float("nan")}, {"wz": float("inf")}, {"values": [0, 0, .1, 0, 0, 0]},
    {"ttl_ms": 5000}, {"ttl_ms": 0}, {"obs_stamp_ms": None}, {"stamp_ms": 99999}, {"obs_stamp_ms": 99500},
    {"stamp_ms": 100001}, {"schema": "other"}, {"mode": "joint"}, {"frame": "map"}, {"priority": True},
    {"units": {"angular": "deg/s"}}, {"control_interface": {"dof": 3}}, {"source": " "}, {"gripper": .3},
])
def test_invalid_not_forwarded(clock, bad):
    gate = TwistGate()
    with suppress(ValueError):
        assert gate.submit(command(1, **bad)) is None
    assert gate.values == ZERO


def sample():
    stamp = N(sec=100, nanosec=0)
    header = N(stamp=stamp, frame_id="odom")
    owner = N(name="", priority=0, timeout=0)
    state = N(header=header, form_state=N(current_form=2), is_fallen=False, lift_state=N(is_lifted=False),
              is_moving=False, posture=N(roll=0., pitch=0.), motion_status=N(player_state=N(value=0)),
              held_state=N(hand_held=1, is_held=False), fsm_state=N(current_state=2),
              action_info=N(action_desc="BIPED_WALK_RUN", current_action=N(value=1002), status=N(value=100)),
              input_source=owner)
    odom = N(header=header, child_frame_id="base_link",
             pose=N(pose=N(position=N(x=0., y=0., z=0.), orientation=N(x=0., y=0., z=0., w=1.))),
             twist=N(twist=N(linear=N(x=0., y=0.), angular=N(z=0.))))
    motion = N(sample=(100., state), state={"busy": False})
    io = Mock()
    io.read.return_value = state.action_info, owner
    engine = ServoMotion(motion, io)
    engine.observe_odom(odom)
    engine.observe_battery(N(header=header, status=4, remaining_capacity_percentage=90, power_request=0))
    return engine, state, owner


def send(engine, action="frame", values=(.2, 0., 0., 0., 0., 0.), token="one", seq=1):
    return engine.handle(token, action, dict(values=values, expires=time.monotonic()+.2, source="navi", seq=seq),
                         time.monotonic()+.2)


def run_live():
    engine, state, owner = sample()
    assert send(engine, "open")["ok"]
    assert send(engine)["state"] == "priming"
    engine.io.publish.assert_called_once_with((0., 0., 0.))
    owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
    assert send(engine, seq=2)["published"] == [.2, 0., 0.]
    return engine, state, owner


@pytest.mark.parametrize("fault", [
    "battery", "battery_low", "charging", "odom", "age", "frame_id", "vy", "wz", "rc", "fall", "held",
    "conflict", "fsm", "tilt", "estop", "unknown", "lift", "player", "moving", "stand", "transition",
])
def test_deny_before_source_or_publish(clock, fault):
    engine, state, owner = sample()
    odom = engine.odom[1]
    if fault == "battery":
        engine.battery = None
    if fault == "battery_low":
        engine.battery[1].remaining_capacity_percentage = 25
    if fault == "charging":
        engine.battery[1].status = 1
    if fault == "odom":
        engine.odom = None
    if fault == "age":
        clock[0] += .51
    if fault == "frame_id":
        odom.child_frame_id = "camera"
    if fault == "vy":
        odom.twist.twist.linear.y = float("nan")
    if fault == "wz":
        odom.twist.twist.angular.z = .1
    if fault == "rc":
        owner.name = "rc"
    if fault == "fall":
        state.is_fallen = True
    if fault == "held":
        state.held_state.hand_held = 0
    if fault == "conflict":
        engine.io.read.return_value = N(action_desc="PASSIVE_DEFAULT", current_action=N(value=1), status=N(value=100)), owner
    if fault == "fsm":
        state.fsm_state.current_state = 4
    if fault == "tilt":
        state.posture.roll = 1.
    if fault == "estop":
        state.action_info.current_action.value = 2
    if fault == "unknown":
        state.action_info.current_action.value = 0
    if fault == "lift":
        state.lift_state.is_lifted = True
    if fault == "player":
        state.motion_status.player_state.value = 2
    if fault == "moving":
        state.is_moving = True
    if fault == "stand":
        state.action_info.action_desc = "BIPED_STAND_DEFAULT"
    if fault == "transition":
        state.action_info.status.value = 200
    assert not send(engine, "open")["ok"]
    assert not send(engine)["ok"]
    engine.io.publish.assert_not_called()
    engine.io.register.assert_not_called()


@pytest.mark.parametrize("reason", ["owner", "battery", "drop", "tilt", "expiry", "expired_ipc", "overflow"])
def test_watchdogs_and_takeover_lock(clock, reason):
    engine, state, owner = run_live()
    if reason == "owner":
        owner.name = "rc"
    if reason == "battery":
        engine.battery = None
    if reason == "drop":
        state.is_fallen = True
    if reason == "tilt":
        state.posture.pitch = 1.
    if reason == "expiry":
        clock[0] += .2
    if reason == "expired_ipc":
        engine.handle("one", "frame", dict(values=(.2, 0, 0, 0, 0, 0), expires=99.), 100.1)
    if reason == "overflow":
        engine.odom[1].twist.twist.linear.y = .51
    engine.tick()
    assert engine.io.publish.call_args.args[0] == (0., 0., 0.)
    assert engine.io.register.call_args.args[0] is False
    assert not send(engine, seq=3)["ok"]
    assert not send(engine, token="stale")["ok"]
    assert len(engine.io.publish.call_args_list) == 3


@pytest.mark.parametrize("fault", ["publish", "register"])
def test_failed_stop_never_rearms(clock, fault):
    engine, state, owner = run_live()
    getattr(engine.io, fault).side_effect = RuntimeError("stop failed")
    result = send(engine, values=ZERO, seq=3) if fault == "publish" else send(engine, "close")
    assert not result["ok"] and result["stop_fault"] and result["execution_confirmed"] is False
    assert not send(engine, "close")["ok"]
    assert not send(engine, "open", token="two")["ok"]
    assert not send(engine, seq=4)["ok"]


def test_body_reservation_and_manual_interrupt(clock):
    engine, _, _ = run_live()
    sent = []
    session = LinkSession(Mock(), sent.append, engine.motion, servo=engine)
    session.handle("reserve_teaching", "r1", "rec", 101.)
    assert not sent[-1][-1]["body_idle"]
    session.handle("motion", "r2", ("wave", "preset"), 101.)
    assert not sent[-1][-1]["accepted"]
    session.handle("locomotion", "r3", ("move", {"_tool_name": "loco"}), 101.)
    assert not sent[-1][-1]["accepted"]
    session.handle("locomotion", "r4", ("stop_move", {"_tool_name": "loco"}), 101.)
    assert not sent[-1][-1]["ok"]
    assert engine.io.publish.call_args.args[0] == (0., 0., 0.)


def test_only_new_still_samples_confirm_a_stop(clock):
    engine, state, owner = run_live()
    result = send(engine, "close")
    assert result["state"] == "stopping" and not result["standstill_confirmed"]
    owner.name = ""
    assert not send(engine, "open", token="two")["ok"]
    for delta in (.1, .3, .5, .72):
        clock[0] = 100. + delta
        state.header.stamp.nanosec = int(delta * 1e9) - 10
        engine.motion.sample = clock[0], state
        engine.observe_odom(engine.odom[1])
        engine.tick()
    assert send(engine, "info")["standstill_confirmed"] is True
    assert send(engine, "open", token="two")["ok"]
    assert not send(engine, token="one")["ok"]


def test_unconfirmed_stop_latches_after_time_budget(clock):
    engine, _, _ = run_live()
    send(engine, "close")
    clock[0] += 4.1
    status = send(engine, "info")
    assert status["state"] == "error" and "未确认停稳" in status["stop_fault"]
    assert not send(engine, "open", token="two")["ok"]


def test_failed_registration_is_not_automatically_retried(clock):
    engine, _, _ = sample()
    send(engine, "open")
    engine.io.register.side_effect = TimeoutError("late ack")
    assert not send(engine)["ok"]
    assert not send(engine, seq=2)["ok"]
    assert not send(engine, "close")["ok"]
    engine.io.register.assert_called_once()
    engine.io.publish.assert_not_called()


def test_expired_during_ownership_handshake(clock):
    engine, state, owner = sample()
    assert send(engine, "open")["ok"]
    assert send(engine)["state"] == "priming"
    owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300

    def slow_read(deadline):
        clock[0] = deadline + .001
        return state.action_info, owner

    engine.io.read.side_effect = slow_read
    assert not send(engine, seq=2)["ok"]
    assert all(not any(c.args[0]) for c in engine.io.publish.call_args_list)


def test_driver_to_session_restart_and_old_callbacks(clock):
    old, _, _ = sample()
    session = [old]
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    card.link.request.side_effect = lambda kind, args, timeout: session[0].handle(*args, time.monotonic() + timeout)
    assert card.dispatch("start", {"input_topic": TOPIC, "confirm": True, "dry_run": False})["state"] == "running"
    old_gate = card.gate
    session[0], _, _ = sample()
    card._receive(old_gate, json.dumps(command(1)))
    assert card.dispatch("info", {})["state"] == "error"
    card._receive(old_gate, json.dumps(command(2)))
    session[0].io.publish.assert_not_called()
    session[0].io.register.assert_not_called()


def test_preflight_failure_does_not_lock_out_dry_run(clock):
    engine, state, owner = sample()
    owner.name = "rc"
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    card.link.request.side_effect = lambda kind, args, timeout: engine.handle(*args, time.monotonic() + timeout)
    result = card.dispatch("start", {"input_topic": TOPIC, "confirm": True, "dry_run": False})
    assert result["state"] == "error" and "rc" in result["message"]
    assert not engine.busy
    assert card.dispatch("start", {"input_topic": TOPIC})["dry_run"] is True
    engine.io.publish.assert_not_called()


@pytest.mark.parametrize("repeat", ["both", "odom", "motion"])
def test_replayed_feedback_cannot_release_the_base(clock, repeat):
    engine, state, owner = run_live()
    send(engine, "close")
    owner.name = ""
    odom = deepcopy(engine.odom[1])
    for received, source in ((.1, .1), (.3, .24), (.5, .24), (.72, .24)):
        clock[0] = 100. + received
        state.header.stamp.nanosec = int((received if repeat == "odom" else source) * 1e9) - 10
        odom.header.stamp.nanosec = int((received if repeat == "motion" else source) * 1e9) - 10
        engine.motion.sample = clock[0], state
        engine.observe_odom(odom)
        engine.tick()
    status = send(engine, "info")
    assert status["standstill_confirmed"] is False, status
    assert not send(engine, "open", token="two")["ok"]


@pytest.mark.parametrize("invalid", [{"frame": "map"}, {"units": {"linear": "cm/s", "angular": "rad/s", "time": "s"}},
                                    {"control_interface": {"units": {"linear": "m/s", "angular": "deg/s"}}}])
def test_wrong_units_and_frame_are_not_forwarded(clock, invalid):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    card.link.request.return_value = {"ok": True, "state": "running"}
    assert card.dispatch("start", {"input_topic": TOPIC, "dry_run": False, "confirm": True})["state"] == "running"
    card._receive(card.gate, json.dumps(command(1, **invalid)))
    assert card.gate.last["verdict"] == "rejected"
    card.link.request.assert_called_once()


def test_new_frame_after_expiry_before_timer(clock):
    gate = TwistGate()
    gate.submit(command(1, .5))
    clock[0] += .1
    gate.submit(command(2, .5, ttl_ms=50))
    assert gate.values[0] == .4
    clock[0] = 100.15
    gate.submit(command(3, .5))
    assert gate.values[0] == .2
    clock[0] = 100.
    engine, _, _ = run_live()
    clock[0] = engine.expires
    assert not send(engine, seq=3)["ok"]
    assert [c.args[0] for c in engine.io.publish.call_args_list] == [(0., 0., 0.), (.2, 0., 0.), (0., 0., 0.)]


@pytest.mark.parametrize("failure", ["zero", "death", "ipc"])
def test_parent_keeps_interlock_after_child_loss(clock, failure):
    link = VendorLink(93)
    engine, _, owner = sample()
    engine.motion.handle = Mock(return_value={"accepted": True})
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    with ThreadPoolExecutor(max_workers=1) as worker:
        def connect():
            link._conn = Mock(send=Mock(side_effect=lambda packet: worker.submit(session.handle, *packet)))
            link._ready = True

        connect()
        assert link.request("servo", ("one", "open", {}), .3)["ok"]
        payload = dict(values=(.2, 0., 0., 0., 0., 0.), expires=100.2, source="navi", seq=1)
        assert link.request("servo", ("one", "frame", payload), .3)["state"] == "priming"
        owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
        assert link.request("servo", ("one", "frame", dict(payload, seq=2)), .3)["ok"]
        if failure == "zero":
            engine.io.publish.side_effect = RuntimeError("zero publish failed")
            assert link.request("servo", ("one", "close", {}), .3)["stop_fault"]
        if failure == "ipc":
            link._conn.send.side_effect = BrokenPipeError("lost")
            assert link.request("servo", ("one", "close", {}), .3)["state"] == "unknown"
        link._lost(Mock(is_alive=Mock(return_value=False)), link._conn)
        new, _, _ = sample()
        new.motion.handle = Mock(return_value={"accepted": True})
        session = LinkSession(Mock(), link._route, new.motion, servo=new)
        connect()
        assert not link.reserve_teaching("new_recording")
        assert link.request("locomotion", ("move", {"_tool_name": "loco"}), .3)["accepted"] is False
        assert link.request("motion", ("wave", "preset"), .3)["accepted"] is False
        assert not link.request("servo", ("two", "open", {}), .3)["ok"]
        new.motion.handle.assert_not_called()
        assert not link._conn.send.called


def test_parent_releases_only_after_positive_confirmation(clock):
    link = VendorLink(93)
    engine, state, owner = sample()
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    with ThreadPoolExecutor(max_workers=1) as worker:
        link._conn = Mock(send=lambda packet: worker.submit(session.handle, *packet))
        link._ready = True

        def call(action, **args):
            return link.request("servo", ("one", action, args), .3)

        owner.name = "rc"
        assert not call("open")["ok"]
        assert link.reserve_teaching("refused")
        link.release_teaching("refused")
        owner.name = ""
        assert call("open")["ok"]
        assert call("close")["ok"] and link.reserve_teaching("unused")
        link.release_teaching("unused")
        assert call("open")["ok"]
        payload = dict(values=(.2, 0., 0., 0., 0., 0.), expires=100.2, source="navi")
        assert call("frame", seq=1, **payload)["state"] == "priming"
        owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
        assert call("frame", seq=2, **payload)["ok"]
        assert call("close")["state"] == "stopping"
        assert not link.reserve_teaching("early")
        owner.name = ""
        for delta in (.1, .3, .5, .72):
            clock[0] = 100. + delta
            state.header.stamp.nanosec = int(delta * 1e9) - 10
            engine.motion.sample = clock[0], state
            engine.observe_odom(engine.odom[1])
            result = call("info")
        assert result["standstill_confirmed"] is True
        assert link.reserve_teaching("after")


@pytest.mark.parametrize("source_at_third", [.12, .7, 0.])
def test_backwards_future_and_old_samples_break_confirmation(clock, source_at_third):
    engine, state, owner = run_live()
    send(engine, "close")
    owner.name = ""
    for received, source in ((.1, .1), (.3, .24), (.5, source_at_third), (.72, .72)):
        clock[0] = 100. + received
        state.header.stamp.nanosec = max(0, int(source * 1e9) - 10)
        engine.motion.sample = clock[0], state
        engine.observe_odom(engine.odom[1])
        engine.tick()
    assert send(engine, "info")["standstill_confirmed"] is False
    assert not send(engine, "open", token="two")["ok"]


def test_timeout_and_late_reply_preserve_interlock():
    link = VendorLink(93)
    link._ready, link._conn = True, Mock()
    assert link.request("servo", ("one", "open", {}), .02)["state"] == "unknown"
    rid = link._conn.send.call_args.args[0][1]
    link._route(("reply", rid, {"ok": True, "state": "idle", "standstill_confirmed": True}))
    assert not link.reserve_teaching("no")
    assert not link.request("servo", ("two", "open", {}), .2)["ok"]
    assert not link.request("locomotion", ("move", {}), .2)["accepted"]
    link._conn.send.assert_called_once()
