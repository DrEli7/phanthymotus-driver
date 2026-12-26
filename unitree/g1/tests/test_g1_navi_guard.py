"""Offline Navi stream regressions. No ROS graph or hardware SDK."""
from __future__ import annotations

import ast
import importlib.util
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from common import lifecycle

BASE = Path(__file__).resolve().parents[1]
TOPIC = "/actucore/navi/cmd"
SPEC = importlib.util.spec_from_file_location("g1_navi_servo", BASE / "loco_servo.py")
servo = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(servo)


def frame(seq=1, vx=0.6, wz=0., **fields):
    now = int(time.time() * 1000)
    command = dict(schema="motus.control/1", mode="twist", dof=6,
                   values=[vx, 0., 0., 0., 0., wz], seq=seq, source="mcp__actucore__navi",
                   stamp_ms=now, obs_stamp_ms=now, ttl_ms=200, priority=50)
    command.update(fields)
    return SimpleNamespace(data=json.dumps(command))


def open_card(dry=False):
    client = Mock()
    client.SetVelocity.return_value = client.StopMove.return_value = 0
    card = servo.G1LocoServoPlugin({"dry_run": dry}, "g1", Mock(), client,
                                   lambda: {"ts": time.time(), "fsm_id": 500})
    card._open = Mock()
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "ready"
    return card, client


@pytest.mark.parametrize("args", [
    {}, {"input_topics": [TOPIC, "/second"], "input_topic": TOPIC},
    {"input_topic": TOPIC, "input_topics": "bad"}, {"input_topics": [1]},
    {"input_topic": TOPIC, "require_standing": "false"},
])
def test_invalid_start_does_not_enable_live_stream(args):
    card, client = open_card(True)
    assert card.dispatch("start", dict(args, dry_run=False))["state"] == "error"
    card._on_message(frame())
    assert card._info()["dry_run"]
    client.SetVelocity.assert_not_called()


def test_slew_from_rest_valid_zero_axis_then_stop():
    card, client = open_card()
    for i in range(1, 5):
        card._on_message(frame(i))
    assert client.SetVelocity.call_args_list[0].args[0] == pytest.approx(0.15)
    assert client.SetVelocity.call_args.args[0] == pytest.approx(0.6)
    card._on_message(frame(5, vx=0., wz=0.25))
    assert client.SetVelocity.call_args.args[:3] == (0., 0., 0.25)
    card._on_message(frame(6, vx=0.))
    assert client.SetVelocity.call_count == 5
    client.StopMove.assert_called_once()


@pytest.mark.parametrize("fields", [
    {"vx": 4.}, {"vx": True}, {"vx": float("nan")}, {"source": "another"},
    {"seq": 1}, {"seq": -1}, {"ttl_ms": 301}, {"obs_stamp_ms": None},
    {"obs_stamp_ms": 1}, {"stamp_ms": 10**15}, {"gripper": "bad"},
    {"values": [0., 0., 1., 0., 0., 0.]},
])
def test_rejected_command_cannot_be_slew_clamped_into_motion(fields):
    card, client = open_card()
    card._on_message(frame())
    card._on_message(frame(**{"seq": 2, **fields}))
    assert client.SetVelocity.call_count == 1
    client.StopMove.assert_called_once()
    assert card._info()["last"]["verdict"] == "REFUSED"


@pytest.mark.parametrize("ret", [9, False, None, TimeoutError()])
def test_unconfirmed_brake_needs_explicit_confirmed_stop(ret):
    card, client = open_card()
    card._on_message(frame())
    client.StopMove.side_effect = [ret, ret, 0]
    assert card.dispatch("pause", {})["state"] == "error"
    assert card.dispatch("resume", {})["state"] == "error"
    card._on_message(frame(2))
    assert client.SetVelocity.call_count == 1
    assert card.dispatch("stop", {})["state"] == "error"
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert card.dispatch("start", {"input_topics": [TOPIC]})["state"] == "ready"


def test_sdk_failure_is_not_an_applied_velocity():
    card, client = open_card()
    client.SetVelocity.side_effect = TimeoutError()
    card._on_message(frame())
    client.StopMove.assert_called_once()
    assert card._info()["last"]["verdict"] == "REFUSED"


def test_live_dry_handoff_brakes_and_discards_pre_resume_frames():
    card, client = open_card()
    card._on_message(frame())
    assert card.dispatch("config", {"dry_run": True})["ok"]
    client.StopMove.assert_called_once()
    assert not card.dispatch("config", {"dry_run": 0})["ok"]
    card.dispatch("config", {"dry_run": False})
    card.dispatch("pause", {})
    card.dispatch("resume", {})
    card._on_message(frame(2, stamp_ms=card._since_ms - 1))
    assert client.SetVelocity.call_count == 1
    card._on_message(frame(3))
    assert client.SetVelocity.call_args.args[0] == pytest.approx(0.15)


def test_timer_checks_expiry_and_ignores_previous_subscription():
    card, client = open_card()
    old_sink = card._sink
    now = 1000
    old_sink._clock = lambda: now
    card._on_message(frame(ttl_ms=100))
    now += 101
    card._tick()
    client.StopMove.assert_called_once()
    card.dispatch("stop", {})
    card.dispatch("start", {"input_topic": "/updated"})
    card._on_message(frame(9), old_sink)
    assert client.SetVelocity.call_count == 1
    card._on_message(frame())
    assert client.SetVelocity.call_count == 2


def test_bundle_registration_and_dispatch(monkeypatch):
    # Load the real bundle without importing ROS and hardware modules.
    src = (BASE / "main.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    tree.body = [node for node in tree.body if isinstance(node, ast.ClassDef)
                 and node.name == "G1DeviceBundle"]
    env = {"_lifecycle": lifecycle}
    exec(compile(tree, "main.py", "exec"), env)
    bundle = env["G1DeviceBundle"]
    fake = Mock()
    fake.get_tools.return_value = []
    fake.is_base_available.return_value = {"available": True}
    fake.node.get_fsm.return_value = {"ts": time.time(), "fsm_id": 500}
    device = SimpleNamespace(LocoStatePlugin=Mock(return_value=fake),
                             LocoPlugin=Mock(return_value=fake), StatePlugin=Mock())
    monkeypatch.setitem(sys.modules, "device", device)
    monkeypatch.setitem(sys.modules, "loco_servo", servo)
    monkeypatch.setitem(sys.modules, "unitree_sdk2py.g1.loco.g1_loco_client",
                        SimpleNamespace(LocoClient=Mock(return_value=Mock(StopMove=Mock(return_value=0)))))
    monkeypatch.setattr(servo.G1LocoServoPlugin, "_open", Mock())
    actual = yaml.safe_load((BASE / "config.yaml").read_text(encoding="utf-8"))["plugins"]
    for cfg, dry_run in [(actual["loco_servo"], True), (None, True),
                         ({"dry_run": False}, True), ({"enabled": False}, None),
                         ({"enabled": True, "dry_run": False}, False)]:
        plugins = {"loco": actual["loco"], "smart_motion": {"enabled": False}}
        if cfg is not None:
            plugins["loco_servo"] = cfg
        driver = bundle({"plugins": plugins}, "test", Mock(), Mock(), Mock(), Mock(), Mock())
        tools = [t for t in driver.get_all_tools() if t["name"] == "loco_servo"]
        if dry_run is None:
            assert tools == []
            continue
        assert len(tools) == 1
        assert set(tools[0]["inputSchema"]["x-action-params"]) == {"pause", "resume"}
        start = driver.dispatch("loco_servo", {"action": "start", "input_topic": TOPIC})
        assert start["dry_run"] is dry_run
        assert driver.dispatch("loco_servo", {"action": "config", "dry_run": not dry_run})["ok"]
        assert driver.dispatch("loco_servo", {"action": "info"})["dry_run"] is not dry_run



def test_rejected_config_cannot_persist_disabled_standing_check():
    card, client = open_card()
    card._on_message(frame())
    client.StopMove.return_value = 9
    result = card.dispatch("config", {"require_standing": False, "rotate_only": True})
    assert result["code"] == "STOP_UNCONFIRMED"
    assert card._info()["require_standing"]
    assert not card._info()["rotate_only"]
    client.StopMove.return_value = 0
    card.dispatch("stop", {})
    card.dispatch("start", {"input_topic": TOPIC})
    card._fsm_reader = lambda: {}
    card._on_message(frame())
    assert client.SetVelocity.call_count == 1


@pytest.mark.parametrize("stop_code", [0, 9])
def test_arriving_frame_checks_expiry_before_overwriting_lease(stop_code):
    card, client = open_card()
    now = 1000
    card._sink._clock = lambda: now
    card._on_message(frame())
    client.StopMove.return_value = stop_code
    now += 201
    card._on_message(frame(2))
    client.StopMove.assert_called_once()
    assert client.SetVelocity.call_count == (2 if stop_code == 0 else 1)
    vx, vy, wz, duration = client.SetVelocity.call_args.args
    assert vx == pytest.approx(0.15)
    assert 0 < duration <= 0.2


@pytest.mark.parametrize("dry", [True, False])
def test_stale_timer_after_switch_or_resume_cannot_brake_idle_base(dry):
    card, client = open_card(dry)
    now = 1000
    card._sink._clock = lambda: now
    card._on_message(frame())
    if dry:
        assert card.dispatch("config", {"dry_run": False})["ok"]
    else:
        card.dispatch("pause", {})
        card.dispatch("resume", {})
    now += 201
    card._tick()
    assert client.StopMove.call_count == (0 if dry else 1)


@pytest.mark.parametrize("fields", [
    {"source": "mcp__actucore__navi_head"}, {"frame": "map"},
    {"control_interface": {"frame": "map"}}, {"seq": 10 ** 350},
    {"stamp_ms": 10 ** 350}, {"vx": 10 ** 350},
])
def test_invalid_first_frame_never_moves(fields):
    card, client = open_card()
    card._on_message(frame(**fields))
    client.SetVelocity.assert_not_called()
    client.StopMove.assert_not_called()


def test_same_topic_twice_is_still_two_connections():
    card, _ = open_card()
    card.dispatch("stop", {})
    result = card.dispatch("start", {"input_topic": TOPIC, "input_topics": [TOPIC, TOPIC]})
    assert result["state"] == "error"


def test_failed_handoff_blocks_both_owners_but_not_stop_or_emergency():
    card, client = open_card()
    card._on_message(frame())
    client.StopMove.return_value = 9
    src = (BASE / "device.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    tree.body = [node for node in tree.body if isinstance(node, ast.ClassDef)
                 and node.name == "LocoPlugin"]
    env = {"_SMS": Mock()}
    exec(compile(tree, "device.py", "exec"), env)
    loco = env["LocoPlugin"].__new__(env["LocoPlugin"])
    loco._smart_motion = Mock()
    loco._client = client
    loco.set_loco_servo(card)
    assert "error" in loco.dispatch("move", {"vx": .2})
    loco._smart_motion.move.assert_not_called()
    assert "error" in loco.dispatch("switch_mode_expert", {"fsm_id": 500})
    client.SetFsmId.assert_not_called()
    from unitree.g1.loco_relative_move import LocoRelativeMovePlugin
    backend = Mock()
    check = Mock()
    point = LocoRelativeMovePlugin({}, backend, Mock(), can_start=check)
    point.set_loco_servo(card)
    assert "error" in point.dispatch("move", {"x": .5})
    check.assert_not_called()
    backend.command.assert_not_called()
    assert point.active is None
    loco.dispatch("stop_move", {})
    loco._smart_motion.stop.assert_called_once()
    loco.dispatch("emergency_stop", {})
    client.Damp.assert_called_once()
