"""Offline contract, guard and transport checks. No ROS discovery or hardware."""
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import base_drive
import loco_servo as servo
import main
import q5_sdk_client
import servo_guard as guard
from joint_limits import JOINT_LIMITS


# Synthetic test measurements only.
def calibration():
    return {"half_width_m": .45, "half_length_m": .47, "teleop_idle": "sim_idle",
            "controller_node": "/sim_controller",
            "step_vx_mps": .03, "step_wz_radps": .05, "still_vx_mps": .01,
            "still_vy_mps": .01, "still_wz_radps": .01,
            "pose_rad": {key: [max(lo, -.1), min(hi, .1)]
                         for key in guard.POSE for lo, hi in [JOINT_LIMITS[key]]}}


def odometry(now):
    return NS(header=NS(frame_id="odom", stamp=NS(sec=now // 1000, nanosec=(now % 1000) * 1000000)),
              pose=NS(pose=NS(position=NS(x=0., y=0., z=0.), orientation=NS(x=0.,y=0.,z=0.,w=1.))),
              child_frame_id="base_link", twist=NS(twist=NS(
                  linear=NS(x=0., y=0.), angular=NS(z=0.))))


def message(now, seq=1, vx=.2, wz=.3, **kw):
    msg = dict(schema="motus.control/1", mode="twist", dof=6, source="mcp__actucore__navi",
               seq=seq, priority=50, stamp_ms=now, obs_stamp_ms=now, ttl_ms=200,
               values=[vx, 0., 0., 0., 0., wz])
    msg.update(kw)
    return msg


@pytest.fixture
def rig(monkeypatch):
    bus = NS(time=1_000_000)
    monkeypatch.setenv("ROS_DOMAIN_ID", "211")
    monkeypatch.setattr(servo, "_ms", lambda: bus.time)
    monkeypatch.setattr(servo, "_wall", lambda: bus.time)
    monkeypatch.setattr(servo, "Input", lambda topic: Mock())
    client = bus.client = Mock()
    client.servo_publishers.return_value = 1
    client.servo_controller.return_value = True
    client.servo_lifecycle_active.return_value = True
    shared = dict(received_at_ms=bus.time, message_timestamp_ms=bus.time, available=True, fresh=True)
    bus.fsm = dict(shared, state=4)
    bus.battery = dict(shared, percentage=80, present=True, power_supply_status=2)
    client.sensor_snapshot.side_effect = {"robot_status": bus.fsm, "battery": bus.battery}.get
    bus.pose = {name: 0. for name in guard.POSE}
    client.snapshot.return_value = dict(shared, position_unit="rad", joints=bus.pose)
    bus.odom = NS(servo_sample=(odometry(bus.time), time.monotonic()))
    bus.teleop = NS(servo_sample=(NS(data="sim_idle"), time.monotonic()))
    base = bus.base = base_drive.Plugin({}, "test", None, client)
    base._driver = Mock()
    base._driver.get_status.return_value = dict(subproc_alive=True, publisher_ready=True)
    bus.writes = []
    def write(vx, wz, deadline):
        bus.writes.append((vx, wz, deadline))
        return True
    base._driver.servo.side_effect = write
    bus.plugin = p = servo.Plugin(dict(enabled=True, allow_live=True, calibration=calibration()),
                                 "test", None, client)
    p.bind(base, bus.odom, bus.teleop)
    original = servo.threading.Thread
    monkeypatch.setattr(servo.threading, "Thread", Mock())
    yield bus
    monkeypatch.setattr(servo.threading, "Thread", original)


def start(rig, **config):
    p = rig.plugin
    assert p.dispatch("config", {"dry_run": False, **config})["ok"]
    assert p.dispatch("start", {"input_topics": ["/one"]})["state"] == "running"
    rig.time += 1
    return p


def test_manifest_mounted_missing_disabled_and_no_boot_action():
    cfg = yaml.safe_load(Path(main.__file__).with_name("config.yaml").read_text(encoding="utf-8"))
    assert cfg["plugins"]["loco_servo"]["enabled"] is True
    assert cfg["plugins"]["loco_servo"]["allow_live"] is False
    for block, expected in [({}, 1), ({"loco_servo": {}}, 1),
                            ({"loco_servo": {"enabled": False}}, 0),
                            ({"loco_servo": {"enabled": "false"}}, 0),
                            ({"loco_servo": cfg["plugins"]["loco_servo"]}, 1)]:
        bundle = main.Q5Bundle({"plugins": block}, "test", None, Mock())
        bundle.start_all()
        assert len(bundle.get_all_tools()) == expected
        if expected:
            info = bundle.dispatch("loco_servo", {"action": "info"})
            assert info["state"] == "idle" and info["dry_run"]
            assert "footprint" not in info["control_interface"]
            assert not bundle.dispatch("loco_servo", {"action": "config", "dry_run": False})["ok"]
            assert "resume" not in bundle.get_all_tools()[0]["inputSchema"]["x-action-params"]


@pytest.mark.parametrize("args", [{}, {"input_topics": ["/one", "/two"]}, {"input_topic": "relative"},
                                  {"input_topic": "/one", "input_topics": ["/two"]},
                                  {"input_topic": "/a//b"}, {"input_topics": []}])
def test_reject_bad_wiring(rig, args):
    assert rig.plugin.dispatch("start", args)["state"] == "error"
    assert not rig.writes


def test_dry_run_and_disallowed_live_switch(rig):
    p = rig.plugin
    assert p.dispatch("start", {"input_topic": "/one"})["dry_run"]
    rig.time += 1
    p._accept(message(rig.time))
    assert p.simulated == 1
    assert not p.dispatch("config", {"require_fsm_ready": False})["ok"]
    assert not p.dispatch("config", {"dry_run": False})["ok"]
    p.stop()
    assert not rig.writes


def test_step_cancel_each_axis_expiry_and_new_session(rig):
    p = start(rig)
    assert p.interface()["footprint"]["half_length"] == .47
    assert p.interface()["limits"]["upper"][1:5] == [0.] * 4
    old = p.receiver
    for seq, pair in enumerate([(.2, .3), (.2, .3), (0., .3), (.2, 0.), (0., 0.)], 1):
        p._accept(message(rig.time, seq, *pair))
        rig.time += 100
    assert [w[:2] for w in rig.writes] == [(.03, .05), (.06, .1), (0., .05 * 3), (.03, 0.), (0., 0.)]
    assert p.dispatch("pause", {})["state"] == "error"  # only pre-brake feedback
    assert rig.base.servo_owner is p
    rig.client.snapshot.return_value.update(received_at_ms=rig.time, message_timestamp_ms=rig.time)
    rig.odom.servo_sample = odometry(rig.time), time.monotonic()
    assert p.dispatch("pause", {})["state"] == "paused"
    assert rig.base.servo_owner is None
    assert p.dispatch("resume", {})["state"] == "running"
    old.read.return_value = json.dumps(message(rig.time + 1, seq=99))
    rig.time += 1
    p._read(old)
    p._accept(message(rig.time - 5))
    assert len(rig.writes) == 5
    p._accept(message(rig.time))
    assert rig.writes[-1][:2] == (.03, .05)
    rig.time += 200
    p._tick()
    assert rig.writes[-1][:2] == (0., 0.)
    assert p.state == "paused"


@pytest.mark.parametrize("change", [
    {"source": "rogue"}, {"mode": "joint_position"}, {"schema": "other"}, {"values": [0.]},
    {"vx": .8}, {"wz": 1.}, {"vx": True}, {"vx": math.nan}, {"vx": float("inf")},
    {"values": [.1, .01, 0, 0, 0, 0]}, {"values": [0, 0, 0, .01, 0, .1]},
    {"ttl_ms": 301}, {"stamp_ms": 1_000_002}, {"obs_stamp_ms": 999_501},
    {"obs_stamp_ms": None}, {"seq": True}, {"seq": -1}, {"seq": 2.4}, {"stamp_ms": 999_990}])
def test_invalid_commands_never_reach_transport(rig, change):
    p = start(rig)
    p._accept(message(rig.time, **change))
    assert not rig.writes and p.refused == 1


def test_duplicate_and_owner_protection(rig):
    p = start(rig)
    p._accept(message(rig.time))
    assert rig.base.dispatch("forward", {})["code"] == "BASE_IN_USE"
    rig.time += 100
    p._accept(message(rig.time))
    assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]
    assert p.state == "paused"
    assert rig.base.dispatch("move", {})["code"] == "BASE_IN_USE"


def test_existing_manual_owner_and_pause_from_base_cancel(rig):
    p = rig.plugin
    rig.base._active_action = {"action_id": "manual"}
    assert not p.dispatch("start", {"input_topic": "/one"})["ok"]
    rig.base._active_action = None
    start(rig)
    p._accept(message(rig.time))
    rig.base.dispatch("cancel", {})
    assert p.state == "paused" and rig.writes[-1][:2] == (0., 0.)


def test_rotate_and_replay_never_revive_translation(rig):
    p = start(rig, rotate_only=True)
    p._accept(message(rig.time))
    assert rig.writes[-1][:2] == (0., .05)
    assert not p.dispatch("config", {"rotate_only": False})["ok"]
    rig.time += 100
    p._accept(message(rig.time, seq=2, wz=0.))
    assert rig.writes[-1][:2] == (0., 0.)


@pytest.mark.parametrize("bad", ["stop", "move", "raise"])
def test_write_failure_latches_both_cards(rig, bad):
    p = start(rig)
    def fail(vx, wz, deadline):
        rig.writes.append((vx, wz))
        if bad == "raise":
            raise OSError("lost")
        return bool(vx or wz) == (bad == "stop")
    rig.base._driver.servo.side_effect = fail
    p._accept(message(rig.time, seq=1, vx=.1, wz=0.))
    if bad == "stop":
        rig.time += 100
        p._accept(message(rig.time, seq=2, vx=0., wz=0.))
        assert p.last["stop_write"] == "failed" and p.last["sink_verdict"] == "applied"
    else:
        assert p.last["motion_write"] == "failed"
    assert p.last["verdict"] == ("write_failed" if bad == "move" else "stop_failed")
    assert rig.writes == [(.03, 0.), (0., 0.)]
    assert p.fault and p.state == "paused"
    for action in ("resume", "stop", "start"):
        assert not p.dispatch(action, {"input_topic": "/one"})["ok"]
    assert not rig.base.dispatch("move", {})["ok"]
    assert len([w for w in rig.writes if any(w)]) == 1


@pytest.mark.parametrize("next_ack", [True, False])
def test_zero_failure_only_one_request_and_no_false_applied(rig, next_ack):
    p = start(rig)
    p._accept(message(rig.time))
    assert p.last["verdict"] == "published"
    rig.base._driver.servo.reset_mock()
    rig.base._driver.servo.side_effect = [False, next_ack]
    rig.time += 100
    p._accept(message(rig.time, seq=2, vx=0., wz=0.))
    rig.base._driver.servo.assert_called_once_with(0., 0., None)
    last = p.dispatch("info", {})["last"]
    assert last["sink_verdict"] == "applied"
    assert last["verdict"] == "stop_failed" and last["stop_write"] == "failed"
    assert p.fault and p.state == "paused" and rig.base.servo_owner is p


@pytest.mark.parametrize("case,reason", [
    ("absent", "missing"), ("conflict", "conflict"), ("nan", "invalid"),
    ("frame", "invalid"), ("old", "stale"), ("future", "invalid"), ("pose", "位姿"),
    ("vy", "over_limit"), ("vx", "over_limit"), ("wz", "over_limit"),
    ("estop", "FSM"), ("battery", "电池"), ("joint", "姿态"),
    ("lifecycle", "motion_manager"), ("teleop", "遥操作"), ("subscriber", "底盘控制器")])
def test_guard_denies_unknown_and_unsafe(rig, case, reason):
    msg = rig.odom.servo_sample[0]
    if case == "absent":
        rig.odom.servo_sample = None
    elif case == "conflict":
        rig.client.servo_publishers.return_value = 2
    elif case == "nan":
        msg.twist.twist.linear.x = math.nan
    elif case == "frame":
        msg.child_frame_id = "map"
    elif case == "pose":
        msg.pose.pose.orientation.w = 0.
    elif case == "old":
        msg.header.stamp.sec -= 1
    elif case == "future":
        msg.header.stamp.sec += 1
    elif case == "vy":
        msg.twist.twist.linear.y = -.02
    elif case == "vx":
        msg.twist.twist.linear.x = .02
    elif case == "wz":
        msg.twist.twist.angular.z = .02
    elif case == "estop":
        rig.fsm["state"] = 7
    elif case == "battery":
        rig.battery["percentage"] = 1.
    elif case == "joint":
        rig.pose["hip_joint"] = 1.
    elif case == "lifecycle":
        rig.client.servo_lifecycle_active.return_value = False
    elif case == "subscriber":
        rig.client.servo_controller.return_value = False
    else:
        rig.teleop.servo_sample = NS(data="manual"), time.monotonic()
    p = rig.plugin
    assert p.dispatch("config", {"dry_run": False})["ok"]
    result = p.dispatch("start", {"input_topic": "/one"})
    assert not result["ok"] and reason in result["message"]
    assert not rig.writes
    json.dumps(p.dispatch("info", {}), allow_nan=False)


def test_loss_while_moving_and_no_bypass(rig):
    p = start(rig)
    p._accept(message(rig.time))
    rig.client.servo_lifecycle_active.return_value = False
    rig.fsm["state"] = 7
    rig.client.snapshot.return_value["fresh"] = False
    assert not p.dispatch("config", {"require_fsm_ready": False})["ok"]
    p._tick()
    assert p.state == "paused" and rig.writes[-1][:2] == (0., 0.)


@pytest.mark.parametrize("key", ["half_length_m", "half_width_m", "teleop_idle", "pose_rad",
                                 "step_vx_mps", "still_vy_mps"])
def test_missing_calibration_blocks_live(rig, key):
    c = calibration()
    del c[key]
    p = servo.Plugin(dict(enabled=True, allow_live=True, calibration=c), "test", None, rig.client)
    p.bind(rig.base, rig.odom, rig.teleop)
    assert not p.dispatch("config", {"dry_run": False})["ok"]


def test_vendor_scheduler_writes_once_and_never_renews_stale_frame():
    scheduler = base_drive._CommandScheduler(10, 3)
    writes = []
    cmd = dict(vx=.1, wz=-.1, deadline=1.2, send_before=1.1)
    def submit(now, exclusive=True):
        return base_drive._servo_write(cmd, scheduler, lambda *pair: writes.append(pair), exclusive, now)
    assert submit(1.)
    assert scheduler.next_output(1.1) is None
    assert scheduler.next_output(1.2) == (0., 0.)
    assert not submit(1.2)
    assert not submit(1., False)
    assert writes == [(.1, -.1), (0., 0.), (0., 0.)]


def test_sdk_stale_service_and_retained_fsm():
    client = q5_sdk_client.Q5SdkClient()
    client._on_robot_status_ros(NS(state=4, msg="active"), {"source_timestamp": 123_000_000})
    assert client.sensor_snapshot("robot_status")["message_timestamp_ms"] == 123
    client._lifecycle_source = "/motion_manager/get_state"
    client._lifecycle_state = "active"
    client._lifecycle_verified = time.monotonic() - 3
    assert not client.servo_lifecycle_active()
    client._lifecycle_verified = time.monotonic()
    assert client.servo_lifecycle_active()


def test_controller_needs_verified_reader_and_single_writer():
    client = q5_sdk_client.Q5SdkClient()
    node = client._node = Mock()
    writer = NS(node_name="q5_base_drive_subproc")
    node.get_publishers_info_by_topic.return_value = [writer]
    reader = NS(node_name="controller", node_namespace="/sim", topic_type="geometry_msgs/msg/TwistStamped")
    node.get_subscriptions_info_by_topic.return_value = [reader]
    assert client.servo_controller(base_drive.TOPIC, "/sim/controller")
    assert not client.servo_controller(base_drive.TOPIC, "/sim/another")
    node.get_publishers_info_by_topic.return_value = [writer, writer]
    assert not client.servo_controller(base_drive.TOPIC, "/sim/controller")


def test_old_acknowledgement_does_not_clear_new_error():
    driver = base_drive._SubprocDriver(10, 3, "", enabled=False)
    driver._proc = Mock()
    driver._ready.set()
    driver._cmd_q, driver._servo_ack = Mock(), Mock()
    driver._servo_ack.get.side_effect = [(0, True), (1, False), (2, True)]
    assert not driver.servo(.05, 0., time.monotonic() + .1)
    assert driver.servo(0., 0., None)
    assert [call.args[0]["token"] for call in driver._cmd_q.put_nowait.call_args_list] == [1, 2]


def test_observation_lease_survives_queue_and_fences_old_session(rig):
    p = start(rig)
    p._accept(message(rig.time, obs_stamp_ms=rig.time - 450))
    assert rig.writes[-1][2] == (rig.time + 50) / 1000.
    rig.time += 50
    p._tick()
    assert rig.writes[-1][:2] == (0., 0.) and p.state == "paused"


def test_live_raw_overspeed_stops_without_a_clamped_motion(rig):
    p = start(rig)
    p._accept(message(rig.time, seq=0, vx=.1, wz=0., ttl_ms=300))
    rig.time += 100
    p._accept(message(rig.time, seq=1, vx=.8, wz=0., ttl_ms=300))
    assert [w[:2] for w in rig.writes] == [(.03, 0.), (0., 0.)]
    assert p.state == "paused"


def test_original_estop_case_cannot_override_gate(rig):
    rig.client.servo_lifecycle_active.return_value = False
    rig.fsm["state"] = 7
    rig.client.snapshot.return_value["fresh"] = False
    p = rig.plugin
    assert p.dispatch("config", {"dry_run": False})["ok"]
    assert p.dispatch("start", {"input_topics": ["/one", "/two"]})["state"] == "error"
    assert not p.dispatch("config", {"require_fsm_ready": False})["ok"]
    assert p.dispatch("start", {"input_topic": "/one"})["state"] == "error"
    assert p.receiver is None and not rig.writes


@pytest.mark.parametrize("extra", [
    {"frame": "map"}, {"frame": None}, {"control_interface": {"frame": "odom"}},
    {"gripper": .5}, {"gripper": None}, {"gripper": 0.},
    {"stamp_ms": 1_000_009, "obs_stamp_ms": 1_000_011},
])
def test_chassis_only_and_observation_precedes_command(rig, extra):
    p = start(rig)
    rig.time += 10
    p._accept(message(rig.time, **extra))
    assert not rig.writes and p.last["verdict"] == "rejected"


def test_angular_units_and_single_binding_lifecycle(rig):
    p = rig.plugin
    assert p.dispatch("info", {})["topic_in"] == []
    groups = p.get_tool()["control_interface"]["groups"]
    assert [(g["offset"], g["count"], g["unit"]) for g in groups] == [
        (0, 3, "m/s"), (3, 3, "rad/s")]
    start(rig)
    assert p.dispatch("info", {})["topic_in"] == [{"format": "control/velocity", "topic": "/one"}]
    p._accept(message(rig.time, frame="base_link", control_interface=p.interface()))
    assert rig.writes[-1][:2] == (.03, .05)
    rig.time += 100
    p._accept(message(rig.time, seq=2, vx=0., wz=0.))
    rig.time += 100
    rig.odom.servo_sample = odometry(rig.time), time.monotonic()
    assert p.stop()["ok"]
    assert p.dispatch("info", {})["topic_in"] == []


@pytest.mark.parametrize("elapsed,delay", [(200, 0), (201, 0), (195, 6)])
def test_new_command_cannot_hide_the_expiry_before_next_timer(rig, elapsed, delay):
    p = start(rig)
    p._accept(message(rig.time))
    rig.time += elapsed
    original = p._check
    def delayed_check():
        problem = original()
        rig.time += delay
        return problem
    p._check = delayed_check
    p._accept(message(rig.time, seq=2))
    assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]
    assert p.state == "paused" and p.last["verdict"] == "rejected"


def test_publisher_queue_cannot_renew_an_expired_command(monkeypatch):
    d = base_drive._SubprocDriver(10, 3, "", enabled=False)
    d._proc = Mock()
    d._ready.set()
    d._cmd_q, d._servo_ack = Mock(), Mock()
    d._servo_ack.get.side_effect = [(1, True), (2, False)]
    monkeypatch.setattr(base_drive.time, "monotonic", lambda: 10.)
    assert d.servo(.1, .1, 10.05)
    assert not d.servo(.2, .1, 10.25)
    cmd = d._cmd_q.put_nowait.call_args.args[0]
    assert cmd["send_before"] == 10.05
    publish = Mock()
    assert not base_drive._servo_write(cmd, base_drive._CommandScheduler(10, 3), publish, True, 10.05)
    publish.assert_called_once_with(0., 0.)
