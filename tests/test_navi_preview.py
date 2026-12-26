"""A read-only subscriber has no actuator client, even on error paths."""
import json
import time
import unittest
from unittest.mock import Mock, patch

from common.control.navi_preview import NaviPreview, ros_subscription

TOPIC = "/actucore/navi/cmd"


class SubscriptionTests(unittest.TestCase):
    def connect(self, outcome):
        self.node = Mock()
        self.nodes = []

        def add(node):
            if outcome == "refuse":
                return False
            if outcome == "missing":
                return None
            self.nodes.append(node)
            if outcome == "wake_error":
                raise RuntimeError("wake failed after registration")
            return outcome == "accepted" or None

        executor = Mock(add_node=add, remove_node=self.nodes.remove, get_nodes=lambda: self.nodes)
        with patch.dict("sys.modules", {
            "rclpy.node": Mock(Node=Mock(return_value=self.node)),
            "rclpy.qos": Mock(), "std_msgs.msg": Mock(),
        }):
            return ros_subscription(executor)(TOPIC, Mock())

    def test_failed_or_incomplete_registration_never_leaks_a_node(self):
        for outcome in ("refuse", "missing", "wake_error"):
            with self.subTest(outcome=outcome):
                with self.assertRaises(RuntimeError):
                    self.connect(outcome)
                self.assertEqual([], self.nodes)
                self.node.destroy_node.assert_called_once_with()

    def test_registration_tracks_membership_with_either_return_convention(self):
        for outcome in ("accepted", "implicit"):
            with self.subTest(outcome=outcome):
                close = self.connect(outcome)
                self.assertEqual([self.node], self.nodes)
                close()
                self.assertEqual([], self.nodes)
                self.node.destroy_node.assert_called_once_with()


class PreviewTests(unittest.TestCase):
    def setUp(self):
        self.now = 1700000000000
        for name, value in (
            ("time_ns", lambda: self.now * 1000000), ("time", lambda: self.now / 1000),
            ("monotonic", lambda: self.now / 1000),
        ):
            fake = patch.object(time, name, value)
            fake.start()
            self.addCleanup(fake.stop)
        self.listen = Mock(return_value=Mock())
        self.card = NaviPreview("test", subscribe=self.listen, feedback=dict, lateral=True)
        self.addCleanup(self.card.stop)

    def start(self):
        result = self.card.dispatch("start", {"input_topic": TOPIC, "input_topics": [TOPIC]})
        self.assertEqual("ready", result["state"])
        self.assertTrue(result["control_interface"]["dry_run"])
        self.assertEqual([{"topic": TOPIC, "format": "control/velocity"}], result["topic_in"])
        self.now += 1
        self.receive = self.listen.call_args.args[1]

    def info(self):
        return self.card.dispatch("info", {})

    def frame(self, seq=1, **changes):
        return json.dumps(dict({"schema": "motus.control/1", "source": "mcp__actucore__navi",
                                "stamp_ms": self.now, "obs_stamp_ms": self.now, "seq": seq,
                                "ttl_ms": 200, "mode": "twist", "dof": 6,
                                "values": [.25, -.2, 0, 0, 0, .6]}, **changes))

    def test_wiring_and_no_motion_switch(self):
        for args in ({}, {"input_topics": [TOPIC, TOPIC]}, {"input_topic": TOPIC, "input_topics": ["/b"]},
                     {"input_topic": "bad topic"}, {"input_topic": TOPIC, "dry_run": False}):
            self.assertEqual("error", self.card.dispatch("start", args)["state"])
        self.listen.assert_not_called()
        self.start()
        self.assertEqual("error", self.card.dispatch("config", {"dry_run": False})["state"])
        self.assertFalse(self.info()["physical_output"])
        self.assertEqual("error", self.card.dispatch("start", {"input_topic": "/other"})["state"])
        self.listen.assert_called_once()

    def test_limits_sequence_and_zero(self):
        self.start()
        self.receive(self.frame())
        self.assertEqual([.1, -.1, 0, 0, 0, .15], self.info()["preview"])
        self.receive(self.frame(2, values=[0, 0, 0, 0, 0, .5]))
        self.assertEqual([0, 0, 0, 0, 0, .3], self.info()["preview"])
        self.receive(self.frame(3, values=[0]*6))
        self.assertFalse(any(self.info()["preview"]))
        self.receive(self.frame(2))
        self.assertEqual(3, self.info()["accepted"])
        self.assertEqual(1, self.info()["rejected"])

    def test_reject_before_clamping(self):
        self.start()
        for change in ({"source": "mcp__actucore__navi_head"}, {"schema": "bad"},
                       {"obs_stamp_ms": None}, {"obs_stamp_ms": 1}, {"stamp_ms": 2000},
                       {"ttl_ms": 301}, {"frame": "map"}, {"seq": -1},
                       {"values": [1, 0, 0, 0, 0, 0]}, {"values": [float("nan")] * 6},
                       {"values": [True] * 6}, {"values": [10**400] * 6}):
            self.receive(self.frame(**change))
        self.receive("{")
        self.assertEqual(13, self.info()["rejected"])
        self.assertFalse(any(self.info()["preview"]))

    def test_conflicting_metadata_and_explicit_single_base_group(self):
        self.start()
        desc = self.info()["control_interface"]
        for extra in ({"frame_id": "odom"}, {"frame": "base_link", "frame_id": "map"},
                      {"control_interface": {**desc, "frame_id": "map"}},
                      {"units": {"linear": "cm/s", "angular": "deg/s"}},
                      {"joint_names": list(reversed(desc["joint_names"]))}):
            with self.subTest(extra=extra):
                self.receive(self.frame(1, **extra))
                self.assertFalse(any(self.info()["preview"]))
        self.assertEqual(5, self.info()["rejected"])
        self.assertEqual([{"name": "base", "offset": 0, "count": 6, "resource": "base"}],
                         desc["groups"])
        self.receive(self.frame(1, control_interface=desc))
        self.assertEqual(1, self.info()["accepted"])

    def test_expiry_before_successor_and_watchdog_escalation(self):
        self.start()
        self.receive(self.frame())
        self.now += 201
        self.receive(self.frame(2))
        self.assertEqual(.1, self.info()["preview"][0])
        for _ in range(7):
            self.now += 301
            self.assertFalse(any(self.info()["preview"]))
        self.receive(self.frame(3, obs_stamp_ms=self.now - 490))
        self.assertTrue(any(self.info()["preview"]))
        self.now += 11
        self.assertFalse(any(self.info()["preview"]))

    def test_pause_stop_restart_and_queued_callback(self):
        self.start()
        old = self.receive
        frame = self.frame()
        self.card.dispatch("pause", {})
        old(frame)
        self.now += 10
        self.card.dispatch("resume", {})
        old(frame)
        self.assertEqual(0, self.info()["accepted"])
        self.card.dispatch("stop", {})
        self.listen.return_value.assert_called_once()
        self.start()
        old(self.frame())
        self.assertEqual(0, self.info()["accepted"])
        self.receive(self.frame())
        self.assertEqual(1, self.info()["accepted"])
        self.card.stop()
        self.assertEqual("error", self.card.dispatch("start", {"input_topic": TOPIC})["state"])

    def test_pause_does_not_let_the_same_millisecond_replay(self):
        self.start()
        self.receive(self.frame())
        self.card.dispatch("pause", {})
        self.card.dispatch("resume", {})
        self.receive(self.frame())
        self.assertFalse(any(self.info()["preview"]))
        self.assertEqual(1, self.info()["accepted"])
        self.receive(self.frame(2))
        self.assertEqual(2, self.info()["accepted"])

    def test_failure_to_release_blocks_start_and_retains_cleanup(self):
        self.start()
        close = self.listen.return_value
        close.side_effect = [RuntimeError(), False, None]
        for _ in range(2):
            self.assertEqual("error", self.card.dispatch("stop", {})["state"])
            self.assertEqual("error", self.info()["state"])
            self.assertEqual("error", self.card.dispatch("start", {"input_topic": TOPIC})["state"])
            self.listen.assert_called_once()
        self.assertEqual("idle", self.card.dispatch("stop", {})["state"])
        self.assertEqual(3, close.call_count)

    def test_lost_during_subscription_handshake(self):
        close = Mock()
        self.listen.side_effect = lambda topic, receive: (receive(None), close)[1]
        self.assertEqual("error", self.card.dispatch("start", {"input_topic": TOPIC})["state"])
        self.assertFalse(self.info()["topic_in"])
        close.assert_called_once()

    def test_transport_loss_invalidates_wiring_until_restarted(self):
        self.start()
        self.receive(self.frame())
        self.receive(None)
        self.assertEqual("error", self.info()["state"])
        self.assertFalse(self.info()["topic_in"])
        self.assertFalse(any(self.info()["preview"]))
        self.card.dispatch("stop", {})
        self.start()

    def test_subscription_failure_and_invalid_feedback(self):
        self.listen.side_effect = RuntimeError
        self.assertEqual("error", self.card.dispatch("start", {"input_topic": TOPIC})["state"])
        self.assertEqual("idle", self.info()["state"])
        self.card._feedback = lambda: {"vx": float("inf")}
        self.assertFalse(self.info()["feedback"]["available"])
