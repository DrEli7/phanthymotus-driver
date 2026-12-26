"""Cruzr Y1, original base_servo entry point. No ROS or hardware required."""
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import yaml

from base_servo import BaseServoPlugin, ZERO, descriptor
from cards import MotionGate
from common.vendor_runtime import DriverBundle
from external_ros import SnapshotBackend
from native_backend import NativeBackend


def command(seq, x=.1, y=0., w=.1, **kwargs):
    now = time.time()*1000
    data = dict(schema='motus.control/1', mode='twist', dof=6,
                source='mcp__actucore__navi', seq=seq, stamp_ms=now,
                obs_stamp_ms=now, ttl_ms=200, priority=50, values=[x,y,0,0,0,w])
    return SimpleNamespace(data=json.dumps({**data, **kwargs}))


class CanvasTests(unittest.TestCase):
    def test_packaged_legacy_and_explicit_disable(self):
        from main import canvas_plugins
        cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'config.yaml').read_text())
        for settings, visible in ((cfg,True), ({},True),
                                  ({'plugins':{'base_servo':{'dry_run':False}}},True),
                                  ({'plugins':{'base_servo':{'enabled':False}}},False),
                                  ({'plugins':{'base_servo':{'enabled':'false'}}},False)):
            bundle = DriverBundle(canvas_plugins(settings,'test',None))
            tools = [item for item in bundle.get_all_tools() if item['name']=='base_servo']
            self.assertEqual(int(visible), len(tools))
            if not visible:
                continue
            self.assertTrue(bundle.dispatch('base_servo',{'action':'info'})['dry_run'])
            actions = tools[0]['inputSchema']['x-action-params']
            for spec in actions.values():
                self.assertFalse({'confirm_motion','dry_run'}.intersection(spec['params']))
            self.assertEqual('control/velocity', tools[0]['topic_in'][0]['format'])
            self.assertEqual(300, tools[0]['control_interface']['rate']['max_command_ttl_ms'])

    def test_synthetic_footprint_requires_source_and_consistent_geometry(self):
        self.assertNotIn('footprint', descriptor({},{}))
        body = dict(half_width=.41, half_length=.52, turn_radius_m=.7, source='measured')
        self.assertEqual(body, descriptor({'footprint':body},{})['footprint'])
        for edit in ({'source':'unknown'}, {'half_width':True}, {'half_length':0}, {'turn_radius_m':.3}):
            with self.assertRaises(ValueError):
                descriptor({'footprint':{**body, **edit}}, {})
        for override in (True, 0, float('nan'), 21):
            with self.assertRaises(ValueError):
                descriptor({'expected_hz':override}, {})

    def setUp(self):
        self.node, self.worker = Mock(), Mock()
        self.worker.call.side_effect = lambda method,**p: dict(admitted=True,servo_id=p.get('servo_id'),
                                                              moving=False,accepted=True)
        self.ros = SimpleNamespace(ctx_core=None,executor_core=Mock())
        self.card = BaseServoPlugin({}, {'max_linear_speed_mps':.8},'test',self.ros,self.worker,MotionGate())
        modules = {'rclpy.node':SimpleNamespace(Node=Mock(return_value=self.node)),
                   'rclpy.qos':SimpleNamespace(qos_profile_sensor_data=object()),
                   'std_msgs.msg':SimpleNamespace(String=object())}
        context = patch.dict(sys.modules, modules)
        context.start()
        self.addCleanup(context.stop)

    def activate(self, action='start', **args):
        with patch('base_servo.threading.Thread') as thread:
            thread.return_value.is_alive.return_value=False
            result = self.card.dispatch(action, args)
        self.assertEqual('ready',result['state'],result)
        return self.node.create_subscription.call_args.args[2]

    def test_multiple_topics_or_disagreement_denied_before_admission(self):
        for settings in ({'input_topics':['/t','/t2']}, {'input_topics':['/t1'],'input_topic':'/t2'},
                         {'input_topic':'/bad/3a'}, {'input_topics':'/t'}, {'input_topic':'/bad/'}):
            out = self.card.dispatch('start',dict(settings,dry_run=False,confirm_motion=True))
            self.assertEqual('error',out['state'])
        self.worker.call.assert_not_called()
        self.node.create_subscription.assert_not_called()
        self.activate(input_topics=['/ok/cmd'])
        self.assertEqual('/ok/cmd',self.card.topic)

    def test_old_callbacks_ignored_across_pause_and_restart(self):
        previous = self.activate()
        for halt, activate in (('pause','resume'), ('stop','start')):
            self.card.dispatch(halt,{})
            current = self.activate(activate)
            previous(command(2))
            self.card._tick()
            self.assertEqual(ZERO,self.card.output)
            current(command(1))
            self.card._tick()
            self.assertGreater(self.card.output[0],0)
            previous = current
        self.worker.call.assert_not_called()

    def test_wrong_units_control_roles_raw_and_combined_limits(self):
        callback = self.activate(dry_run=False, confirm_motion=True)
        self.worker.reset_mock()
        for edit in ({'x':99.}, {'x':.7,'y':.7}, {'w':1.}, {'frame':'map'},
                     {'control_interface':{'units':{'linear':'m/s','angular':'deg/s'}}},
                     {'source':'mcp__actucore__navi_head'}, {'source':'other','priority':200},
                     {'values':[0,0,1,0,0,0]}, {'x':True}, {'y':float('nan')}, {'gripper':0}):
            callback(command(1, **edit))
            self.card._tick()
            self.assertEqual('rejected',self.card.last['verdict'])
            self.assertEqual(ZERO,self.card.output)
        self.worker.call.assert_not_called()

    def test_cancel_does_not_refresh_previous_velocity_between_samples(self):
        callback = self.activate(dry_run=False, confirm_motion=True)
        callback(command(1))
        self.card._tick()
        self.assertEqual(.03,self.card.output[0])
        self.worker.reset_mock()
        callback(command(2))
        callback(command(3, x=0, w=0))
        callback(command(2))
        self.card.last_apply = 0
        self.card._tick()
        self.assertEqual(ZERO, self.card.output)
        self.assertEqual(['chassis.stop','chassis.status'],[c.args[0] for c in self.worker.call.call_args_list])
        self.card.last_submit = 0
        self.card._tick()
        self.assertEqual('dropped',self.card.last['verdict'])
        self.assertEqual(ZERO,self.card.output)

    def test_axis_cancellation_does_not_add_steps_or_replay_translation(self):
        callback = self.activate()
        for seq in range(3):
            self.card.last_submit = 0
            callback(command(seq))
            self.card._tick()
        self.assertGreater(self.card.output[0],.03)
        self.card.last_submit = 0
        callback(command(3,x=0))
        self.assertEqual(0,self.card.output[0])
        self.assertGreater(self.card.output[5],0)
        callback(command(4,x=.04,w=0))
        self.assertEqual(ZERO,self.card.output)
        self.assertEqual('ready',self.card.dispatch('config',{'dry_run':True})['state'])
        self.assertEqual('error',self.card.dispatch('config',{'dry_run':False})['state'])

    def test_invalid_high_sequence_cannot_suppress_a_valid_zero(self):
        for bad in ({'stamp_ms':1}, {'schema':'wrong'}, {'obs_stamp_ms':1}):
            with self.subTest(bad=bad):
                callback = self.activate(dry_run=False,confirm_motion=True)
                self.card.last_apply = 0
                callback(command(1))
                self.card._tick()
                self.assertGreater(self.card.output[0],0.)
                self.worker.reset_mock()
                callback(command(100,**bad))
                callback(command(2,x=0,w=0))
                time.sleep(.056)
                self.card._tick()
                self.assertEqual(['chassis.stop','chassis.status'],
                                 [c.args[0] for c in self.worker.call.call_args_list])
                self.assertEqual(ZERO,self.card.output)
                self.assertEqual('idle', self.card.stop()['state'])

    def test_wrong_owner_or_unconfirmed_admission_cannot_activate(self):
        self.worker.call.side_effect = None
        self.worker.call.return_value = {'admitted':True}
        args = {'dry_run':False, 'confirm_motion':True}
        self.assertEqual('error', self.card.dispatch('start',args)['state'])
        self.card.gate.claim('other')
        self.assertEqual('error', self.card.dispatch('start',args)['state'])
        self.assertEqual('other',self.card.gate.owner)
        self.node.create_subscription.assert_not_called()

    def test_failed_drive_and_brake_retain_owner_for_explicit_retry(self):
        callback = self.activate(dry_run=False,confirm_motion=True)
        self.worker.call.side_effect = None
        self.worker.call.return_value = {'accepted':False,'expired':True}
        callback(command(1))
        with patch.object(self.card.event, 'wait', side_effect=[False,True]):
            self.card._run()
        info = self.card.dispatch('info',{})
        self.assertEqual('error',info['state'])
        self.assertEqual(0,info['accepted_drive_calls'])
        self.assertFalse(info['stop_confirmed'])
        self.assertIn('drive_expired', info['error'])
        self.assertIsNotNone(self.card.gate.owner)
        self.assertEqual('error',self.card.dispatch('resume',{'confirm_motion':True})['state'])
        self.worker.call.return_value = {'accepted':True, 'moving':False}
        self.assertEqual('idle',self.card.stop()['state'])
        self.assertIsNone(self.card.gate.owner)

    def test_pause_while_admitting_cancels_subscription(self):
        started, release = threading.Event(), threading.Event()
        def admit(method, **params):
            started.set()
            release.wait(1)
            return {'admitted':True, 'servo_id':params['servo_id']}
        self.worker.call.side_effect = admit
        results = []
        task = threading.Thread(target=lambda: results.append(self.card.dispatch(
            'start', {'confirm_motion':True,'dry_run':False})))
        task.start()
        self.assertTrue(started.wait(1))
        stop = threading.Thread(target=self.card.stop)
        stop.start()
        self.assertTrue(self.card.event.wait(1))
        release.set()
        task.join(1)
        stop.join(1)
        self.assertEqual('error', results[0]['state'])
        self.node.create_subscription.assert_not_called()
        self.assertIsNone(self.card.gate.owner)

    def test_failed_zero_brake_never_retries_without_explicit_stop(self):
        callback = self.activate(dry_run=False, confirm_motion=True)
        callback(command(1))
        self.card._tick()
        self.worker.reset_mock()
        self.worker.call.side_effect = TimeoutError('stop_unknown')
        callback(command(2,x=0,w=0))
        with patch.object(self.card.event, 'wait', side_effect=[False,True]):
            self.card._run()
        self.assertEqual(['chassis.stop'],[c.args[0] for c in self.worker.call.call_args_list])
        self.assertFalse(self.card.stop_confirmed)
        self.assertEqual('cruzr_servo',self.card.gate.owner)
        self.worker.call.side_effect = None
        self.worker.call.return_value = {'accepted':True,'moving':False}
        self.assertEqual('idle',self.card.stop()['state'])
        self.assertIsNone(self.card.gate.owner)


class ReaderTests(unittest.TestCase):
    def setUp(self):
        # Keep robot source time advancing deterministically even if the
        # offline host clock is being adjusted during a stop timeout.
        clock = patch('native_backend.time.time_ns', return_value=time.time_ns())
        self.source_clock = clock.start()
        self.addCleanup(clock.stop)
        self.snapshots = SnapshotBackend()
        self.rpc = Mock()
        self.chassis = dict(mode='CHASSIS_MODE_AUTONOMOUS',moving=False,estop=False,fault=False)
        self.battery = dict(level=80,charging=False)
        self.emergency = {'is_active':False}
        self.actions = []
        def call(board, service, method, *args, **kwargs):
            if method in ('Drive','Stop'):
                self.actions.append((method,args))
                return {}
            return {'ObserveStatus':{'current':self.chassis}, 'GetStatus':{'value':self.emergency},
                    'GetBatteryStatus':{'value':self.battery}}[method]
        self.rpc.call.side_effect = call
        self.backend = NativeBackend(self.snapshots,self.rpc,Mock())
        self.backend.spatial.idle = Mock()
        self.admit = dict(servo_id=15, confirm_motion=True,linear_limit=.8,angular_limit=1.)
        self.target = dict(servo_id=15,write_seq=1,vx=.05,vy=0,wz=0,watchdog_ms=100,
                           expires_wall_ms=time.time()*1000+200,expires_mono_ms=time.monotonic()*1000+200)

    def sample(self, x=0., y=0., w=0., age_ms=0, frame='base_link'):
        self.source_clock.return_value += 1000000
        sec,nsec = divmod(time.time_ns() - age_ms*1000000,10**9)
        self.snapshots.receive('odom',dict(header=dict(stamp=dict(sec=sec,nanosec=nsec)),
                 child_frame_id=frame,twist=dict(twist=dict(linear=dict(x=x,y=y),angular=dict(z=w)))))

    def test_invalid_missing_conflicting_stale_or_unknown_feedback_never_drives(self):
        for changes, error in ((None,'missing_odometry'), ({'age_ms':700},'stale_speed'),
                               ({'x':None},'missing_speed'), ({'y':True},'invalid_speed'),
                               ({'w':.1},'stationary_feedback_conflict'), ({'frame':'map'},'body_frame')):
            if changes:
                self.sample(**changes)
            with self.assertRaisesRegex(RuntimeError, error):
                self.backend.call('chassis.servo_admit',self.admit)
        self.assertEqual([],self.actions)

    def test_charging_estop_or_unknown_battery_blocks_admission(self):
        self.sample()
        for level,charging,active in ((0,False,False),(101,False,False),(80,True,False),
                                       (None,False,False),(80,False,True),(80,False,None)):
            self.battery.update(level=level,charging=charging)
            self.emergency.update(is_active=active)
            with self.assertRaises(RuntimeError):
                self.backend.call('chassis.servo_admit',self.admit)
        self.assertEqual([],self.actions)

    def test_recheck_before_drive_and_watchdog_in_nanoseconds(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        self.chassis.update(estop=True)
        with self.assertRaises(RuntimeError):
            self.backend.call('chassis.drive',self.target)
        self.assertEqual([],self.actions)
        self.chassis.update(estop=False)
        result = self.backend.call('chassis.drive',dict(self.target,write_seq=2))
        self.assertTrue(result['accepted'])
        self.assertEqual(0,result['measured']['vx'])
        self.assertEqual(.05,self.actions[0][1][0]['velocity']['linear_x'])
        self.assertEqual(100_000_000,self.actions[0][1][0]['watchdog_timeout'])
        self.chassis.update(moving=True)
        self.sample(x=.7,y=.7)
        with self.assertRaisesRegex(RuntimeError,'measured_speed_exceeded'):
            self.backend.call('chassis.drive',dict(self.target,write_seq=3))
        self.assertEqual(1,len(self.actions))

    def test_late_drive_or_old_session_after_stop_cannot_retake_base(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        self.backend.call('chassis.stop',dict(servo_id=15,write_seq=2,if_driver_owned=True))
        with self.assertRaisesRegex(RuntimeError,'stale'):
            self.backend.call('chassis.drive',self.target)
        self.backend.call('chassis.servo_admit',dict(self.admit,servo_id=16))
        with self.assertRaisesRegex(RuntimeError,'stale'):
            self.backend.call('chassis.drive',dict(self.target,write_seq=3))
        self.assertEqual([],self.actions)

    def test_reader_refuses_expired_lease_and_requires_new_post_stop_feedback(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        out = self.backend.call('chassis.drive',dict(self.target,expires_mono_ms=0))
        self.assertFalse(out['accepted'])
        self.assertFalse(self.actions)
        self.backend.call('chassis.drive',dict(self.target,write_seq=2))
        with self.assertRaisesRegex(RuntimeError,'missing_post_stop'):
            self.backend.call('chassis.stop',dict(servo_id=15,write_seq=3))
        with self.assertRaisesRegex(RuntimeError,'stop_feedback_unconfirmed'):
            self.backend.call('chassis.drive',dict(self.target,write_seq=4))
        self.sample()
        self.assertTrue(self.backend.call('chassis.stop',dict(servo_id=15,write_seq=5))['accepted'])
        self.assertEqual(['Drive','Stop'],[verb for verb, _ in self.actions])
