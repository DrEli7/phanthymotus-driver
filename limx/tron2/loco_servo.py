"""TRON2 WF Navi diagnostics. No path to Walk, ServoJ or a mode change."""
import asyncio
from contextlib import ExitStack
import os
from pathlib import Path
import re

from common.control.navi_preview import NaviPreview
from wf_odom import WFOdometry


def odom_firmware(version):
    # SDK §3.8.10 was added for controller V2.8.7. Match actual firmware
    # identifiers, not an arbitrary sequence of digits in a build date.
    if not isinstance(version, str):
        return False
    match = re.fullmatch(r'(?:robot-tron2-r-|[vV])?(\d{1,3})\.(\d{1,3})\.(\d{1,3})(?:\.\d+)?', version)
    return bool(match and tuple(map(int, match.groups())) >= (2, 8, 7))


class WheelPreview:
    def __init__(self, adapter, subscribe_odom):
        self.adapter = adapter
        self.reader = adapter.reader
        self.publisher = None
        self.subscribe_odom = subscribe_odom is True
        self.odom = WFOdometry(self.reader)
        self.polling = ExitStack()
        self.lock = asyncio.Lock()
        self.bound_ws = None
        self.preview = NaviPreview(
            'TRON2 WF 轮足', subscribe=self._subscribe, feedback=self.feedback,
            lateral=False,
            # TRON 2 user manual, WF overall width 478 mm, upright height
            # 1015 mm. No longitudinal dimension inferred from display URDF.
            footprint={'shape':'box', 'half_width':.239, 'height':1.015, 'source':'vendor-spec'})

    def visible(self):
        r = self.reader
        return (r.connected and r.ws is not None and not r.ws.closed
                and r.configuration.get('state') == 'identified'
                and r.configuration.get('mode') == 'wheel_foot'
                and r.configuration.get('accid') == r.serial
                and bool(re.fullmatch(r'WF_TRON2A_[A-Za-z0-9_-]+', r.serial or '')))

    def _subscribe(self, topic, receive):
        if self.publisher is None:
            raise ValueError('Core ROS 2 订阅尚未初始化')
        subscription = self.publisher.subscribe_json(topic, receive)
        return lambda: self.publisher.unsubscribe(subscription)

    def _available(self):
        if not self.visible():
            raise ValueError('仅支持已连接并识别的 WF_TRON2A 轮足构型')
        a, r = self.adapter, self.reader
        if a._lower_stopping or a._lower_closed:
            raise ValueError('下肢正在停止')
        for owner in (a.walk, a.stand, a.sit_down):
            if (owner.task is not None and not owner.task.done()) or owner.state not in (
                    'idle', 'completed', 'stopped', 'rejected'):
                raise ValueError('下肢动作占用或上次结果未确认')
        if (r.move_pending or r.head_pending or r._pose_servo is not None
                or (a.arm_servo.running and not a.arm_servo.paused)):
            raise ValueError('其他运动请求占用')
        if Path(os.environ.get('TRON2_MOTION_MAINTENANCE_FILE',
                               '/config/tron2/motion-maintenance.json')).exists():
            raise ValueError('维护保护已开启')
        data = a.stand._read_status()['data']
        if data.get('status') not in ('WALK', 'STAND', 'SIT', 'DAMPING'):
            raise ValueError('轮足姿态未知或异常，拒绝启动预览')
        return data

    def feedback(self):
        status = self.reader.sample('robot_status')
        battery = self.reader.sample('battery_state')
        data = status.get('data') or {}
        snapshot = self.odom.info()
        self._release_failed_poll()
        return {**snapshot, 'subscription_configured':self.subscribe_odom,
                'status':data.get('status'), 'working_mode':data.get('working_mode'),
                'status_age_s':status.get('reception_age_seconds'),
                'battery_percent':(battery.get('data') or {}).get('percentage'),
                'estop':None, 'physical_stop_verified':False,
                'note':'仅校验速度流。里程计为消息时间，急停与物理停稳未确认。'}

    def interrupt(self):
        # A manual command always wins. Do not wait for telemetry or issue
        # additional requests in the critical path of a physical stop.
        if self.bound_ws is not None:
            self.preview.dispatch('pause', {'action':'pause'})

    def _release_failed_poll(self):
        if self.odom.state in ('ack_timeout', 'rejected'):
            self.polling.close()

    def _ack_deadline(self, odom):
        if self.odom is odom and odom.state == 'pending':
            odom.invalidate('ack_timeout')
            self._release_failed_poll()

    def receive(self, ws, body):
        self.odom.receive(ws, body)
        self._release_failed_poll()
        if self.bound_ws is ws and body.get('title') == 'notify_robot_info':
            try:
                self._available()
            except ValueError:
                self.interrupt()

    def disconnect(self):
        if self.bound_ws is not None:
            self.bound_ws = None
            self.preview.dispatch('stop', {})
            self.polling.close()
        self.odom = WFOdometry(self.reader)
        self.odom.invalidate('disconnected')

    async def _stop(self):
        self.bound_ws = None
        result = self.preview.dispatch('stop', {'action':'stop'})
        self.polling.close()
        self.odom.expire()
        if self.odom.needs_close() and self.odom.state != 'disable_requested':
            await self.odom.switch(False)
        if result.get('state') == 'error':
            raise ValueError(result.get('message') or 'Navi 预览停止失败')
        return {**result, 'feedback':self.feedback(), 'motion_sent':False,
                'physical_stop_verified':False}

    async def call(self, args):
        action = args.get('action', 'info')
        async with self.lock:
            if action == 'stop':
                return await self._stop()
            if not self.visible():
                raise ValueError('仅支持已连接并识别的 WF_TRON2A 轮足构型')
            if action in ('start','resume'):
                status = self._available()
            if action == 'start' and self.bound_ws is None and self.odom.needs_close():
                raise ValueError('上次里程计订阅关闭未确认，请查 info 并使用 stop 清理')
            result = self.preview.dispatch(action, args)
            if result['state'] == 'error':
                raise ValueError(result.get('message') or result.get('reason') or 'Navi 预览请求被拒绝')
            if action == 'start' and self.bound_ws is None:
                self.bound_ws = self.reader.ws
                self.odom = WFOdometry(self.reader)
                if not self.subscribe_odom:
                    self.odom.invalidate('disabled')
                elif not odom_firmware(status.get('sw_version')):
                    self.odom.invalidate('firmware_unverified')
                else:
                    # Keep the reader's single receive loop. A feedback lease
                    # shortens its joint poll interval, as for existing actions.
                    self.polling.enter_context(self.reader.pose_feedback())
                    deadline = asyncio.get_running_loop().call_later(
                        self.reader.settings['response_timeout_seconds'], self._ack_deadline, self.odom)
                    self.polling.callback(deadline.cancel)
                    try:
                        await self.odom.switch(True)
                        if not self.odom.current() or self.bound_ws is not self.reader.ws:
                            raise ValueError('连接已变化，请重新检查构型')
                        self._available()
                    except (Exception, asyncio.CancelledError):
                        self.bound_ws = None
                        self.preview.dispatch('stop', {})
                        self.polling.close()
                        # Pair a successful send with a bounded read-only close
                        # if ownership changed during the await. A failed send
                        # remains visible and needs an explicit stop to drain.
                        if self.odom.needs_close() and self.odom.state != 'send_unconfirmed':
                            await self.odom.switch(False)
                        raise
                result = self.preview.dispatch('info', {})
            return {**result, 'motion_sent':False, 'physical_stop_verified':False}
