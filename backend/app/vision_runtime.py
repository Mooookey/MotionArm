"""CV authority integration for the existing executor and recording runtime."""
import asyncio
from contextlib import suppress
import time
from uuid import uuid4

from .vision import VisionState


class VisionRuntimeMixin:
    def init_vision(self):
        self.vision = VisionState(self.clock)
        self.controller.gripper_source = 'CV'
        self.vision_sent_state = None
        self.vision_event_key = None
        self.vision_revocations = set()
        self.vision_enable_pending = False
        self.vision_executor_seen = False
        self.vision_enabled_at = None

    def observe_robot_vision(self):
        """Executor telemetry is authoritative; an enable ACK can precede a snapshot."""
        if not self.robot_parts or not self.cv_supported():
            return
        g = self.robot_parts['gripper']
        source, remote = g.get('source'), g.get('cv', {})
        v = self.vision
        if v.enabled:
            if source != v.source:
                self.revoke_vision(reason='执行端夹爪来源已变化，请重新启用')
            elif remote.get('generation') == v.generation:
                if remote.get('enabled'):
                    self.vision_executor_seen = True
                elif not self.vision_enable_pending and (self.vision_executor_seen or
                        self.vision_enabled_at is not None and self.clock()-self.vision_enabled_at >= .75):
                    self.revoke_vision('DISCONNECTED','执行端已撤销 CV，请重新启用')
        elif source in ('B','CV'):
            v.source = self.controller.gripper_source = source

    def cv_supported(self):
        return not self.physical or 'cv_gripper_v1' in (self.robot_hello or {}).get('capabilities', [])

    def vision_snapshot(self):
        return self.vision.snapshot(self.cv_supported())

    def cv_binding(self):
        if not self.powered:
            return {}
        return dict(boot_id=self.robot_hello['boot_id'],profile_hash=self.robot_hello['profile_hash'],request_id=uuid4().hex)

    async def cv_rpc(self, kind, **payload):
        generation = self.manager_generation
        vgen = self.vision.generation
        answer = await self.robot_link.request(kind, **self.cv_binding(), **payload)
        if generation != self.manager_generation:
            raise ValueError('管理状态已变化，迟到 CV 确认不能恢复控制')
        if kind=='cv_enable' and (vgen!=self.vision.generation or not self.vision.enabled):
            raise ValueError('CV 已停止，迟到确认不能恢复授权')
        if answer.get('type') != 'ack':
            raise ValueError(answer.get('error') or answer.get('error_code') or '执行端拒绝 CV 请求')

    def revoke_vision(self, status='DISABLED', reason='CV 已停用'):
        v = self.vision
        active, generation = v.enabled, v.generation
        v.disable(status,reason)
        self.vision_executor_seen = False
        self.vision_enabled_at = None
        if not self.physical:
            if v.source=='CV':
                self.controller.release_gripper(reason)
        elif self.robot_link:
            self.robot_link.clear_cv()
            if active and self.robot_hello:
                link, binding = self.robot_link, self.cv_binding()
                async def revoke():
                    with suppress(ValueError,TimeoutError,OSError):
                        await link.request('cv_disable',generation=generation,**binding)
                try:
                    task = asyncio.get_running_loop().create_task(revoke())
                    self.vision_revocations.add(task)
                    task.add_done_callback(self.vision_revocations.discard)
                except RuntimeError:
                    pass  # Firmware freshness watchdog remains independently active.

    def vision_gripper(self):
        if self.physical:
            if not self.robot_parts:
                return False,False,None
            g,t = self.robot_parts['gripper'],self.robot_parts['targets']
            output = self.robot_parts.get('output')
            ready = (g['state']=='OPEN_READY' and t['requested']['gripper_open_ratio']==1
                     and t['output_target']['gripper_open_ratio']==1
                     and (not self.powered or output and output['stage']=='holding' and output['committed']))
            return ready,bool(self.robot_parts['control']['enabled']),g
        c = self.controller
        return c.gripper_state=='OPEN_READY' and c.open_req==1 and c.open_out==1,c.enabled,c.gripper_status()

    async def select_gripper_source(self, source):
        if source not in ('CV','B'):
            raise ValueError('夹爪来源应为 CV 或 B')
        ready,enabled,_ = self.vision_gripper()
        if enabled or not ready or self.records.active or self.replay['active'] or self.physical_runs.uploading or self.physical_runs.starting or self.physical_runs.snapshot()['active'] or self.vision.enabled:
            raise ValueError('先停止控制、CV、录制和回放，并等待软件打开目标到位')
        if self.physical:
            if not self.robot_link or not self.robot_hello or not self.robot_snapshot()['executor']['connected']:
                raise ValueError('请先连接执行端')
            if self.cv_supported():
                await self.cv_rpc('gripper_source',source=source)
            elif source!='B':
                raise ValueError('CV 不支持：请更新 robot 固件')
        self.revoke_vision()
        self.vision.source = self.controller.gripper_source = source
        self.controller.gripper_released = False
        self.note_vision()
        return self.vision_snapshot()

    async def enable_vision(self, body):
        self.heartbeat(body.get('manager_token'))
        if self.powered:
            self.powered_binding(body)
        _,enabled,_ = self.vision_gripper()
        if not self.cv_supported():
            raise ValueError('CV 不支持：请更新 robot 固件或手动选择 B')
        if not enabled or self.replay['active'] or self.physical_runs.uploading or self.physical_runs.starting or self.physical_runs.snapshot()['active']:
            raise ValueError('请先完成原系统连接和初始化')
        if self.vision.enabled:
            raise ValueError('CV 已启用')
        if self.physical and self.robot_parts:
            remote = self.robot_parts['gripper'].get('cv', {}).get('generation', 0)
            if 0 < (remote-self.vision.generation) % 2**32 < 2**31:
                self.vision.generation = remote
        self.vision.enable()
        self.vision_enable_pending = True
        self.vision_executor_seen = False
        self.vision_enabled_at = self.clock()
        self.vision_sent_state = None
        requested_generation = self.vision.generation
        try:
            if self.vision_revocations:
                await asyncio.gather(*tuple(self.vision_revocations),return_exceptions=True)
            if not self.vision.enabled or self.vision.generation != requested_generation:
                raise ValueError('CV 已停止，取消尚未发送的启用请求')
            if self.physical:
                await self.cv_rpc('cv_enable',generation=requested_generation)
        except BaseException:
            self.revoke_vision(reason='CV 启用未确认')
            raise
        finally:
            self.vision_enable_pending = False
        self.note_vision()
        return self.vision_snapshot()

    def ingest_vision(self, message):
        # Check expiry BEFORE admitting the next frame: a paused producer cannot
        # revive authority simply by racing the periodic watchdog.
        self.step_vision()
        accepted = self.vision.ingest(message)
        if accepted:
            self.step_vision(new_sample=True)
        return accepted

    def step_vision(self, new_sample=False):
        v = self.vision
        if v.candidate_since is not None and v.last_capture is not None and (self.clock()-v.last_capture)*1000 > v.parameters['max_gap_ms']:
            v.candidate = v.candidate_since = None
            v.samples = 0
        if v.enabled:
            opened,enabled,g = self.vision_gripper()
            if not v.fresh():
                self.revoke_vision('DISCONNECTED','超过 1 秒无新鲜有效识别，请重新启用')
            elif not enabled or not self.manager_token:
                self.revoke_vision(reason='执行端或管理会话已停止')
            else:
                timed_out = (v.closed_since is not None and self.clock()-v.closed_since>=30
                             or v.closed_since is not None and g and g.get('auto_open_reason') in ('TIME_LIMIT','GRIPPER_TIMEOUT'))
                if timed_out:
                    v.timeout()
                    if not self.physical:
                        self.controller.release_gripper('TIME_LIMIT')
                if v.confirmed=='open' and v.open_confirmed and opened:
                    v.ready = True
                    # Only an OPEN observed at the open software target can
                    # authorize the following CLOSED transition.
                    v.reason = None
                elif v.confirmed=='closed' and not v.ready and v.closed_since is None:
                    v.open_confirmed = False
                if v.confirmed=='open' and self.vision_sent_state!=v.state_id:
                    if not self.physical:
                        self.controller.release_gripper('CV_OPEN')
                    self.vision_sent_state = v.state_id
                    v.closed_since = None
                elif v.confirmed=='closed' and v.ready and self.vision_sent_state!=v.state_id:
                    if not self.physical:
                        if opened and self.controller.valid():
                            self.controller.close_cv_gripper()
                        else:
                            return
                    self.vision_sent_state = v.state_id
                    v.ready = False
                    v.closed_since = self.clock()
                if self.physical and new_sample:
                    # 'none' is a hold, never a background/no-hand inference.
                    gesture = v.confirmed or 'none'
                    if gesture=='closed' and v.closed_since is None:
                        gesture = 'none'
                    self.robot_link.update_cv(dict(generation=v.generation,sample_seq=v.last_seq,
                        state_id=v.state_id,gesture=gesture,age_ms=max(0,int((self.clock()-v.last_capture)*1000))))
        self.note_vision()

    def note_vision(self):
        v = self.vision
        key = (v.source,v.enabled,v.status,v.confirmed,v.ready,v.state_id,v.generation)
        if key == self.vision_event_key:
            return
        self.vision_event_key = key
        if self.records.active:
            self.records.note_event(dict(code='CV_STATE',origin='backend',clock_domain='backend_monotonic',
                t_ms=round((self.clock()-self.started)*1000),time_ms=int(time.time()*1000),
                vision=self.vision_snapshot()))
