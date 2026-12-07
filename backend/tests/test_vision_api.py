"""Public CV handshake and executor authority regressions (no serial/camera)."""
import asyncio
import unittest
from fastapi import WebSocketDisconnect
import test_virtual_api as api_fixtures
import test_vision as vision_fixtures

class VisionApiTests(unittest.TestCase):
    setUp=api_fixtures.VirtualApiTests.setUp
    tearDown=api_fixtures.VirtualApiTests.tearDown
    on_server=api_fixtures.VirtualApiTests.on_server
    inject=api_fixtures.VirtualApiTests.inject
    enable=api_fixtures.VirtualApiTests.enable

    def next_state(self, ws, predicate):
        for _ in range(50):
            msg=ws.receive_json()
            if predicate(msg['vision']):
                return msg['vision']
        self.fail('vision state did not arrive')

    def test_exclusive_handshake_disconnect_and_reconnect(self):
        self.enable()
        with self.client.websocket_connect('/ws/vision') as ws:
            ws.send_json(dict(type='hello',model_id='api-test'))
            hello=ws.receive_json()
            self.assertEqual(hello['type'],'hello')
            sid=hello['session_id']
            with self.assertRaises(WebSocketDisconnect):
                with self.client.websocket_connect('/ws/vision') as duplicate:
                    duplicate.send_json(dict(type='hello',model_id='duplicate'))
                    duplicate.receive_json()
            def send(seq, **extra):
                self.inject(seconds=.1)
                ws.send_json(dict(type='sample',session_id=sid,model_id='api-test',seq=seq,age_ms=0,
                    probabilities=dict(open=1,closed=0),**extra))
            send(1)
            self.next_state(ws,lambda v:v['sample_seq']==1)
            enabled=self.client.post('/api/vision/enable',json=dict(manager_token=self.runtime.manager_token))
            self.assertEqual(enabled.status_code,200,enabled.text)
            for seq in range(2,13):
                send(seq)
                self.next_state(ws,lambda v:v['sample_seq']==seq)
            self.assertTrue(self.runtime.vision.ready)
            prior=self.runtime.vision.received
            ws.send_json(dict(type='sample',session_id=sid,model_id='api-test',seq=12,age_ms=0,
                probabilities=dict(open=0,closed=1)))
            self.next_state(ws,lambda v:v['sample_seq']==12)
            self.assertEqual(self.runtime.vision.received,prior)
        self.assertFalse(self.runtime.vision.enabled)
        self.assertEqual(self.runtime.controller.open_req,1)
        with self.client.websocket_connect('/ws/vision') as ws:
            ws.send_json(dict(type='hello',model_id='api-test'))
            hello=ws.receive_json()
            self.assertNotEqual(hello['session_id'],sid)
            self.assertFalse(hello['vision']['enabled'])

    def test_config_and_local_origin_guard(self):
        response=self.client.patch('/api/vision/config',json=dict(parameters=dict(confirm_ms=900)))
        self.assertEqual(response.status_code,200)
        self.assertEqual(response.json()['parameters']['confirm_ms'],900)
        self.assertEqual(self.client.patch('/api/vision/config',json=dict(parameters={}),
            headers=dict(origin='https://foreign.invalid')).status_code,403)
        with self.assertRaises(WebSocketDisconnect):
            with self.client.websocket_connect('/ws/vision',headers=dict(origin='https://foreign.invalid')):
                pass

class FakeLink:
    def __init__(self): self.calls=[];self.latest=None;self.wait=None
    async def request(self,kind,**payload):
        self.calls.append((kind,payload))
        if kind=='cv_enable' and self.wait is not None:
            await self.wait.wait()
        return dict(type='ack')
    def renew(self): pass
    def clear_cv(self): self.latest=None
    def update_cv(self,payload): self.latest=payload

class ExecutorAuthorityTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp=vision_fixtures.RuntimeTests.asyncSetUp
    asyncTearDown=vision_fixtures.RuntimeTests.asyncTearDown
    tick=vision_fixtures.RuntimeTests.tick
    def physical(self):
        r=self.rt
        r.executor_kind='robot_no_power'
        r.robot_link=FakeLink()
        r.robot_hello=dict(capabilities=['cv_gripper_v1'])
        r.robot_parts=dict(gripper=dict(state='OPEN_READY',source='CV',cv=dict(generation=100,enabled=False)),
            control=dict(enabled=True),targets=dict(requested=dict(gripper_open_ratio=1),output_target=dict(gripper_open_ratio=1)))
        return r

    async def test_generation_alignment_and_delayed_telemetry(self):
        r=self.physical()
        await r.enable_vision(dict(manager_token=r.manager_token))
        self.assertEqual(r.vision.generation,101)
        remote=r.robot_parts['gripper']['cv']
        remote['generation']=101
        r.observe_robot_vision() # pre-enable snapshot may arrive after ACK
        self.assertTrue(r.vision.enabled)
        remote['enabled']=True
        r.observe_robot_vision()
        remote['enabled']=False
        r.observe_robot_vision()
        self.assertFalse(r.vision.enabled)
        await asyncio.gather(*tuple(r.vision_revocations))
        self.assertEqual(r.robot_link.calls[-1][0],'cv_disable')

    async def test_late_enable_ack_cannot_restore_disabled_cv(self):
        r=self.physical()
        r.robot_link.wait=asyncio.Event()
        task=asyncio.create_task(r.enable_vision(dict(manager_token=r.manager_token)))
        await asyncio.sleep(0)
        r.revoke_vision()
        r.robot_link.wait.set()
        with self.assertRaises(ValueError): await task
        await asyncio.gather(*tuple(r.vision_revocations))
        self.assertFalse(r.vision.enabled)
        self.assertIsNone(r.robot_link.latest)

    async def test_disable_while_waiting_for_old_revoke_does_not_send_enable(self):
        r=self.physical()
        gate=asyncio.Event()
        old=asyncio.create_task(gate.wait())
        r.vision_revocations.add(old)
        task=asyncio.create_task(r.enable_vision(dict(manager_token=r.manager_token)))
        await asyncio.sleep(0)
        r.revoke_vision()
        gate.set()
        with self.assertRaises(ValueError): await task
        await asyncio.gather(*tuple(r.vision_revocations))
        self.assertFalse(any(kind=='cv_enable' for kind,_ in r.robot_link.calls))

    async def test_legacy_capability_and_authoritative_source(self):
        r=self.physical()
        r.robot_parts['gripper']['source']='B'
        r.observe_robot_vision()
        self.assertEqual(r.vision.source,'B')
        r.robot_hello['capabilities']=[]
        with self.assertRaises(ValueError): await r.enable_vision(dict(manager_token=r.manager_token))
        self.assertFalse(r.vision_snapshot()['supported'])

if __name__=='__main__': unittest.main()

