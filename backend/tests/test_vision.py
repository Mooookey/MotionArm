import asyncio
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest

from app.vision import VisionState
from app.virtual_api import VirtualRuntime
from test_virtual import Clock
from test_wearable import frame


class FilterTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.v = VisionState(self.clock)
        self.session = self.v.connect('model')
        self.seq = 0

    def sample(self, p=1., dt=.1, **changes):
        self.clock.now += dt
        self.seq += 1
        item = dict(session_id=self.session,model_id='model',seq=self.seq,age_ms=0,
                    probabilities=dict(open=p,closed=1-p))
        item.update(changes)
        return self.v.ingest(item)

    def enable(self):
        self.sample()
        self.v.enable()

    def test_time_and_distinct_sample_gate(self):
        self.enable()
        for _ in range(8):
            self.sample(dt=.01)
        self.assertIsNone(self.v.confirmed)
        for _ in range(9):
            self.sample(dt=.1)
        self.assertEqual(self.v.confirmed,'open')
        state = self.v.state_id
        for _ in range(20):
            self.sample()
        self.assertEqual(self.v.state_id,state)

    def test_spike_deadband_and_sustained_opposite(self):
        self.enable()
        for _ in range(12): self.sample()
        self.sample(0,dt=.05)
        for _ in range(5): self.sample(.5)
        self.assertEqual(self.v.confirmed,'open')
        for _ in range(14): self.sample(0)
        self.assertEqual(self.v.confirmed,'closed')
        self.assertEqual(self.v.state_id,2)

    def test_reconfirmation_restores_confirmed_label_without_new_output(self):
        self.enable()
        for _ in range(12): self.sample()
        identity=self.v.state_id
        for _ in range(6): self.sample(.5)
        for _ in range(16): self.sample()
        self.assertEqual(self.v.state_id,identity)
        self.assertEqual(self.v.status,'CONFIRMED')

    def test_invalid_samples_never_refresh_or_qualify(self):
        self.enable()
        self.sample()
        last = (self.v.last_capture,self.v.received,self.v.samples)
        for changes in [dict(seq=1),dict(seq=0),dict(age_ms=251),dict(age_ms=float('nan')),
                        dict(probabilities=dict(open=1.1,closed=-.1)),dict(session_id='old'),
                        dict(probabilities=dict(open=.7,closed=.7)),dict(seq=True)]:
            self.assertFalse(self.sample(**changes))
            self.assertEqual((self.v.last_capture,self.v.received,self.v.samples),last)

    def test_gap_resets_and_capture_time_not_receipt_time(self):
        self.enable()
        for _ in range(7): self.sample(dt=.1)
        self.sample(dt=.3)
        self.assertEqual(self.v.samples,1)
        self.assertIsNone(self.v.confirmed)
        for _ in range(7): self.sample(dt=.1)
        self.assertIsNone(self.v.confirmed)
        self.sample(dt=.1)
        self.assertEqual(self.v.confirmed,'open')

    def test_configuration_and_session_exclusivity(self):
        self.enable()
        with self.assertRaises(ValueError): self.v.configure(dict(threshold=.9))
        with self.assertRaises(ValueError): self.v.connect('other')
        old=self.session
        self.v.disconnect(old)
        self.assertFalse(self.v.enabled)
        self.session=self.v.connect('model')
        self.sample()
        self.assertFalse(self.v.enabled)
        self.v.configure(dict(threshold=.9))
        self.assertIsNone(self.v.confirmed)


class RuntimeTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.clock=Clock()
        self.rt=VirtualRuntime(Path(self.temp.name)/'r.db',Path(self.temp.name)/'c.json',self.clock)
        self.f=frame()
        self.seq=0
        self.session=self.rt.vision.connect('model')
        for _ in range(20): self.tick()
        await self.rt.initialize()

    async def asyncTearDown(self):
        self.rt.records.db.close()
        self.temp.cleanup()

    def tick(self, p=1.,dt=.05,send=True,b=0):
        self.clock.now+=dt
        self.f={**self.f, 'seq':self.f['seq']+1,'ms':self.f['ms']+round(dt*1000),'b':b}
        if self.rt.manager_token: self.rt.heartbeat(self.rt.manager_token)
        self.rt.receive(dict(type='frame',frame=self.f))
        if send:
            self.seq+=1
            self.rt.ingest_vision(dict(type='sample',session_id=self.session,model_id='model',seq=self.seq,
                age_ms=0,probabilities=dict(open=p,closed=1-p)))
        self.rt.step()

    async def enabled(self):
        await self.rt.enable_vision(dict(manager_token=self.rt.manager_token))

    async def test_open_prepare_close_hold_spike_and_release(self):
        await self.enabled()
        for _ in range(30): self.tick(0)
        self.assertEqual(self.rt.controller.open_req,1)
        for _ in range(30): self.tick(1)
        self.assertTrue(self.rt.vision.ready)
        for _ in range(30): self.tick(0)
        self.assertEqual(self.rt.controller.open_req,0)
        cycle=self.rt.controller.gripper_cycle
        for _ in range(15): self.tick(.5)
        self.tick(1)
        self.assertEqual(self.rt.controller.open_req,0)
        self.assertEqual(self.rt.controller.gripper_cycle,cycle)
        for _ in range(30): self.tick(1)
        self.assertEqual(self.rt.controller.open_req,1)

    async def test_timeout_no_reclose_and_rearm(self):
        await self.enabled()
        for _ in range(25): self.tick(1)
        for _ in range(640): self.tick(0)
        self.assertEqual(self.rt.controller.gripper_cycle,1)
        self.assertEqual(self.rt.controller.open_req,1)
        self.assertFalse(self.rt.vision.ready)
        for _ in range(25): self.tick(1)
        for _ in range(30): self.tick(0)
        self.assertEqual(self.rt.controller.gripper_cycle,2)

    async def test_disconnect_expiry_does_not_revive(self):
        await self.enabled()
        for _ in range(25): self.tick(1)
        for _ in range(30): self.tick(0)
        for _ in range(22): self.tick(send=False)
        self.assertFalse(self.rt.vision.enabled)
        self.assertEqual(self.rt.controller.open_req,1)
        for _ in range(30): self.tick(0)
        self.assertEqual(self.rt.controller.gripper_cycle,1)
        await self.rt.stop_control()
        for _ in range(20): self.tick(0)
        self.assertFalse(self.rt.controller.enabled)

    async def test_b_is_ignored_and_source_requires_stop(self):
        self.tick(b=1)
        self.assertEqual(self.rt.controller.open_req,1)
        with self.assertRaises(ValueError): await self.rt.select_gripper_source('B')
        await self.rt.stop_control()
        for _ in range(5): self.tick()
        await self.rt.select_gripper_source('B')
        self.assertEqual(self.rt.controller.gripper_source,'B')

    async def test_recording_contains_cv_metadata_and_events(self):
        await self.enabled()
        record=self.rt.start_record('CV')
        for _ in range(25): self.tick(1)
        for _ in range(30): self.tick(0)
        detail=self.rt.records.get(record['id'],detail=True)
        self.assertEqual(detail['metadata']['gripper_source'],'CV')
        self.assertTrue(any(e['code']=='CV_STATE' for e in detail['events']))
        self.assertIn('vision',detail['frames'][-1])


if __name__=='__main__': unittest.main()
