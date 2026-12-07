"""Web-owned camera lifecycle without a camera or robot."""
import asyncio
import json
from pathlib import Path
import subprocess
import time
import unittest
from unittest.mock import patch

from app.vision_client import VisionClient
from helpers import temporary_directory
import test_virtual_api as api_fixtures


class Child:
    def __init__(self): self.returncode=None; self.terminated=False
    def poll(self): return self.returncode
    def wait(self,timeout):
        if not self.terminated: raise subprocess.TimeoutExpired('camera',timeout)
        return self.returncode
    def terminate(self): self.terminated=True;self.returncode=-15
    def kill(self): self.terminated=True;self.returncode=-9


class ClientTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp=temporary_directory('web-camera-')
        self.root=Path(self.temp.name)
        (self.root/'data/vision').mkdir(parents=True)
        (self.root/'python.exe').touch()
        (self.root/'data/vision/client.json').write_text('{}')
        (self.root/'data/vision/launcher.json').write_text(json.dumps({'python':'python.exe'}))
        self.client=VisionClient(self.root)

    async def asyncTearDown(self): self.temp.cleanup()

    async def test_idempotent_start_terminate_and_restart(self):
        child=Child()
        with patch.dict('os.environ',{'MOTIONARM_VISION_PYTHON':''}), patch('app.vision_client.subprocess.Popen',return_value=child) as spawn:
            await self.client.start()
            first=self.client.directory
            await self.client.start()
            self.assertEqual(spawn.call_count,1)
            args=spawn.call_args.args[0]
            self.assertIn('--headless',args)
            self.assertNotIn('shell',spawn.call_args.kwargs)
            self.assertFalse(self.client.snapshot()['preview'])
            (first/'preview.jpg').write_bytes(b'jpeg')
            (first/'status.json').write_text(json.dumps(dict(state='RUNNING',message='ok',updated_at=time.time())))
            self.assertEqual(self.client.preview(),b'jpeg')
            self.assertTrue(self.client.snapshot()['running'])
            result=await self.client.stop()
            self.assertTrue(child.terminated)
            self.assertFalse(result['running'])
            self.assertIsNone(self.client.preview())
            self.assertTrue((first/'stop').exists())
            # Repeated stop needs no fresh samples or lease.
            self.assertEqual((await self.client.stop())['state'],'STOPPED')
            spawn.return_value=Child()
            await self.client.start()
            self.assertNotEqual(self.client.directory,first)
            self.assertIsNone(self.client.preview())
            await self.client.stop()

    async def test_missing_configuration_is_actionable(self):
        (self.root/'data/vision/client.json').unlink()
        with self.assertRaisesRegex(ValueError,'推理环境'):
            await self.client.start()

    async def test_error_and_stale_preview(self):
        child=Child()
        with patch.dict('os.environ',{'MOTIONARM_VISION_PYTHON':''}), patch('app.vision_client.subprocess.Popen',return_value=child):
            await self.client.start()
            (self.client.directory/'preview.jpg').write_bytes(b'old')
            (self.client.directory/'status.json').write_text(json.dumps(dict(state='RUNNING',message='ok',updated_at=time.time()-10)))
            self.assertIsNone(self.client.preview())
            (self.client.directory/'status.json').write_text(json.dumps(dict(state='ERROR',message='camera failed',updated_at=time.time())))
            child.returncode=0
            self.assertEqual(self.client.snapshot()['state'],'ERROR')
            await self.client.stop()
            self.assertEqual(self.client.snapshot()['state'],'STOPPED')


class ClientApiTests(unittest.TestCase):
    setUp=api_fixtures.VirtualApiTests.setUp
    tearDown=api_fixtures.VirtualApiTests.tearDown

    def test_stop_without_lease_or_live_telemetry(self):
        self.runtime.vision.enabled=True
        response=self.client.post('/api/vision/client/stop',json={})
        self.assertEqual(response.status_code,200,response.text)
        self.assertFalse(self.runtime.vision.enabled)
        self.assertFalse(response.json()['running'])
        self.assertEqual(self.client.get('/api/vision/client/preview').status_code,204)
        self.assertEqual(self.client.post('/api/vision/disable',json={}).status_code,200)

    def test_foreign_origin_cannot_launch_or_stop(self):
        for action in ('start','stop'):
            self.assertEqual(self.client.post('/api/vision/client/'+action,json={},
                headers={'origin':'https://foreign.invalid'}).status_code,403)
