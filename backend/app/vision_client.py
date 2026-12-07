"""Own one locally configured inference child; never accept commands from HTTP."""
import asyncio
import json
import os
from pathlib import Path
import subprocess
import time
from uuid import uuid4


class VisionClient:
    def __init__(self, root):
        self.root = Path(root)
        self.directory = None
        self.process = None
        self.lock = asyncio.Lock()

    def settings(self):
        local = self.root/'data/vision/launcher.json'
        config = json.loads(local.read_text(encoding='utf-8-sig')) if local.exists() else {}
        python = Path(os.environ.get('MOTIONARM_VISION_PYTHON') or config.get('python') or
                      self.root/'data/vision/.venv/Scripts/python.exe')
        if not python.is_absolute():
            python = self.root/python
        client = self.root/'data/vision/client.json'
        if not python.is_file() or not client.is_file():
            raise ValueError('未配置推理环境。请设置 data/vision/launcher.json 的 python 和 client.json。')
        return python, client

    def snapshot(self):
        running = self.process is not None and self.process.poll() is None
        value = dict(running=running, state='STARTING' if running else 'STOPPED',
                     message='正在加载模型和打开摄像头' if running else '识别未启动', preview=False)
        if self.directory:
            try:
                status = json.loads((self.directory/'status.json').read_text(encoding='utf-8'))
                age = time.time()-status['updated_at']
                if running and 0 <= age < 3:
                    value.update(state=status['state'], message=status['message'],
                                 inference_ms=status.get('inference_ms'),sample_age_ms=status.get('sample_age_ms'))
                    image = self.directory/'preview.jpg'
                    value['preview'] = image.is_file() and time.time()-image.stat().st_mtime < 2
                elif not running and status.get('state') == 'ERROR':
                    value.update(state='ERROR', message=status['message'])
                elif running and age >= 3:
                    value.update(state='STARTING',message='等待识别进程响应；可随时结束并重开')
            except (OSError, ValueError, KeyError, TypeError):
                pass
        if self.process is not None and not running and self.process.returncode not in (0, None):
            if value['state'] != 'ERROR':
                value.update(state='ERROR',message='识别进程异常退出，请查看 data/vision/logs/web-client.log')
        return value

    async def start(self):
        async with self.lock:
            if self.process is not None and self.process.poll() is None:
                return self.snapshot()
            python, config = self.settings()
            # A unique directory prevents a previous process's frames from appearing live.
            self.directory = self.root/'data/vision/preview'/uuid4().hex
            self.directory.mkdir(parents=True)
            logs = self.root/'data/vision/logs'
            logs.mkdir(parents=True,exist_ok=True)
            with (logs/'web-client.log').open('ab') as output:
                self.process = subprocess.Popen([str(python), '-X', 'utf8',
                    str(self.root/'vision/linked_gesture.py'), '--config', str(config),
                    '--headless', '--preview-dir', str(self.directory)],
                    cwd=self.root, stdin=subprocess.DEVNULL, stdout=output, stderr=output,
                    creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
            return self.snapshot()

    async def stop(self):
        async with self.lock:
            child = self.process
            if child is not None and child.poll() is None:
                # Request graceful release first; bound the wait even for a hung camera.
                (self.directory/'stop').touch()
                try:
                    await asyncio.to_thread(child.wait, timeout=1.2)
                except subprocess.TimeoutExpired:
                    child.terminate()
                    try:
                        await asyncio.to_thread(child.wait, timeout=1)
                    except subprocess.TimeoutExpired:
                        child.kill()
                        await asyncio.to_thread(child.wait, timeout=1)
            self.process = None
            self.directory = None
            return self.snapshot()

    def preview(self):
        if self.snapshot()['preview']:
            try:
                return (self.directory/'preview.jpg').read_bytes()
            except OSError:
                pass
        return None
