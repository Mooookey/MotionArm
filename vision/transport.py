"""Latest-only local inference transport. No serial access or local stabilization."""
import asyncio
import json
import math
import threading
import time
from urllib.parse import urlparse


def sample_packet(result, session_id, model_id, now):
    """Reject stale results before serialization; age includes inference time."""
    if result is None:
        return None
    age = (now - result['stamp']) * 1000
    probabilities = result['probabilities']
    if (not 0 <= age <= 250 or type(result['seq']) is not int
            or not 0 <= result['seq'] <= 0xffffffff
            or set(probabilities) != {'open', 'closed'}
            or any(type(x) not in (int, float) or not math.isfinite(x) or not 0 <= x <= 1
                   for x in probabilities.values())
            or abs(sum(probabilities.values()) - 1) > .001):
        return None
    return {'type': 'sample', 'session_id': session_id, 'model_id': model_id,
            'seq': result['seq'], 'age_ms': age, 'probabilities': probabilities}


class Link:
    def __init__(self, url, model_id, source, clock=time.monotonic):
        parsed = urlparse(url)
        if parsed.scheme != 'ws' or parsed.hostname not in ('localhost', '127.0.0.1', '::1'):
            raise ValueError('Only local ws:// backend connections are supported')
        self.url, self.model_id, self.source, self.clock = url, model_id, source, clock
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.state = {'connection': 'waiting', 'detail': '等待新鲜推理结果', 'vision': None}
        self.thread = threading.Thread(target=lambda: asyncio.run(self.run()), daemon=True,
                                       name='vision-websocket')

    def start(self):
        self.thread.start()

    def snapshot(self):
        with self.lock:
            return dict(self.state)

    def publish(self, **changes):
        with self.lock:
            self.state.update(changes)

    async def run(self):
        from websockets.asyncio.client import connect
        while not self.stop.is_set():
            result, active, generation = self.source()
            if not active or result is None or self.clock() - result['stamp'] > .25:
                self.publish(connection='waiting', detail='等待摄像头与新鲜推理结果', vision=None)
                await asyncio.sleep(.05)
                continue
            try:
                async with connect(self.url, open_timeout=2, close_timeout=.3,
                                   max_size=32768, max_queue=1, proxy=None) as ws:
                    await ws.send(json.dumps({'type': 'hello', 'model_id': self.model_id}))
                    hello = json.loads(await asyncio.wait_for(ws.recv(), 2))
                    if hello.get('type') != 'hello' or not isinstance(hello.get('session_id'), str):
                        raise ValueError(hello.get('detail', hello.get('reason', '识别会话被拒绝')))
                    session = hello['session_id']
                    # Results captured before the handshake never enter a new session.
                    current, _, _ = self.source()
                    last_seq = current['seq'] if current else -1
                    next_send = self.clock()
                    self.publish(connection='connected', detail='后端已连接；请在网页手动启用 CV',
                                 vision=hello.get('vision'))
                    while not self.stop.is_set():
                        result, active, current_generation = self.source()
                        now = self.clock()
                        if (not active or generation != current_generation or result is None
                                or now - result['stamp'] > 1):
                            await ws.send(json.dumps({'type': 'offline', 'session_id': session}))
                            break
                        if now >= next_send and result['seq'] > last_seq:
                            packet = sample_packet(result, session, self.model_id, now)
                            last_seq = result['seq']
                            if packet is not None:
                                await ws.send(json.dumps(packet, allow_nan=False))
                                next_send = now + 1 / 15
                        try:
                            reply = json.loads(await asyncio.wait_for(ws.recv(), .025))
                            if reply.get('type') in ('hello', 'status'):
                                self.publish(vision=reply.get('vision'))
                            elif reply.get('type') == 'error':
                                self.publish(detail=str(reply.get('detail', reply)))
                        except asyncio.TimeoutError:
                            pass
            except Exception as exc:
                self.publish(connection='disconnected', detail=f'{type(exc).__name__}: {exc}', vision=None)
                for _ in range(30):
                    if self.stop.is_set():
                        break
                    await asyncio.sleep(.05)
        self.publish(connection='disconnected', detail='识别窗口已退出', vision=None)
