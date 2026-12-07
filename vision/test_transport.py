import math
import asyncio
import json
import time
import unittest
from transport import Link, sample_packet


class TransportTests(unittest.TestCase):
    def result(self, stamp=10, seq=1):
        return {'stamp': stamp, 'seq': seq, 'probabilities': {'open': .9, 'closed': .1}}

    def test_capture_age_includes_inference_time(self):
        packet = sample_packet(self.result(), 'session', 'model', 10.2)
        self.assertAlmostEqual(packet['age_ms'], 200)
        self.assertIsNone(sample_packet(self.result(), 'session', 'model', 10.251))
        self.assertIsNone(sample_packet(self.result(), 'session', 'model', 9))

    def test_invalid_sample_never_serializes(self):
        for value in (math.nan, math.inf, -1, 1.2, True):
            sample = self.result()
            sample['probabilities']['open'] = value
            self.assertIsNone(sample_packet(sample, 's', 'm', 10))
        self.assertIsNone(sample_packet(self.result(seq=True), 's', 'm', 10))

    def test_local_connections_only(self):
        for url in ('wss://localhost/ws/vision', 'ws://example.com/ws/vision'):
            with self.assertRaises(ValueError):
                Link(url, 'model', lambda: (None, False, 0))


class SocketTests(unittest.IsolatedAsyncioTestCase):
    async def test_latest_only_rate_and_pause_disconnect(self):
        from websockets.asyncio.server import serve
        state = {'result': {'stamp': time.monotonic(), 'seq': 1,
                            'probabilities': {'open': .9, 'closed': .1}},
                 'active': True, 'generation': 0}
        packets, times, offline = [], [], asyncio.Event()
        expected = {'confirmed': 'open', 'progress': .5, 'status': 'confirming'}

        async def server(ws):
            hello = json.loads(await ws.recv())
            self.assertEqual(hello, {'type': 'hello', 'model_id': 'm'})
            await ws.send(json.dumps({'type': 'hello', 'session_id': 's', 'vision': expected}))
            async for raw in ws:
                packet = json.loads(raw)
                if packet['type'] == 'offline':
                    offline.set()
                    return
                packets.append(packet)
                times.append(time.monotonic())
                await ws.send(json.dumps({'type': 'status', 'vision': expected}))

        async with serve(server, '127.0.0.1', 0) as server:
            port = server.sockets[0].getsockname()[1]
            link = Link(f'ws://127.0.0.1:{port}/ws/vision', 'm',
                        lambda: (state['result'], state['active'], state['generation']))
            task = asyncio.create_task(link.run())
            try:
                for seq in range(2, 45):
                    state['result'] = {'stamp': time.monotonic(), 'seq': seq,
                                       'probabilities': {'open': .9, 'closed': .1}}
                    await asyncio.sleep(.012)
                await asyncio.sleep(.1)
                count = len(packets)
                await asyncio.sleep(.1)
                self.assertEqual(len(packets), count, 'Frozen inference result was resent')
                self.assertGreater(count, 3)
                self.assertEqual(len({p['seq'] for p in packets}), count)
                self.assertTrue(all(b - a >= .064 for a, b in zip(times, times[1:])))
                self.assertEqual(link.snapshot()['vision'], expected)
                state['active'] = False
                state['generation'] += 1
                await asyncio.wait_for(offline.wait(), .5)
            finally:
                link.stop.set()
                await asyncio.wait_for(task, 2)


if __name__ == '__main__':
    unittest.main()
