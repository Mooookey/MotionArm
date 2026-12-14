"""Whole-package physical replay compiler, authority races and durable outcomes."""
import asyncio
from concurrent.futures import Future
from copy import deepcopy
from hashlib import sha256
import json
import tempfile
from pathlib import Path
import unittest

from app.physical_replay import (HEADER, KNOT, EVENT, compile_record, decode_package, coefficients, crc16, canonical, extrema)
from app.robot import trial_profile
from app.physical_runtime import RunLog
import test_powered as powered
import test_virtual_api as api

PROFILE, HASH = trial_profile()


def source_record(count=4):
    frames = []
    for index in range(count):
        parts = powered.powered_parts(index+1, "holding", True, True)
        parts["health"]["ev_drop"] = 0
        q = {"base_yaw_deg": index/(count-1), "shoulder_down_deg": 45., "elbow_down_deg": 45., "gripper_open_ratio": 1.}
        frames.append({"seq": index+1, "t_ms": index*200, "requested": q.copy(), "output_target": q.copy(), "measured": None,
                       "executor": {"kind": "robot_powered", "mode": "robot_powered", "connected": True,
                                    "identity": "C0:CD:D6:D0:9B:54", "output_locked": False,
                                    "boot_id": "robot-test", "profile_hash": HASH},
                       "output": parts["output"], "health": parts["health"],
                       "imu": {"valid": True, "age_ms": 0, "who": 104, "calibration_samples": 250,
                               "reject_reason": 0, "quaternion": [1.,0.,0.,0.], "gyro_dps": [0.,0.,0.], "accel_g": [0.,0.,1.]}, "buttons": {},
                       "gripper": {"cycle_id": 0, "state": "OPEN_READY"}})
    metadata = {"schema_version": 5, "executor": "robot_powered", "input": "esp_now", "profile_hash": HASH, "config_id": HASH,
                "controller_version": PROFILE["mapping_version"], "joint_signs": PROFILE["joint_signs"],
                "mounting": {"joint_signs": PROFILE["joint_signs"]}, "measured": None,
                "angle_convention": "base_yaw_shoulder_down_elbow_relative_down_gripper_open_ratio_v1",
                "gripper_policy": "close_cycle_5000ms_including_motion_v1", "robot_boot": "robot-test", "wearable_boot": 123,
                "robot_mac": "C0:CD:D6:D0:9B:54", "event_baseline": {"ev_drop": 0, "event_seq": 0}}
    return {"id": "source", "status": "completed", "frame_count": count, "duration_ms": (count-1)*200,
            "metadata": metadata, "frames": frames, "events": []}


class CompilerTests(unittest.TestCase):
    def test_independent_golden_layout_midpoint_crc_and_sha(self):
        fixture = json.loads((Path(__file__).resolve().parents[2]/"firmware/tests/replay_golden.json").read_text())
        raw = bytes.fromhex(fixture["payload_hex"])
        self.assertEqual(sha256(raw).hexdigest(), fixture["payload_sha256"])
        package = decode_package(raw, PROFILE, HASH)
        packed = HEADER.pack(b"MAR1", 1, 96, len(fixture["knots"]), len(fixture["events"]), fixture["motion_duration_ms"],
                             fixture["source_knot_count"], fixture["entry_duration_ms"], bytes.fromhex(HASH[7:]), bytes.fromhex(fixture["source_sha256"]), 1)
        packed += b"".join(KNOT.pack(k["t_ms"], *k["q"], *k["v"]) for k in fixture["knots"])
        packed += b"".join(EVENT.pack(e["t_ms"], e["cycle"], e["kind"]) for e in fixture["events"])
        self.assertEqual(packed, raw)
        for axis in range(3):
            p, v, c, d, dt = coefficients(package["knots"][1], package["knots"][2], axis)
            self.assertAlmostEqual(p+v+c+d, fixture["sample"]["q"][axis])
            self.assertAlmostEqual(v+2*c+3*d, fixture["sample"]["v"][axis])
        self.assertEqual(crc16(b"123456789"), 0x29b1)

    def test_current_cv_and_hold_records_are_accepted_without_mutation(self):
        for policy in ('close_cycle_30000ms_including_motion_v1', 'b_hold_close_cycle_30000ms_including_motion_v2'):
            record = source_record(40)
            record['metadata'].update(schema_version=6, gripper_policy=policy, gripper_source='CV')
            record['events'] = [dict(event_seq=1, code='GRIPPER_CLOSE', t_ms=200),
                                dict(event_seq=2, code='GRIPPER_OPEN', t_ms=6000)]
            for frame in record['frames']:
                frame['gripper']['cycle_id'] = int(frame['t_ms'] >= 200)
                frame['requested']['gripper_open_ratio'] = 0 if 200 <= frame['t_ms'] < 6000 else 1
            before = canonical(record)
            result = compile_record(record, PROFILE, HASH, [0,45,45])
            events = decode_package(result['payload'], PROFILE, HASH)['events']
            self.assertGreater(events[1][0]-events[0][0], 5000)
            self.assertLessEqual(events[1][0]-events[0][0], 30000)
            self.assertEqual(canonical(record), before)

    def test_original_timestamps_and_limits_preserved_without_mutating_source(self):
        record = source_record(301)
        before = canonical(record)
        package = compile_record(record, PROFILE, HASH, [-45, 20, 60])
        self.assertEqual(package['source_knots'], 301)
        self.assertEqual(len(package['knots']), 302)
        self.assertEqual(package['motion_duration_ms']-package['entry_duration_ms'], record['duration_ms'])
        for knot, frame in zip(package['knots'][1:], record['frames']):
            self.assertEqual(knot[0]-package['entry_duration_ms'], frame['t_ms'])
        extrema(package['knots'], PROFILE)
        self.assertLessEqual(package['tracking_error_deg'], 3.00001)
        self.assertEqual(canonical(record), before)
        self.assertEqual(package['source_sha256'], sha256(before).hexdigest())

    def test_impossible_original_speed_is_rejected_instead_of_silently_slowed(self):
        record = source_record(40)
        record['frames'][20]['output_target']['base_yaw_deg'] = 45
        with self.assertRaisesRegex(ValueError, '原速回放'):
            compile_record(record, PROFILE, HASH, [0,45,45])

    def test_reject_source_corruption_and_hidden_curve_extrema(self):
        for modify in (lambda r: r.update(status="interrupted"),
                       lambda r: r["metadata"].update(executor="virtual"),
                       lambda r: r["metadata"].update(profile_hash="sha256:"+"0"*64),
                       lambda r: r["frames"][1].update(measured={"base": 1}),
                       lambda r: r["frames"][1]["output"].update(pwm_enabled=False),
                       lambda r: r["frames"][1]["executor"].update(output_locked=True),
                       lambda r: r["frames"][1].update(imu={}),
                       lambda r: r["metadata"].pop("measured"),
                       lambda r: r["metadata"]["event_baseline"].update(event_seq=None),
                       lambda r: r["frames"][1].update(t_ms=500),
                       lambda r: r["frames"][1]["imu"].update(boot=999),
                       lambda r: r["frames"][1]["health"]["wireless"].update(status="stale"),
                       lambda r: r["frames"][1]["output_target"].update(base_yaw_deg=float("nan")),
                       lambda r: r["frames"][1]["health"].update(ev_drop=1)):
            record = source_record(); modify(record)
            with self.assertRaises(ValueError): compile_record(record, PROFILE, HASH, [0,45,45])
        # Endpoints fit, but their tangents create an unobserved overshoot.
        with self.assertRaises(ValueError):
            extrema([(0, [44,45,45], [20,0,0]), (1000, [44,45,45], [-20,0,0])], PROFILE)

    def test_legacy_source_open_event_is_preserved_with_thirty_second_replay_cap(self):
        record = source_record(40)
        record["events"] = [{"event_seq": 1, "code": "GRIPPER_CLOSE", "t_ms": 200},
                            {"event_seq": 2, "code": "GRIPPER_AUTO_OPEN", "t_ms": 5200}]
        for frame in record["frames"]:
            frame["gripper"]["cycle_id"] = int(frame["t_ms"] >= 200)
            frame["requested"]["gripper_open_ratio"] = 0 if 200 <= frame["t_ms"] < 5200 else 1
        compiled = compile_record(record, PROFILE, HASH, [0,45,45])
        events = decode_package(compiled["payload"], PROFILE, HASH)["events"]
        self.assertEqual(events[1][0]-events[0][0], 5000)
        broken = deepcopy(record); broken["events"].pop()
        with self.assertRaises(ValueError): compile_record(broken, PROFILE, HASH, [0,45,45])


class PhysicalApiTests(unittest.TestCase):
    setUp = api.VirtualApiTests.setUp
    tearDown = api.VirtualApiTests.tearDown
    on_server = api.VirtualApiTests.on_server
    status = api.VirtualApiTests.status
    setup_robot = powered.PoweredApiTests.setup_robot
    action = powered.PoweredApiTests.action

    def seed(self):
        record = source_record()
        def write():
            item = self.runtime.records.start("physical source", "wearable", "robot-test:123", HASH, "robot_powered", "robot-usb-v3", record["metadata"])
            for f in record["frames"]: self.runtime.records.append("robot-test:123", HASH, f["t_ms"], f)
            return self.runtime.records.finish()["id"]
        return self.on_server(write)

    def setup_ready(self):
        self.setup_robot()
        rid = self.seed()
        response = self.client.post("/api/physical-replays/preflight", json={"record_id": rid})
        self.assertEqual(response.status_code, 200, response.text)
        self.plan = response.json()
        self.assertTrue(self.plan["ok"], self.plan)
        self.action("prepare", "prepare")
        self.action("enable-output", "enable", supported=True, power_confirmed=True, startup_aligned=True)
        original = self.link.request
        runtime = self.runtime
        owner = self
        self.chunks = bytearray()
        self.chunk_sent = []
        async def request(kind, **body):
            if not kind.startswith("replay_"): return await original(kind, **body)
            self.link.calls.append((kind, body))
            if kind == "replay_begin":
                self.chunks.clear(); self.emit("uploading", body["trajectory_id"])
            elif kind == "replay_chunk":
                self.chunk_sent.append(__import__("time").monotonic())
                data = bytes.fromhex(body["data"])
                self.assertEqual(crc16(data), body["crc16"])
                self.chunks.extend(data)
                return {"type": "chunk_ack", "ok": True, "trajectory_id": body["trajectory_id"], "index": body["index"], "next_index": body["index"]+1}
            elif kind == "replay_commit":
                decode_package(bytes(self.chunks), PROFILE, HASH)
                self.emit("ready", body["trajectory_id"])
            elif kind == "replay_start": self.emit("running", body["trajectory_id"], body["run_id"])
            return {"type": "ack"}
        self.link.request = request
        self.body = {**self.binding, "manager_token": self.runtime.manager_token, "preflight_id": self.plan["preflight_id"], "request_id": "upload"}

    def emit(self, phase, trajectory=None, run=None, elapsed=0, proof=True):
        self.link.number += 1
        p = powered.powered_parts(self.link.number, "holding", True)
        p["replay"].update(phase=phase, trajectory_id=trajectory, run_id=run, elapsed_ms=elapsed,
                           duration_ms=self.plan["motion_duration_ms"], reason=None)
        if phase in ("aligning", "running", "releasing"):
            p["control"].update(owner="REPLAY", enabled=False, armed=False, reference_quaternion=None)
        self.runtime.robot_receive({"type": "snapshot", "parts": p})
        if phase == "completed" and proof:
            self.runtime.robot_receive({"type": "event", "v": 4, "seq": 100000, "boot_id": "robot-test",
                                        "event_seq": 1, "code": "REPLAY_COMPLETED", "t_ms": p["control"]["t_ms"]-1})

    def test_explicit_upload_start_robot_completion_durable_log_and_unchanged_source(self):
        self.setup_ready()
        original = self.client.get("/api/recordings/"+self.plan["record_id"]).json()
        response = self.client.post("/api/physical-replays/upload", json=self.body)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertTrue(all(b-a >= .039 for a, b in zip(self.chunk_sent, self.chunk_sent[1:])))
        self.assertEqual(self.status()["physical_replay"]["phase"], "ready")
        self.assertFalse(self.status()["control"]["enabled"])
        response = self.client.post("/api/physical-replays/start", json={**self.body, "request_id": "start"})
        self.assertEqual(response.status_code, 200, response.text)
        run = response.json()["run_id"]
        self.assertEqual(self.status()["control"]["owner"], "REPLAY")
        self.on_server(lambda: self.emit("completed", self.plan["trajectory_id"], run, self.plan["motion_duration_ms"]))
        log = self.client.get("/api/physical-replays/runs/"+run).json()
        self.assertEqual(log["status"], "completed")
        self.assertEqual(log["robot_boot"], "robot-test")
        self.assertIsNone(log["final_state"]["measured"])
        self.assertEqual(self.client.get("/api/recordings/"+self.plan["record_id"]).json(), original)
        self.assertEqual(sum(k == "init" for k, _ in self.link.calls), 0)

    def test_delayed_last_chunk_after_stop_cannot_commit_or_take_new_session(self):
        self.setup_ready()
        async def scenario():
            real = self.link.request
            entered, release = asyncio.Event(), asyncio.Event()
            async def delayed(kind, **body):
                result = await real(kind, **body)
                if kind == "replay_chunk" and (body["index"]+1)*96 >= len(self.runtime.physical_runs.plans[self.plan["preflight_id"]]["payload"]):
                    entered.set(); await release.wait()
                return result
            self.link.request = delayed
            task = asyncio.create_task(self.runtime.physical_runs.upload(self.body))
            await entered.wait()
            await self.runtime.stop_control()
            self.runtime.start_manager()  # a later explicit workflow may exist.
            release.set()
            with self.assertRaises(ValueError): await task
        self.on_server(scenario)
        self.assertFalse(any(k == "replay_commit" for k, _ in self.link.calls))

    def test_slow_durable_intent_stop_and_reprepare_prevents_late_start(self):
        self.setup_ready()
        self.assertEqual(self.client.post("/api/physical-replays/upload", json=self.body).status_code, 200)
        async def scenario():
            real = self.runtime.physical_runs.logs.put
            pending = Future()
            self.runtime.physical_runs.logs.put = lambda row: pending if row["status"] == "starting" else real(row)
            task = asyncio.create_task(self.runtime.physical_runs.start({**self.body, "request_id": "start"}))
            await asyncio.sleep(.02)
            await self.runtime.stop_control()
            self.runtime.start_manager()
            pending.set_result({})
            with self.assertRaises(ValueError): await task
            self.runtime.physical_runs.logs.put = real
        self.on_server(scenario)
        self.assertFalse(any(k == "replay_start" for k, _ in self.link.calls))

    def test_communication_loss_is_durably_unknown_without_fabricated_open_completion(self):
        self.setup_ready()
        self.assertEqual(self.client.post("/api/physical-replays/upload", json=self.body).status_code, 200)
        response = self.client.post("/api/physical-replays/start", json={**self.body, "request_id": "start"})
        run = response.json()["run_id"]
        self.on_server(lambda: self.runtime.robot_receive({"type": "offline", "detail": "wire disconnected"}))
        result = self.client.get("/api/physical-replays/runs/"+run).json()
        self.assertEqual(result["status"], "interrupted")
        self.assertFalse(result["known"])
        self.assertNotEqual(result["status"], "completed")
        self.assertFalse(self.status()["physical_replay"]["known"])

    def test_previous_cached_results_cannot_migrate_to_new_prepared_session(self):
        self.setup_ready()
        self.body["request_id"] = "r"*64
        self.assertEqual(self.client.post("/api/physical-replays/upload", json=self.body).status_code, 200)
        start_body = {**self.body, "request_id": "s"*64}
        self.assertEqual(self.client.post("/api/physical-replays/start", json=start_body).status_code, 200)
        self.client.post("/api/physical-replays/stop")
        self.action("prepare", "new-prepare")
        calls = len(self.link.calls)
        refreshed = {**self.body, "manager_token": self.runtime.manager_token}
        self.assertEqual(self.client.post("/api/physical-replays/upload", json=refreshed).status_code, 409)
        self.assertEqual(self.client.post("/api/physical-replays/start", json={**start_body, "manager_token": self.runtime.manager_token}).status_code, 409)
        self.assertEqual(len(self.link.calls), calls)

    def test_completed_log_is_immutable_when_old_terminal_is_reported_during_new_following(self):
        self.setup_ready()
        self.client.post("/api/physical-replays/upload", json=self.body)
        run = self.client.post("/api/physical-replays/start", json={**self.body, "request_id": "start"}).json()["run_id"]
        self.on_server(lambda: self.emit("completed", self.plan["trajectory_id"], run, self.plan["motion_duration_ms"]))
        before = self.client.get("/api/physical-replays/runs/"+run).json()
        def next_control():
            parts = deepcopy(self.runtime.robot_parts)
            for item in parts.values(): item["snapshot_id"] += 1; item["t_ms"] += 200
            parts["control"].update(owner="WEARABLE", enabled=True, reference_quaternion=[1.,0.,0.,0.], delta_rotation_vector_deg=[0.,0.,0.])
            parts["targets"]["output_target"]["base_yaw_deg"] = 40
            self.runtime.robot_receive({"type": "snapshot", "parts": parts})
            self.runtime.physical_runs.event({"boot_id": "robot-test", "code": "GRIPPER_OPEN_TARGET", "t_ms": parts["control"]["t_ms"]})
        self.on_server(next_control)
        self.assertEqual(self.client.get("/api/physical-replays/runs/"+run).json(), before)

    def test_terminal_open_state_retries_after_log_queue_recovers(self):
        self.setup_ready()
        self.client.post("/api/physical-replays/upload", json=self.body)
        run = self.client.post("/api/physical-replays/start", json={**self.body, "request_id": "start"}).json()["run_id"]
        def fail_terminal():
            manager = self.runtime.physical_runs
            original = manager.logs.put
            def full(row): raise ValueError("queue full")
            manager.logs.put = full
            parts = deepcopy(self.runtime.robot_parts)
            for item in parts.values(): item["snapshot_id"] += 1; item["t_ms"] += 200
            parts["replay"].update(phase="aborted", reason="SOFTWARE_STOP", stop_ms=parts["control"]["t_ms"])
            parts["control"].update(owner="NONE")
            parts["output"]["prepared"] = False
            parts["targets"]["output_target"]["gripper_open_ratio"] = .3
            parts["gripper"]["state"] = "OPENING"
            manager.receive(parts)
            manager.event({"boot_id": "robot-test", "code": "GRIPPER_OPEN_TARGET", "t_ms": parts["control"]["t_ms"]+900})
            parts["targets"]["output_target"]["gripper_open_ratio"] = 1
            parts["gripper"]["state"] = "OPEN_READY"
            manager.receive(parts)
            manager.logs.put = original
            return parts
        parts = self.on_server(fail_terminal)
        async def recover():
            await asyncio.wrap_future(self.runtime.physical_runs.logs.get(run))
            self.runtime.physical_runs.receive(parts)
            await asyncio.wrap_future(self.runtime.physical_runs.logs.get(run))
        self.on_server(recover)
        result = self.client.get("/api/physical-replays/runs/"+run).json()
        self.assertEqual(result["status"], "aborted")
        self.assertEqual(result["final_state"]["targets"]["output_target"]["gripper_open_ratio"], 1)
        self.assertTrue(any(event.get("code") == "GRIPPER_OPEN_TARGET" for event in result["events"]))

    def test_completed_snapshot_waits_for_late_release_event_before_archive(self):
        self.setup_ready()
        self.client.post("/api/physical-replays/upload", json=self.body)
        run = self.client.post("/api/physical-replays/start", json={**self.body, "request_id": "start"}).json()["run_id"]
        self.on_server(lambda: self.emit("completed", self.plan["trajectory_id"], run, self.plan["motion_duration_ms"], False))
        pending = self.client.get("/api/physical-replays/runs/"+run).json()
        self.assertEqual(pending["status"], "releasing")
        self.assertEqual(self.status()["physical_replay"]["phase"], "releasing")
        stamp = self.runtime.robot_parts["control"]["t_ms"]-1
        self.on_server(lambda: self.runtime.physical_runs.event({"boot_id": "robot-test", "event_seq": 7,
                        "code": "GRIPPER_OPEN_TARGET", "t_ms": stamp}))
        self.assertEqual(self.client.get("/api/physical-replays/runs/"+run).json()["status"], "releasing")
        self.on_server(lambda: self.runtime.physical_runs.event({"boot_id": "robot-test", "event_seq": 8,
                        "code": "REPLAY_COMPLETED", "t_ms": stamp}))
        complete = self.client.get("/api/physical-replays/runs/"+run).json()
        self.assertEqual(complete["status"], "completed")
        self.assertTrue(any(e.get("code") == "GRIPPER_OPEN_TARGET" for e in complete["events"]))
        frozen = deepcopy(complete["final_state"])
        self.on_server(lambda: self.runtime.physical_runs.event({"boot_id": "robot-test", "event_seq": 9,
                        "code": "GRIPPER_OPEN_TARGET", "t_ms": stamp+500}))
        self.assertEqual(self.client.get("/api/physical-replays/runs/"+run).json()["final_state"], frozen)

    def test_missing_completion_event_becomes_unknown_instead_of_false_completion(self):
        self.setup_ready()
        self.client.post("/api/physical-replays/upload", json=self.body)
        run = self.client.post("/api/physical-replays/start", json={**self.body, "request_id": "start"}).json()["run_id"]
        self.on_server(lambda: self.emit("completed", self.plan["trajectory_id"], run, self.plan["motion_duration_ms"], False))
        self.clock.now += 2.1
        self.on_server(lambda: self.emit("completed", self.plan["trajectory_id"], run, self.plan["motion_duration_ms"], False))
        row = self.client.get("/api/physical-replays/runs/"+run).json()
        self.assertEqual(row["status"], "interrupted")
        self.assertEqual(row["reason"], "COMPLETION_EVENT_MISSING")
        self.assertFalse(row["known"])
        self.assertFalse(self.status()["physical_replay"]["known"])

    def test_completion_stop_zero_after_uint32_wrap_matches_event_zero(self):
        self.setup_ready()
        self.client.post("/api/physical-replays/upload", json=self.body)
        run = self.client.post("/api/physical-replays/start", json={**self.body, "request_id": "start"}).json()["run_id"]
        def complete_across_wrap():
            manager = self.runtime.physical_runs
            manager.run["started_robot_ms"] = (2**32-self.plan["motion_duration_ms"]) % 2**32
            parts = deepcopy(self.runtime.robot_parts)
            for item in parts.values(): item["t_ms"] = 16
            parts["replay"].update(phase="completed", stop_ms=0, elapsed_ms=self.plan["motion_duration_ms"])
            parts["control"]["owner"] = "NONE"
            manager.receive(parts)
            self.assertEqual(manager.run["terminal_robot_ms"], 0)
            manager.event({"boot_id": "robot-test", "event_seq": 1, "code": "REPLAY_COMPLETED", "t_ms": 0})
        self.on_server(complete_across_wrap)
        saved = self.client.get("/api/physical-replays/runs/"+run).json()
        self.assertEqual(saved["status"], "completed")
        self.assertEqual(saved["terminal_robot_ms"], 0)
        self.assertEqual(saved["final_state"]["replay"]["t_ms"], 16)
        self.assertTrue(any(event.get("code") == "REPLAY_COMPLETED" and event["t_ms"] == 0 for event in saved["events"]))


class RunLogTests(unittest.IsolatedAsyncioTestCase):
    async def test_restart_marks_inflight_run_unknown_and_preserves_source(self):
        with tempfile.TemporaryDirectory(prefix="motionarm-run-log-") as directory:
            path = Path(directory)/"runs.sqlite3"
            writer = RunLog(path)
            row = {"run_id": "a"*32, "record_id": "source", "status": "running", "known": True,
                   "reason": None, "started_ms": 1, "finished_ms": None, "events": [], "final_state": None}
            await asyncio.wrap_future(writer.put(row))
            await writer.close()
            reopened = RunLog(path)
            result = await asyncio.wrap_future(reopened.get(row["run_id"]))
            self.assertEqual(result["status"], "interrupted")
            self.assertFalse(result["known"])
            self.assertEqual(result["record_id"], "source")
            self.assertEqual(result["reason"], "BACKEND_RESTART_OUTCOME_UNKNOWN")
            await reopened.close()
