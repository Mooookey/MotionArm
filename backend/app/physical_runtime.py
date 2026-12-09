"""Explicit whole-package transfer and robot-authoritative physical run logs."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import json
import sqlite3
import time
from threading import BoundedSemaphore
from uuid import uuid4

from .physical_replay import compile_record, canonical, crc16, f32

ACTIVE = ("uploading", "aligning", "running", "releasing")
TERMINAL = ("completed", "aborted", "fault")


class RunLog:
    """One SQLite connection owned by one IO worker; never commit on ASGI loop."""
    def __init__(self, path):
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="physical-run-log")
        self.path = str(path)
        self.ready = None
        self.slots = BoundedSemaphore(32)
        self.stats = {"transaction_max_ms": 0.}

    def ensure(self):
        if self.ready is None: self.ready = self.pool.submit(self._initialize)
        return self.ready

    def _initialize(self):
        self.db = sqlite3.connect(self.path)
        self.db.execute("CREATE TABLE IF NOT EXISTS physical_replay_runs (run_id TEXT PRIMARY KEY, payload TEXT NOT NULL)")
        for rid, raw in self.db.execute("SELECT run_id,payload FROM physical_replay_runs").fetchall():
            row = json.loads(raw)
            if row["status"] not in TERMINAL and row["status"] != "interrupted":
                row.update(status="interrupted", reason="BACKEND_RESTART_OUTCOME_UNKNOWN", known=False,
                           finished_ms=int(time.time()*1000))
                self.db.execute("UPDATE physical_replay_runs SET payload=? WHERE run_id=?", (canonical(row).decode(), rid))
        self.db.commit()

    def put(self, value):
        self.ensure()
        if not self.slots.acquire(False): raise ValueError("执行日志队列已满")
        result = self.pool.submit(self._put, deepcopy(value))
        result.add_done_callback(lambda _: self.slots.release())
        return result

    def _put(self, row):
        self.ready.result()
        started = time.monotonic()
        with self.db:
            self.db.execute("INSERT INTO physical_replay_runs VALUES (?,?) ON CONFLICT(run_id) DO UPDATE SET payload=excluded.payload",
                            (row["run_id"], canonical(row).decode()))
        self.stats["transaction_max_ms"] = max(self.stats["transaction_max_ms"], (time.monotonic()-started)*1000)
        return row

    def source(self, rid):
        self.ensure()
        return self.pool.submit(self._source, rid)

    def _source(self, rid):
        cursor = self.db.execute("SELECT * FROM recordings WHERE id=?", (rid,))
        row = cursor.fetchone()
        if row is None: return None
        record = dict(zip((c[0] for c in cursor.description), row))
        record["metadata"] = json.loads(record["metadata"]) if record.get("metadata") else None
        for key, table, index in (("frames", "samples", "sample_index"), ("events", "events", "event_index")):
            record[key] = [json.loads(r[0]) for r in self.db.execute(f"SELECT payload FROM {table} WHERE recording_id=? ORDER BY {index}", (rid,))]
        mode = (record.get("metadata") or {}).get("executor")
        record["angles_are"] = ("virtual_joint_targets_estimated_preview" if mode == "virtual" else "software_output_targets_pwm_locked" if mode == "robot_no_power"
                                else "committed_software_targets_no_position_feedback" if mode == "robot_powered" else "applied_servo_targets_not_encoder_readings")
        return record

    def get(self, rid=None):
        self.ensure()
        return self.pool.submit(self._get, rid)

    def _get(self, rid):
        self.ready.result()
        if rid:
            item = self.db.execute("SELECT payload FROM physical_replay_runs WHERE run_id=?", (rid,)).fetchone()
            return json.loads(item[0]) if item else None
        rows = [json.loads(x[0]) for x in self.db.execute("SELECT payload FROM physical_replay_runs")]
        return sorted(rows, key=lambda x: x["started_ms"], reverse=True)

    async def close(self):
        if self.ready: await asyncio.wrap_future(self.pool.submit(lambda: self.db.close()))
        await asyncio.to_thread(self.pool.shutdown, True)


class PhysicalReplays:
    def __init__(self, runtime, database):
        self.rt = runtime
        self.logs = RunLog(database)
        self.plans = {}
        self.uploading = False
        self.starting = False
        self.generation = 0
        self.run = None
        self.persisted_completed = set()
        self.last_phase = None
        self.last_log_elapsed = -1000
        self.revision = 0
        self.persisted_revision = {}
        self.final_frozen = False
        self.log_fault = False
        self.completion_snapshot = False
        self.completion_wait_at = None
        self.run_event_ids = set()
        self.stats = {"log_roundtrip_max_ms": 0., "log_pending": 0, "log_errors": 0}

    def invalidate(self, reason):
        self.generation += 1
        for plan in self.plans.values(): plan["uploaded"] = False
        if self.run and self.run["status"] not in (*TERMINAL, "interrupted"):
            self.run.update(status="interrupted", reason=reason, known=False, finished_ms=int(time.time()*1000))
            self.revision += 1
            self.save()

    def raw(self):
        parts = self.rt.robot_parts
        fresh = bool(self.rt.powered and parts and self.rt.robot_received is not None
                     and self.rt.robot_status == "connected" and self.rt.clock()-self.rt.robot_received < .5)
        return (parts.get("replay", {}) if parts else {}), fresh

    def blockers(self, require_hold=True):
        r, fresh = self.raw()
        parts = self.rt.robot_parts or {}
        c, o, h = (parts.get(k, {}) for k in ("control", "output", "health"))
        result = []
        if self.log_fault: result.append("执行日志持久化异常，不能开始新的实体回放")
        if self.uploading or self.starting: result.append("实体上传或开始请求正在确认")
        if not self.rt.powered or not fresh or not self.rt.robot_link: result.append("需要当前USBv4实体执行端完整新鲜遥测")
        if self.rt.records.active or self.rt.replay["active"] or c.get("enabled") or c.get("armed"): result.append("请先停止实时控制、录制和虚拟回放")
        if c.get("owner") not in (None, "NONE"): result.append("实体控制权尚未释放")
        if r.get("phase") in ("aligning", "running", "releasing"): result.append("已有实体执行正在进行")
        if c.get("fault") or not h.get("pca_readable"): result.append("执行端存在故障或PCA未知")
        if (not self.rt.manager_token or self.rt.manager_at is None or self.rt.clock()-self.rt.manager_at >= .75
                or not o.get("prepared") or not h.get("manager_active")): result.append("需要明确准备当前管理会话")
        imu = parts.get("imu", {})
        if not self.rt.robot_input_valid() or imu.get("a") or imu.get("b"): result.append("需要有效无线输入且A/B释放")
        if require_hold and (o.get("stage") != "holding" or not o.get("pwm_enabled") or not o.get("committed")):
            result.append("需要现场明确使能后的PWM保持，回放不会自动使能")
        if require_hold and parts.get("targets", {}).get("output_target", {}).get("gripper_open_ratio") != 1:
            result.append("等待软件开爪目标")
        return result

    def snapshot(self):
        raw, fresh = self.raw()
        phase = raw.get("phase", "idle") if fresh else "idle"
        if self.uploading and fresh: phase = "uploading"
        if phase == "completed" and raw.get("run_id") not in self.persisted_completed:
            phase = "releasing"
            if self.run and self.run.get("reason") == "COMPLETION_EVENT_MISSING": phase = "fault"
        plan = next((p for p in self.plans.values() if p["trajectory_id"] == raw.get("trajectory_id")), None)
        blockers = self.blockers()
        duration, elapsed = raw.get("duration_ms", 0), raw.get("elapsed_ms", 0)
        return {"phase": phase, "active": bool(fresh and phase in ACTIVE), "known": fresh and not (self.run and self.run.get("reason") == "COMPLETION_EVENT_MISSING"),
                "record_id": plan["record_id"] if plan else (self.run or {}).get("record_id"),
                "trajectory_id": raw.get("trajectory_id"), "run_id": raw.get("run_id"),
                "elapsed_ms": elapsed, "duration_ms": duration,
                "source_duration_ms": plan["source_duration_ms"] if plan else (self.run or {}).get("source_duration_ms", 0),
                "progress": min(1., elapsed/duration) if duration else 0.,
                "reason": ((self.run or {}).get("reason") if (self.run or {}).get("reason") == "COMPLETION_EVENT_MISSING"
                           else "RUN_LOG_NOT_PERSISTED" if self.log_fault and raw.get("phase") == "completed"
                           else raw.get("reason")) if fresh else "EXECUTOR_OFFLINE_OR_STALE",
                "can_preflight": bool(self.rt.powered and not self.rt.records.active and not self.rt.replay["active"]
                                      and not self.uploading and not self.starting
                                      and not (self.rt.robot_parts or {}).get("control", {}).get("enabled") and phase not in ACTIVE),
                "can_upload": not self.uploading and not self.blockers(False),
                "can_start": not self.uploading and not blockers and raw.get("phase") == "ready",
                "blockers": blockers, **{k: raw.get(k, 0) for k in ("bytes", "total", "next_chunk", "hb_ms", "stop_ms", "calc_ms", "commit_ms")}}

    async def preflight(self, record_id):
        state = self.snapshot()
        if not state["can_preflight"]:
            return {"ok": False, "violations": ["先选择实体执行端，并停止其他控制、录制和回放"]}
        if not isinstance(record_id, str) or not 1 <= len(record_id) <= 128: raise ValueError("无效源记录标识")
        record = await asyncio.wrap_future(self.logs.source(record_id))
        if record is None: raise ValueError("源记录不存在")
        parts = self.rt.robot_parts or {}
        output = parts.get("output", {})
        _, fresh = self.raw()
        start = (parts.get("targets", {}).get("output_target") if fresh and output.get("stage") == "holding" and output.get("committed") else None)
        start = [start[k] for k in ("base_yaw_deg", "shoulder_down_deg", "elbow_down_deg")] if start else self.rt.trial_config["startup_deg"][:]
        try:
            compiled = await asyncio.to_thread(compile_record, record, self.rt.trial_config, self.rt.trial_hash, start)
        except (ValueError, KeyError, TypeError, OverflowError) as exc:
            return {"ok": False, "violations": [str(exc)]}
        if not self.snapshot()["can_preflight"]:
            return {"ok": False, "violations": ["编译期间执行端状态变化，请重新预检"]}
        token, trajectory = uuid4().hex, uuid4().hex
        now = self.rt.clock()
        self.plans = {k: p for k, p in self.plans.items() if p["expires"] > now}
        if len(self.plans) >= 8: self.plans.pop(next(iter(self.plans)))
        plan = {**compiled, "record_id": record_id, "trajectory_id": trajectory, "preflight_id": token,
                "source_robot_boot": record["metadata"]["robot_boot"], "source_wearable_boot": record["metadata"]["wearable_boot"],
                "profile_hash": self.rt.trial_hash, "expires": now+120, "uploaded": False,
                "start": [f32(v) for v in start], "results": {}}
        if not output.get("committed"):
            plan["changes"].append("输出锁定时仅以startup规划起点，不表示实体已对齐或接纳")
        self.plans[token] = plan
        return {"ok": True, "violations": [], **{k: v for k, v in plan.items() if k not in ("payload", "knots", "start", "results", "uploaded", "expires")}}

    def plan(self, body):
        self.rt.powered_binding(body)
        plan = self.plans.get(body.get("preflight_id"))
        if not plan or plan["expires"] <= self.rt.clock(): raise ValueError("实体预检已失效")
        if plan["profile_hash"] != self.rt.trial_hash: raise ValueError("配置变化，请重新预检")
        request = body.get("request_id")
        if not isinstance(request, str) or not 1 <= len(request) <= 64: raise ValueError("request_id应为1–64字符")
        return plan

    def context(self):
        hello = self.rt.robot_hello or {}
        return (self.generation, self.rt.manager_generation, hello.get("boot_id"), hello.get("session_id"),
                self.rt.manager_token, self.rt.trial_hash, self.rt.robot_link)

    def check_context(self, frozen):
        if frozen != self.context(): raise ValueError("执行授权已撤销，迟到请求或ACK无效")

    def cached(self, plan, operation, body, frozen):
        cached = plan["results"].get((operation, body["request_id"]))
        semantic = canonical({k: body.get(k) for k in ("preflight_id", "boot_id", "profile_hash")})
        if cached:
            previous_context, previous_semantic, result = cached
            if previous_context != frozen or previous_semantic != semantic:
                raise ValueError("旧request_id属于已撤销的授权，不能迁移到新会话或设备")
            return deepcopy(result)
        return None

    def remember(self, plan, operation, body, frozen, result):
        semantic = canonical({k: body.get(k) for k in ("preflight_id", "boot_id", "profile_hash")})
        plan["results"][(operation, body["request_id"])] = (frozen, semantic, deepcopy(result))

    async def rpc(self, kind, plan, request_id, frozen, **extra):
        self.check_context(frozen)
        answer = await frozen[6].request(kind, boot_id=frozen[2], profile_hash=frozen[5],
                                        _session_id=frozen[3], _boot_id=frozen[2],
                                        request_id=request_id, trajectory_id=plan["trajectory_id"], **extra)
        self.check_context(frozen)
        if answer.get("type") != "ack": raise ValueError(answer.get("error") or "执行端拒绝回放管理操作")
        return answer

    async def fail(self, reason, frozen=None):
        if frozen is not None and frozen != self.context(): raise ValueError(reason)
        self.rt.clear_manager()
        with __import__("contextlib").suppress(ValueError, TimeoutError):
            if self.rt.robot_link: await self.rt.robot_link.request("stop")
        raise ValueError(reason)

    async def upload(self, body):
        plan = self.plan(body)
        frozen = self.context()
        request = body["request_id"]
        previous = self.cached(plan, "upload", body, frozen)
        if previous: return previous
        blockers = self.blockers(False)
        if blockers or self.uploading: raise ValueError("；".join(blockers or ["已有上传"]))
        self.uploading = True
        plan["expires"] = self.rt.clock()+165
        try:
            async with asyncio.timeout(45):
                from hashlib import sha256
                await self.rpc("replay_begin", plan, sha256((request+":begin").encode()).hexdigest()[:32], frozen, bytes=len(plan["payload"]), sha256=plan["payload_sha256"])
                next_chunk_at = asyncio.get_running_loop().time()
                for index, offset in enumerate(range(0, len(plan["payload"]), 96)):
                    await asyncio.sleep(max(0., next_chunk_at-asyncio.get_running_loop().time()))
                    self.check_context(frozen)
                    next_chunk_at = asyncio.get_running_loop().time()+.04
                    data = plan["payload"][offset:offset+96]
                    answer = await frozen[6].request("replay_chunk", _session_id=frozen[3], _boot_id=frozen[2], trajectory_id=plan["trajectory_id"], index=index,
                                                      data=data.hex(), crc16=crc16(data))
                    self.check_context(frozen)
                    if (answer.get("type") != "chunk_ack" or answer.get("ok") is not True or answer.get("trajectory_id") != plan["trajectory_id"]
                            or answer.get("index") != index or answer.get("next_index") != index+1):
                        raise ValueError("上传分块未确认")
                await self.rpc("replay_commit", plan, sha256((request+":commit").encode()).hexdigest()[:32], frozen)
                plan.update(uploaded=True, upload_generation=self.rt.manager_generation, upload_boot=self.rt.robot_hello["boot_id"], expires=self.rt.clock()+120)
                result = {"ok": True, "accepted": True, "trajectory_id": plan["trajectory_id"], "preflight_id": plan["preflight_id"]}
                self.remember(plan, "upload", body, frozen, result)
                return result
        except (ValueError, TimeoutError, OSError, asyncio.CancelledError) as exc:
            await self.fail("上传结果未知或已停止；需重新准备和预检："+str(exc), frozen)
        finally:
            self.uploading = False

    async def start(self, body):
        plan = self.plan(body)
        frozen = self.context()
        request = body["request_id"]
        previous = self.cached(plan, "start", body, frozen)
        if previous: return previous
        blockers = self.blockers()
        raw, _ = self.raw()
        if (blockers or not plan["uploaded"] or plan.get("upload_generation") != self.rt.manager_generation
                or plan.get("upload_boot") != self.rt.robot_hello["boot_id"] or raw.get("phase") != "ready"
                or raw.get("trajectory_id") != plan["trajectory_id"]): raise ValueError("；".join(blockers or ["等待当前会话驻留包ready遥测"]))
        q = self.rt.robot_parts["targets"]["output_target"]
        if any(abs(q[k]-v) > 1e-5 for k, v in zip(("base_yaw_deg", "shoulder_down_deg", "elbow_down_deg"), plan["start"])):
            raise ValueError("START_TARGET_CHANGED，请重新预检")
        run_id = uuid4().hex
        self.run = {k: deepcopy(plan[k]) for k in ("record_id", "trajectory_id", "profile_hash", "source_sha256", "payload_sha256", "source_duration_ms", "motion_duration_ms", "entry_duration_ms", "source_robot_boot", "source_wearable_boot")}
        self.run.update(run_id=run_id, status="starting", known=False, reason=None, started_ms=int(time.time()*1000), finished_ms=None,
                        compiler_version=1, replay_version=1, events=[], final_state=None)
        self.run.update(robot_boot=frozen[2], robot_mac=self.rt.robot_hello.get("mac"), manager_session=frozen[3],
                        wearable_boot=self.rt.robot_parts["imu"]["wearable_boot"], started_robot_ms=self.rt.robot_clock_raw,
                        pc_requested_ns=time.monotonic_ns())
        self.final_frozen = False; self.last_phase = None; self.last_log_elapsed = -1000
        self.completion_snapshot = False; self.completion_wait_at = None; self.run_event_ids = set()
        self.revision += 1
        self.starting = True
        try:
            await asyncio.wait_for(asyncio.wrap_future(self.logs.put(self.run)), 3.)  # durable intent before START.
            self.check_context(frozen)
            await self.rpc("replay_start", plan, request, frozen, run_id=run_id)
        except (ValueError, TimeoutError, OSError, asyncio.CancelledError) as exc:
            await self.fail("开始结果未知；等待执行端停机遥测："+str(exc), frozen)
        finally:
            self.starting = False
        result = {"ok": True, "accepted": True, "run_id": run_id, "trajectory_id": plan["trajectory_id"]}
        self.remember(plan, "start", body, frozen, result)
        return result

    def save(self, completed=False):
        if not self.run: return
        begin = time.monotonic()
        self.stats["log_pending"] += 1
        try:
            future = self.logs.put(self.run)
        except ValueError:
            self.stats["log_pending"] -= 1; self.stats["log_errors"] += 1
            self.log_fault = True
            self.rt.robot_link.disarm() if self.rt.robot_link else None
            return
        loop = asyncio.get_running_loop()
        rid = self.run["run_id"]
        revision = self.revision
        def done(f):
            def apply():
                self.stats["log_pending"] -= 1
                self.stats["log_roundtrip_max_ms"] = max(self.stats["log_roundtrip_max_ms"], (time.monotonic()-begin)*1000)
                if f.exception(): self.stats["log_errors"] += 1; self.log_fault = True
                else:
                    self.persisted_revision[rid] = max(self.persisted_revision.get(rid, 0), revision)
                    if self.run and self.run["run_id"] == rid and revision >= self.revision: self.log_fault = False
                    if completed: self.persisted_completed.add(rid)
            loop.call_soon_threadsafe(apply)
        future.add_done_callback(done)

    def receive(self, parts):
        r = parts.get("replay", {})
        if not self.run or r.get("run_id") != self.run["run_id"]: return
        if self.final_frozen:
            self.resolve_completion()
            self.retry_terminal()
            return
        if (parts["control"].get("owner") == "WEARABLE" or parts["control"].get("enabled")
                or parts["output"].get("diagnostic_active")
                or self.last_phase in ("aborted", "fault") and (parts["output"].get("prepared") or parts["output"].get("stage") == "disabled")):
            # The robot intentionally retains its last replay ID. A subsequent
            # control session is not evidence about that run's final target.
            self.final_frozen = True
            if self.run["status"] not in TERMINAL:
                self.run.update(status="interrupted", known=False, reason="NEW_CONTROL_BEFORE_TERMINAL_OBSERVED")
                self.revision += 1
            self.retry_terminal()
            return
        phase = r["phase"]
        released = (parts["targets"]["output_target"]["gripper_open_ratio"] == 1
                    and parts["targets"]["requested"]["gripper_open_ratio"] == 1
                    and parts["output"]["stage"] == "holding" and parts["output"]["committed"]
                    and parts["gripper"]["state"] == "OPEN_READY")
        if phase == "completed" and not released:
            self.invalidate("COMPLETION_NOT_CONFIRMED"); return
        changed = phase != self.last_phase
        if changed:
            self.run["events"] = (self.run["events"] + [{"phase": phase, "reason": r.get("reason"), "robot_ms": r["t_ms"],
                                                        "elapsed_ms": r["elapsed_ms"], "pc_received_ns": time.monotonic_ns()}])[-256:]
            self.last_phase = phase
        if phase in TERMINAL:
            self.run.update(status="releasing" if phase == "completed" else phase,
                            known=phase != "completed", reason="COMPLETION_EVENT_PENDING" if phase == "completed" else r.get("reason"))
            if changed or self.run.get("finished_ms") is None:
                self.run.update(terminal_observed_ms=int(time.time()*1000),
                                terminal_robot_ms=r["t_ms"] if r.get("stop_ms") is None else r["stop_ms"])
                if phase != "completed": self.run["finished_ms"] = self.run["terminal_observed_ms"]
        else:
            self.run.update(status=phase, known=True, reason=r.get("reason"))
        previous_open = (self.run.get("final_state") or {}).get("targets", {}).get("output_target", {}).get("gripper_open_ratio")
        self.run["final_state"] = {k: deepcopy(parts[k]) for k in ("targets", "output", "gripper", "replay", "control", "imu", "health")}
        self.run["final_state"].update(pc_reported_ns=time.monotonic_ns(), robot_device_ms=r["t_ms"], measured=None)
        if (changed or r["elapsed_ms"]-self.last_log_elapsed >= 1000
                or previous_open != parts["targets"]["output_target"]["gripper_open_ratio"]):
            self.revision += 1
            self.last_log_elapsed = r["elapsed_ms"]
            self.save()
        if phase in TERMINAL and released:
            self.final_frozen = True
            self.run["release_confirmed_robot_ms"] = r["t_ms"]
        if phase == "completed":
            self.completion_snapshot = True
            self.completion_wait_at = self.rt.clock()
            self.resolve_completion()
        self.retry_terminal()

    @staticmethod
    def signed_delta(a, b):
        return ((a-b+2**31) % 2**32)-2**31

    def resolve_completion(self):
        if not self.run or not self.completion_snapshot or self.run["status"] == "completed": return
        stop = self.run["terminal_robot_ms"]
        # v4 emits a dedicated completion event even if the gripper was already
        # open. An earlier cycle's OPEN_TARGET alone cannot complete this run.
        evidence = any(e.get("code") == "REPLAY_COMPLETED" and type(e.get("t_ms")) is int
                       and abs(self.signed_delta(e["t_ms"], stop)) <= 5 for e in self.run["events"])
        if evidence:
            self.run.update(status="completed", known=True, reason=None, finished_ms=self.run["terminal_observed_ms"],
                            confirmation_pc_ms=int(time.time()*1000))
            self.revision += 1
            self.save(True)
        elif self.completion_wait_at is not None and self.rt.clock()-self.completion_wait_at >= 2:
            if self.run.get("reason") != "COMPLETION_EVENT_MISSING":
                self.run.update(status="interrupted", known=False, reason="COMPLETION_EVENT_MISSING", finished_ms=int(time.time()*1000))
                self.revision += 1
                self.save()

    def retry_terminal(self):
        if (self.run and self.run["status"] in (*TERMINAL, "interrupted") and self.stats["log_pending"] == 0
                and self.revision > self.persisted_revision.get(self.run["run_id"], 0)):
            self.save(self.run["status"] == "completed")

    def event(self, item):
        if not self.run or item.get("boot_id") != self.run.get("robot_boot"): return
        stamp = item.get("t_ms")
        if type(stamp) is not int or (stamp-self.run["started_robot_ms"]) % 2**32 >= 2**31: return
        terminal = self.run.get("terminal_robot_ms")
        if terminal is not None and self.signed_delta(stamp, terminal) > 2000: return
        if self.final_frozen:
            upper = self.run.get("release_confirmed_robot_ms", terminal)
            if upper is None or self.signed_delta(stamp, upper) > 0 or item.get("code") not in ("REPLAY_COMPLETED", "GRIPPER_OPEN_TARGET"):
                return
        raw, _ = self.raw()
        if raw.get("run_id") != self.run["run_id"]: return
        if self.run["status"] in TERMINAL and item.get("code") not in ("GRIPPER_OPEN_TARGET", "REPLAY_COMPLETED"): return
        signature = (item.get("event_seq"), item.get("code"), stamp)
        if signature in self.run_event_ids: return
        self.run_event_ids.add(signature)
        self.run["events"] = (self.run["events"] + [{**deepcopy(item), "origin": "robot", "pc_reported_ns": time.monotonic_ns()}])[-256:]
        self.revision += 1
        self.save()
        self.resolve_completion()
