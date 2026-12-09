import assert from 'node:assert/strict'
import { test } from 'node:test'
import { validFrame } from '../src/telemetry.ts'
import { PhysicalReplaySession, inspectRecording, physicalPhaseLabel, physicalRecordProblem, sendSafetyStop, showHistoryInMain, validPhysicalPreflight, validPhysicalReplay, validPhysicalRun } from '../src/physicalReplay.ts'

const rid = '1'.repeat(32), tid = '2'.repeat(32), token = '3'.repeat(32), run = '4'.repeat(32), hash = 'sha256:' + 'a'.repeat(64)
const pose = { base_yaw_deg: 0, shoulder_down_deg: 45, elbow_down_deg: 45, gripper_open_ratio: 1 }
const replay = () => ({ phase: 'idle', active: false, known: true, record_id: null, trajectory_id: null, run_id: null, progress: 0, elapsed_ms: 0, duration_ms: 0, source_duration_ms: 0, reason: null, can_preflight: true, can_upload: true, can_start: false, blockers: [] })
const frame = () => ({
  schema_version: 6, source: 'wearable', config_id: hash, server_time_ms: 1000,
  input: { kind: 'esp_now', status: 'valid', boot_id: 1, wireless_fresh: true, attitude_representation: 'quaternion_sensor_to_world_v3' },
  executor: { kind: 'robot_powered', connected: true, identity: 'robot', boot_id: 'robot-boot', protocol_version: 4, profile_hash: hash, output_locked: false },
  output: { profile_hash: hash, stage: 'holding', pwm_ticks: [330, 211, 215, 232], last_write_ms: 100, write_errors: 0, pwm_enabled: true, committed: true, trial_limits_deg: [[-45, 45], [20, 60], [20, 60]], max_velocity_deg_s: 15, max_acceleration_deg_s2: 30, power_confirmed: true, prepared: true, diagnostic_active: false },
  imu: { valid: true, quaternion: [1, 0, 0, 0], gyro_dps: [0, 0, 0], accel_g: [0, 0, 1], roll_deg: null, pitch_deg: null },
  buttons: { a: false, b: false, ac: 1, bc: 2 }, health: { manager_active: true },
  control: { owner: 'NONE', enabled: false, armed: false, can_enable: false, observation_ready: false, gate_status: 'DISABLED', blockers: [], follow: { version: 'coordinated-angle-v4', joint_signs: [-1, -1], reference_quaternion: null, delta_rotation_vector_deg: null, deadzone_deg: 5 } },
  joint_state: { requested: { ...pose }, output_target: { ...pose }, measured: null },
  gripper: { state: 'OPEN_READY', requested_open_ratio: 1, output_open_ratio: 1, limit_ms: 5000, elapsed_ms: 0, remaining_ms: null, cycle_id: 0, auto_open_reason: null, reclose_blocked: false },
  recording: { active: false }, replay: { active: false, record_id: null, progress: 0 }, physical_replay: replay(), events: [],
})
const record = () => ({ id: rid, name: 'Current physical record', status: 'completed', source: 'wearable', metadata: { executor: 'robot_powered', schema_version: 5, profile_hash: hash, angle_convention: 'base_yaw_shoulder_down_elbow_relative_down_gripper_open_ratio_v1' }, frames: [{ t_ms: 0, output_target: { ...pose } }, { t_ms: 200, output_target: { ...pose, base_yaw_deg: 1 } }] })
const plan = () => ({ ok: true, violations: [], preflight_id: token, record_id: rid, trajectory_id: tid, profile_hash: hash, source_sha256: 'b'.repeat(64), payload_sha256: 'c'.repeat(64), knot_count: 3, source_knots: 2, event_count: 1, source_duration_ms: 200, entry_duration_ms: 1000, motion_duration_ms: 1200, estimated_duration_ms: 2200, changes: ['保留全部保存目标点，限速仅延长时间'] })
const manager = () => ({ manager_token: 'page-local-token' })
function ready(s) { Object.assign(s.physical_replay, { phase: 'ready', record_id: rid, trajectory_id: tid, can_start: true }) }

test('schema6 and powered USBv4 preserve independent physical execution facts', () => {
  const value = frame()
  assert.equal(validFrame(value), true)
  Object.assign(value.physical_replay, { phase: 'running', active: true, record_id: rid, trajectory_id: tid, run_id: run, can_start: false, elapsed_ms: 300, duration_ms: 1000, progress: .3 })
  value.control.owner = 'REPLAY'
  assert.equal(validFrame(value), true)
  assert.equal(value.replay.active, false)
  assert.equal(showHistoryInMain(value, true), false)
  assert.equal(value.joint_state.measured, null)
  for (const mutate of [
    (f) => { f.schema_version = 5 }, (f) => { f.executor.protocol_version = 3 },
    (f) => { f.replay.active = true }, (f) => { f.control.enabled = true },
    (f) => { f.control.armed = true }, (f) => { f.control.follow.reference_quaternion = [1, 0, 0, 0] },
    (f) => { f.control.owner = 'WEARABLE' }, (f) => { f.joint_state.measured = { ...pose } },
    (f) => { f.physical_replay.progress = Infinity }, (f) => { f.physical_replay.phase = 'guessed_completed' },
    (f) => { f.physical_replay.source_duration_ms = null },
  ]) { const copy = structuredClone(value); mutate(copy); assert.equal(validFrame(copy), false) }
})

test('stale replay completion never becomes a confirmed software result', () => {
  const value = replay()
  Object.assign(value, { phase: 'completed', known: false, can_upload: false, can_start: false })
  assert.equal(validPhysicalReplay(value), true)
  assert.match(physicalPhaseLabel(value), /未确认/)
  value.known = true
  assert.match(physicalPhaseLabel(value), /软件完成.*非实体到位/)
  value.phase = 'releasing'
  assert.match(physicalPhaseLabel(value), /开爪与日志收尾.*等待最终确认/)
  assert.doesNotMatch(physicalPhaseLabel(value), /软件完成/)
})

test('releasing accepts committed-open ownership release while awaiting final log without granting motion', () => {
  const value = frame()
  Object.assign(value.physical_replay, { phase: 'releasing', active: true, record_id: rid, trajectory_id: tid, run_id: run, can_upload: false, can_start: false, elapsed_ms: 1000, duration_ms: 1000, progress: 1 })
  assert.equal(value.control.owner, 'NONE')
  assert.equal(validFrame(value), true)
  assert.equal(value.physical_replay.phase, 'releasing')
  assert.equal(value.control.enabled, false)
  assert.equal(value.control.armed, false)
  assert.equal(value.control.follow.reference_quaternion, null)
  assert.equal(value.physical_replay.can_start, false)
  assert.doesNotMatch(physicalPhaseLabel(value.physical_replay), /软件完成/)
  for (const mutate of [
    (f) => { f.physical_replay.phase = 'aligning' }, (f) => { f.physical_replay.phase = 'running' },
    (f) => { f.control.owner = 'WEARABLE' }, (f) => { f.control.enabled = true },
    (f) => { f.control.armed = true }, (f) => { f.control.follow.reference_quaternion = [1, 0, 0, 0] },
    (f) => { f.joint_state.output_target.gripper_open_ratio = .999 },
    (f) => { f.gripper.output_open_ratio = .999 }, (f) => { f.gripper.requested_open_ratio = 0 },
    (f) => { f.joint_state.output_target = null }, (f) => { f.gripper = null },
    (f) => { f.output.stage = 'unknown'; f.output.pwm_enabled = null; f.joint_state.output_target = null; f.gripper.output_open_ratio = null },
    (f) => { f.output.pwm_enabled = false }, (f) => { f.executor.connected = false },
  ]) { const copy = structuredClone(value); mutate(copy); assert.equal(validFrame(copy), false) }
  value.control.owner = 'REPLAY'
  value.joint_state.output_target.gripper_open_ratio = .5
  value.gripper.output_open_ratio = .5
  assert.equal(validFrame(value), true) // Robot still owns the ongoing release.
})

test('selecting records and history scrubbing need no control transport or manager mutation', async () => {
  const original = record(), before = structuredClone(original), calls = []
  const s = frame(); s.control.owner = 'WEARABLE'; s.control.enabled = true
  const result = await inspectRecording(original.id, async (path) => { calls.push(path); return original })
  assert.equal(result, original)
  assert.deepEqual(calls, ['/api/recordings/' + rid])
  assert.deepEqual(original, before)
  assert.equal(s.control.enabled, true)
  assert.equal(showHistoryInMain(s, true), false)
  s.executor.kind = 'virtual'
  assert.equal(showHistoryInMain(s, true), true)
  assert.equal(showHistoryInMain(s, false), false)
})

test('old, interrupted and mismatched records stay viewable but cannot enter physical replay', () => {
  const s = frame()
  for (const mutate of [
    (r) => { r.status = 'interrupted' }, (r) => { r.metadata.schema_version = 3 },
    (r) => { r.metadata.executor = 'virtual' }, (r) => { r.metadata.profile_hash = 'old-hash' },
    (r) => { delete r.metadata.angle_convention },
  ]) { const value = record(); mutate(value); assert.equal(typeof physicalRecordProblem(value, s), 'string') }
  assert.equal(physicalRecordProblem(record(), s), null)
  const modern = record(); modern.metadata.schema_version = 6
  assert.equal(physicalRecordProblem(modern, s), null)
})

test('preflight validates provenance, preserved point counts and finite derived timing', () => {
  assert.equal(validPhysicalPreflight(plan()), true)
  assert.equal(validPhysicalPreflight({ ok: false, violations: ['缺失保护事件'] }), true)
  for (const mutate of [
    (p) => { p.knot_count = 513 }, (p) => { p.source_knots = 1 },
    (p) => { p.payload_sha256 = 'ACK' }, (p) => { p.profile_hash = 'unbound' },
    (p) => { p.motion_duration_ms = NaN }, (p) => { p.entry_duration_ms = 0 },
    (p) => { p.estimated_duration_ms = 500 }, (p) => { p.changes = [1] },
  ]) { const value = plan(); mutate(value); assert.equal(validPhysicalPreflight(value), false) }
})

test('preflight and upload never initialize, enable or start; start waits for ready telemetry', async () => {
  const s = frame(), calls = [], original = record()
  const transport = async (path, body, options) => {
    calls.push({ path, body, options })
    if (path.endsWith('/preflight')) return plan()
    if (path.endsWith('/upload')) return { ok: true, accepted: true, trajectory_id: tid, preflight_id: token }
    if (path.endsWith('/start')) return { ok: true, accepted: true, trajectory_id: tid, run_id: run }
    throw Error('Unexpected command')
  }
  const session = new PhysicalReplaySession(transport, () => s, manager, () => true)
  await session.preflight(original)
  assert.deepEqual(calls.map((x) => x.path), ['/api/physical-replays/preflight'])
  assert.equal(session.canStart(original), false)
  await session.upload(original)
  assert.deepEqual(calls.map((x) => x.path), ['/api/physical-replays/preflight', '/api/physical-replays/upload'])
  assert.equal(calls[1].options.timeoutMs, 60000)
  assert.equal(session.canStart(original), false) // An upload ACK is not resident-ready telemetry.
  ready(s)
  assert.equal(validFrame(s), true)
  assert.equal(session.canStart(original), true)
  assert.equal(await session.start(original), run)
  assert.equal(calls[2].body.boot_id, s.executor.boot_id)
  assert.equal(calls[2].body.profile_hash, hash)
  assert.equal(calls[2].body.manager_token, 'page-local-token')
  assert.equal(calls[2].body.preflight_id, token)
  assert.equal(s.physical_replay.phase, 'ready') // ACK cannot manufacture running/completed.
  assert.equal(s.control.enabled, false)
  await assert.rejects(() => session.start(original)) // At most one start attempt per explicit preparation.
  assert.equal(calls.length, 3)
})

test('STOP bypasses busy upload and late ACK cannot restore preparation', async () => {
  const s = frame(), calls = []; let resolveUpload
  const transport = async (path) => {
    calls.push(path)
    if (path.endsWith('/preflight')) return plan()
    if (path.endsWith('/upload')) return new Promise((resolve) => { resolveUpload = resolve })
    if (path.endsWith('/stop')) return { ok: true }
    throw Error('Unexpected command')
  }
  const session = new PhysicalReplaySession(transport, () => s, manager, () => true)
  await session.preflight(record())
  const pending = session.upload(record())
  assert.equal(session.busy, true)
  session.invalidate()
  await sendSafetyStop(transport, s, true)
  assert.equal(calls.at(-1), '/api/physical-replays/stop')
  resolveUpload({ ok: true, accepted: true, trajectory_id: tid, preflight_id: token })
  assert.equal(await pending, false)
  ready(s)
  assert.equal(session.plan, null)
  assert.equal(session.canStart(record()), false)
  assert.equal(session.pendingRunId, null)
})

test('identity loss, page lease loss and changed selection cannot silently reuse plans', async () => {
  const s = frame(); let tokenValue = manager(), isFresh = true
  const session = new PhysicalReplaySession(async () => plan(), () => s, () => tokenValue, () => isFresh)
  await session.preflight(record()); ready(s)
  assert.equal(session.canStart(record()), true)
  tokenValue = null
  assert.equal(session.canStart(record()), false)
  tokenValue = manager(); isFresh = false
  assert.equal(session.canStart(record()), false)
  isFresh = true; s.executor.profile_hash = 'sha256:' + 'd'.repeat(64)
  assert.equal(session.canStart(record()), false)
  session.select('5'.repeat(32))
  assert.equal(session.plan, null)
})

test('start timeout remains unconfirmed and cannot be retried as another motion', async () => {
  const s = frame(), calls = []
  const session = new PhysicalReplaySession(async (path) => {
    calls.push(path)
    if (path.endsWith('/preflight')) return plan()
    throw Error('HTTP timeout; outcome unknown')
  }, () => s, manager, () => true)
  await session.preflight(record()); ready(s)
  await assert.rejects(() => session.start(record()), /unknown/)
  assert.equal(session.canStart(record()), false)
  assert.equal(s.physical_replay.phase, 'ready')
  assert.equal(calls.filter((x) => x.endsWith('/start')).length, 1)
})

test('run log validator preserves unknown intent and final state absence', () => {
  const log = { run_id: run, record_id: rid, trajectory_id: tid, profile_hash: hash, source_sha256: 'b'.repeat(64), payload_sha256: 'c'.repeat(64), status: 'starting', reason: null, started_ms: 1795687992176, finished_ms: null }
  assert.equal(validPhysicalRun(log), true)
  assert.equal(validPhysicalRun({ ...log, events: [], final_state: null, status: 'interrupted', reason: 'LINK_LOST' }), true)
  assert.equal(validPhysicalRun({ ...log, started_ms: Infinity }), false)
  assert.equal(validPhysicalRun({ ...log, run_id: 'invalid' }), false)
})
