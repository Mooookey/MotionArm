import type { PhysicalPlan, PhysicalPreflight, PhysicalReplayState, PhysicalRun, Recording, Telemetry } from './types'

const object = (v: unknown): v is Record<string, unknown> => typeof v === 'object' && v !== null && !Array.isArray(v)
const finite = (v: unknown): v is number => typeof v === 'number' && Number.isFinite(v)
const uint = (v: unknown): v is number => finite(v) && Number.isInteger(v) && v >= 0 && v < 2 ** 32
const hex = (v: unknown, length: number): v is string => typeof v === 'string' && new RegExp(`^[0-9a-f]{${length}}$`).test(v)
const id = (v: unknown) => v === null || hex(v, 32)
const strings = (v: unknown): v is string[] => Array.isArray(v) && v.every((s) => typeof s === 'string')
export const physicalPhases = ['idle', 'uploading', 'ready', 'aligning', 'running', 'releasing', 'completed', 'aborted', 'fault'] as const
export const activePhysicalPhases = ['uploading', 'aligning', 'running', 'releasing']

export function validPhysicalReplay(value: unknown): value is PhysicalReplayState {
  if (!object(value)) return false
  return physicalPhases.includes(value.phase as PhysicalReplayState['phase']) &&
    ['active', 'known', 'can_preflight', 'can_upload', 'can_start'].every((k) => typeof value[k] === 'boolean') &&
    id(value.record_id) && id(value.trajectory_id) && id(value.run_id) &&
    finite(value.progress) && value.progress >= 0 && value.progress <= 1 && uint(value.elapsed_ms) && uint(value.duration_ms) &&
    uint(value.source_duration_ms) && (value.reason === null || typeof value.reason === 'string') && strings(value.blockers) &&
    (!value.active || activePhysicalPhases.includes(String(value.phase))) &&
    (!value.can_start || value.known === true && value.phase === 'ready' && value.active === false && hex(value.trajectory_id, 32)) &&
    (value.known === true || value.can_upload === false && value.can_start === false)
}

export function validPhysicalPreflight(value: unknown): value is PhysicalPreflight {
  if (!object(value) || typeof value.ok !== 'boolean' || !strings(value.violations)) return false
  if (!value.ok) return value.preflight_id == null
  return hex(value.preflight_id, 32) && hex(value.record_id, 32) && hex(value.trajectory_id, 32) &&
    typeof value.profile_hash === 'string' && /^sha256:[0-9a-f]{64}$/.test(value.profile_hash) && hex(value.source_sha256, 64) && hex(value.payload_sha256, 64) &&
    uint(value.knot_count) && value.knot_count >= 2 && value.knot_count <= 512 && uint(value.source_knots) && value.source_knots === value.knot_count - 1 &&
    uint(value.event_count) && value.event_count >= 1 && value.event_count <= 128 &&
    ['source_duration_ms', 'motion_duration_ms', 'entry_duration_ms', 'estimated_duration_ms'].every((k) => uint(value[k])) &&
    Number(value.entry_duration_ms) > 0 && Number(value.motion_duration_ms) >= Number(value.entry_duration_ms) &&
    Number(value.estimated_duration_ms) >= Number(value.motion_duration_ms) && strings(value.changes)
}

export function validPhysicalRun(value: unknown): value is PhysicalRun {
  return object(value) && hex(value.run_id, 32) && hex(value.record_id, 32) && hex(value.trajectory_id, 32) &&
    typeof value.profile_hash === 'string' && /^sha256:[0-9a-f]{64}$/.test(value.profile_hash) && hex(value.source_sha256, 64) && hex(value.payload_sha256, 64) &&
    typeof value.status === 'string' && (value.reason === null || typeof value.reason === 'string') &&
    finite(value.started_ms) && Number.isInteger(value.started_ms) && value.started_ms >= 0 && (value.finished_ms === null || finite(value.finished_ms) && Number.isInteger(value.finished_ms) && value.finished_ms >= 0) &&
    (value.events === undefined || Array.isArray(value.events) && value.events.every(object)) && (value.final_state === undefined || value.final_state === null || object(value.final_state))
}

export function physicalReplayBusy(state: Telemetry | null): boolean {
  const replay = state?.physical_replay
  return !!replay && (replay.active || ['uploading', 'ready', 'aligning', 'running', 'releasing'].includes(replay.phase))
}
export function showHistoryInMain(state: Telemetry | null, preview: boolean): boolean {
  return !!state?.replay.active || preview && state?.executor.kind === 'virtual'
}
export function physicalPhaseLabel(state: PhysicalReplayState | undefined): string {
  if (!state?.known) return '执行状态未确认'
  return ({ idle: '未执行', uploading: '整段上传中 · 尚未开始', ready: '轨迹已验证 · 等待明确开始', aligning: '限速衔接记录首目标', running: '实体端本地回放', releasing: '开爪与日志收尾 · 等待最终确认', completed: '软件完成 · 非实体到位反馈', aborted: '已中止 · 查看开爪请求及输出', fault: '执行故障 · 需人工检查' })[state.phase]
}
export function physicalRecordProblem(record: Recording | null, state: Telemetry | null, expectedProfile = state?.executor.profile_hash): string | null {
  if (!record) return '请先只读选择一条记录。'
  const m = record.metadata
  if (record.status !== 'completed') return '实体回放只接纳完整结束的记录；当前仍可查看和导出。'
  if (m?.executor !== 'robot_powered' || ![5, 6].includes(Number(m.schema_version))) return '该记录仅可虚拟查看，实体回放要求已知 schema5/6 有动力记录。'
  if (m.angle_convention !== 'base_yaw_shoulder_down_elbow_relative_down_gripper_open_ratio_v1') return '目标角度语义不明确，不能实体回放。'
  if (!state || state.executor.kind !== 'robot_powered' || !expectedProfile || m.profile_hash !== expectedProfile) return '源记录须匹配当前实体配置哈希；不会重算旧 IMU 或重新套用方向。'
  return null
}

type Manager = { manager_token: string } | null
type Transport = (path: string, payload: Record<string, unknown>, options?: { timeoutMs?: number }) => Promise<unknown>
export function sendSafetyStop(transport: Transport, state: Telemetry | null, pendingPhysicalRequest = false): Promise<unknown> {
  return transport(state?.executor.kind === 'robot_powered' && (physicalReplayBusy(state) || pendingPhysicalRequest) ? '/api/physical-replays/stop' : '/api/control/stop', {})
}
/** Preparation is local UI state. All execution facts remain in robot telemetry. */
export class PhysicalReplaySession {
  plan: PhysicalPlan | null = null
  busy = false
  pendingRunId: string | null = null
  startRequested = false
  selection: string | null = null
  generation = 0
  transport: Transport
  snapshot: () => Telemetry | null
  manager: () => Manager
  fresh: () => boolean
  profileHash: () => string | null
  constructor(transport: Transport, snapshot: () => Telemetry | null, manager: () => Manager, fresh: () => boolean, profileHash?: () => string | null) {
    this.transport = transport; this.snapshot = snapshot; this.manager = manager; this.fresh = fresh
    this.profileHash = profileHash ?? (() => this.snapshot()?.executor.profile_hash ?? null)
  }
  invalidate() { ++this.generation; this.plan = null; this.pendingRunId = null; this.startRequested = false }
  select(recordId: string | null) { if (recordId !== this.selection) { this.selection = recordId; this.invalidate() } }
  binding() {
    const s = this.snapshot(), manager = this.manager()
    if (!this.fresh() || !s || s.executor.kind !== 'robot_powered' || !s.executor.connected ||
        !s.executor.boot_id || !s.executor.profile_hash || !manager?.manager_token) throw new Error('需要当前已核对的实体身份、配置及页面管理会话。')
    return { boot_id: s.executor.boot_id, profile_hash: s.executor.profile_hash, manager_token: manager.manager_token }
  }
  canUpload(record: Recording | null): boolean {
    const s = this.snapshot()
    return !this.busy && !!this.plan && this.plan.record_id === record?.id && !physicalRecordProblem(record, s) &&
      this.plan.profile_hash === s?.executor.profile_hash && this.fresh() && !!this.manager()?.manager_token &&
      !!s?.physical_replay.can_upload && !s.control.enabled && !s.control.armed && !s.recording.active && !s.replay.active
  }
  canStart(record: Recording | null): boolean {
    const s = this.snapshot(), replay = s?.physical_replay
    return !this.busy && !this.startRequested && !!this.plan && this.plan.record_id === record?.id && !physicalRecordProblem(record, s) &&
      this.fresh() && !!this.manager()?.manager_token && !s?.control.enabled && !s?.control.armed && !s?.recording.active && !s?.replay.active &&
      !!replay?.known && replay.can_start && replay.phase === 'ready' && !replay.active &&
      replay.record_id === record?.id && replay.trajectory_id === this.plan.trajectory_id && this.plan.profile_hash === s?.executor.profile_hash
  }
  async preflight(record: Recording): Promise<PhysicalPlan | null> {
    if (this.busy) throw new Error('正在处理上一项明确请求。')
    const s = this.snapshot(), problem = physicalRecordProblem(record, s, this.profileHash())
    if (problem || !this.fresh() || !s?.physical_replay.can_preflight) throw new Error(problem ?? '请先明确停止其他控制、录制或回放，并检查实体准入条件。')
    this.select(record.id); this.invalidate()
    const epoch = this.generation; this.busy = true
    try {
      const result = await this.transport('/api/physical-replays/preflight', { record_id: record.id })
      if (epoch !== this.generation) return null
      if (!validPhysicalPreflight(result)) throw new Error('实体预检响应不兼容。')
      if (!result.ok) throw new Error(result.violations.join('；') || '实体预检未通过。')
      const plan = result as PhysicalPlan
      if (plan.record_id !== record.id || plan.profile_hash !== this.profileHash()) throw new Error('预检来源或配置身份已变化。')
      this.plan = plan; return plan
    } finally { this.busy = false }
  }
  async upload(record: Recording): Promise<boolean> {
    if (!this.canUpload(record) || !this.plan) throw new Error('当前记录尚未预检，或上传准入条件不满足。')
    const plan = this.plan, epoch = this.generation, binding = this.binding(); this.busy = true
    try {
      const result = await this.transport('/api/physical-replays/upload', { ...binding, preflight_id: plan.preflight_id }, { timeoutMs: 60000 })
      if (epoch !== this.generation) return false
      if (!object(result) || result.ok !== true || result.accepted !== true || result.trajectory_id !== plan.trajectory_id || result.preflight_id !== plan.preflight_id) throw new Error('上传响应未确认当前包；以 robot 遥测为准。')
      return true
    } finally { this.busy = false }
  }
  async start(record: Recording): Promise<string | null> {
    if (!this.canStart(record) || !this.plan) throw new Error('只允许明确开始当前已验证的驻留轨迹。')
    const plan = this.plan, epoch = this.generation, binding = this.binding(); this.busy = true; this.startRequested = true
    try {
      const result = await this.transport('/api/physical-replays/start', { ...binding, preflight_id: plan.preflight_id })
      if (epoch !== this.generation) return null
      if (!object(result) || result.ok !== true || result.accepted !== true || result.trajectory_id !== plan.trajectory_id || !hex(result.run_id, 32)) throw new Error('开始响应不明确；禁止重试猜测动作状态，请查看 robot 遥测或停止。')
      this.pendingRunId = result.run_id; return result.run_id
    } finally { this.busy = false }
  }
}

export async function inspectRecording<T>(recordId: string, read: (path: string) => Promise<T>): Promise<T> {
  if (!recordId || recordId.length > 128) throw new Error('记录身份无效。')
  return read('/api/recordings/' + encodeURIComponent(recordId))
}
