<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { useRoute, useRouter } from 'vue-router'
import { request } from './api'
import { isPose, useDevice } from './device'
import ArmScene from './ArmScene.vue'
import VisionControl from './VisionControl.vue'
import VisionCamera from './VisionCamera.vue'
import TelemetryChart from './TelemetryChart.vue'
import PhysicalReplayPanel from './PhysicalReplayPanel.vue'
import { inspectRecording, physicalPhaseLabel, physicalReplayBusy, sendSafetyStop, showHistoryInMain } from './physicalReplay'
import { fallbackGeometry, poseAt, referencePose } from './geometry'
import { nextAccelerationWarning } from './displayStability'
import { buttonTelemetryFresh, coordinatedFollowLabel } from './controlPresentation'
import { canViewHistory, directObservationRequest, mappingSignsLabel, modelMapping, outputStageLabel, poweredBinding, recordedLimits, recordedMapping, rightTiltLabel } from './powered'
import { diagnosticOffsets } from './telemetry'
import type { Geometry, Point, Preflight, Recording, RecordingDetail, SimulationConfig } from './types'

const device = useDevice(), route = useRoute(), router = useRouter()
const settings = computed(() => route.path === '/settings')
const library = computed(() => route.path === '/recordings')
const state = computed(() => device.snapshot)
const executorKind = ref<'virtual' | 'robot_no_power' | 'robot_powered'>('virtual')
const robot = computed(() => state.value?.executor.kind === 'robot_no_power' || state.value?.executor.kind === 'robot_powered')
const powered = computed(() => state.value?.executor.kind === 'robot_powered')
const replayReserved = computed(() => physicalReplayBusy(state.value))
const localReplay = computed(() => powered.value && state.value?.control.owner === 'REPLAY')
const liveMapping = computed(() => modelMapping(device.model, powered.value))
const output = computed(() => state.value?.output ?? state.value?.executor.output)
const outputLabel = computed(() => powered.value && (!device.fresh || !state.value?.executor.connected) ? '输出状态未确认 · 等待新鲜执行端遥测' : outputStageLabel(output.value?.stage))
const supportsReady = ref(false), alignedReady = ref(false), powerReady = ref(false), releaseSupported = ref(false)
const testAxis = ref('base'), testDelta = ref(0), acceptedAxis = ref('base'), acceptanceNote = ref('')
const testOffsets = computed(() => diagnosticOffsets(device.model, testAxis.value))
const acceptancePassed = ref(true)
const pwmActive = computed(() => output.value?.pwm_enabled === true)
const canReleaseOutput = computed(() => powered.value && device.fresh && !!state.value?.executor.connected && ['holding', 'unknown'].includes(output.value?.stage ?? ''))
const poweredBound = () => poweredBinding(state.value, device.managementPayload())
const visionManagementPayload = () => {
  const manager = device.managementPayload()
  return manager && powered.value ? { ...poweredBound(), ...manager } : manager
}
const canPrepare = computed(() => powered.value && device.fresh && !!state.value?.executor.connected && !state.value?.physical_replay.active && !state.value?.control.enabled && !state.value?.recording.active && !state.value?.replay.active && output.value?.stage !== 'unknown')
const canEnableOutput = computed(() => canPrepare.value && output.value?.prepared && !pwmActive.value && supportsReady.value && alignedReady.value && powerReady.value)
const canTest = computed(() => canPrepare.value && !replayReserved.value && output.value?.prepared && pwmActive.value && !output.value.diagnostic_active)
const canObserve = computed(() => powered.value && device.fresh && !replayReserved.value && !!state.value?.executor.connected && output.value?.prepared && pwmActive.value && !output.value.diagnostic_active)
const acceptanceLabels: Record<string, string> = { base: '底座', shoulder: '大臂', elbow: '小臂', coordinated: '整臂协同', gripper: '夹爪', stop_protection: '停止与断链保护' }
const executorLabel = computed(() => state.value?.executor.label ?? '虚拟执行端')
const hasTargets = computed(() => history.value || !!state.value?.joint_state.output_target)
const displayRequested = computed(() => history.value ? requested.value : state.value?.joint_state.requested)
const displayOutput = computed(() => history.value ? pose.value : state.value?.joint_state.output_target)
const gripper = computed(() => state.value?.gripper)
const gripperReasons: Record<string, string> = { B_RELEASE: 'B 已松开', GRIPPER_TIMEOUT: '达到闭合期限', TIME_LIMIT: '达到闭合期限', TIMEOUT: '达到闭合期限', CONTROL_DISABLED: '控制已禁用', INITIALIZE: '重新初始化', RESET: '软件复位', STOP: '软件停止', INPUT_INVALID: '输入无效', INPUT_STALE: '输入过期', LINK_LOST: '无线断线', MANAGER_TIMEOUT: '管理会话超时', OWNER_CHANGED: '控制权变化', RESTART: '设备重启' }
const ports = ref<Array<{ device: string; description: string }>>([])
const port = ref(''), actionBusy = ref(false), physicalBusy = ref(false), error = ref(''), message = ref('')
const busy = computed(() => actionBusy.value || physicalBusy.value)
const physicalEpoch = ref(0)
let managementEpoch = 0
const ghost = ref(false), axes = ref(false), dimensions = ref(false)
const chartType = ref<'imu' | 'joints'>('imu'), paused = ref(false), frozen = ref<Point[]>([])
const recordings = ref<Recording[]>([]), detail = ref<RecordingDetail | null>(null)
const recordName = ref(''), preview = ref(false), cursor = ref(0), preflight = ref<Preflight | null>(null)
const lastRecordingId = ref<string | null>(null)
const defaultConfig: SimulationConfig = { deadzone_deg: 5, limits_deg: [[-45, 45], [0, 60], [0, 60]], max_velocity_deg_s: [20, 15, 15], max_acceleration_deg_s2: [60, 60, 60] }
const form = ref<SimulationConfig>(structuredClone(defaultConfig))
const axisLabels = ['底座', '大臂', '小臂']
const axisKeys = ['base_yaw_deg', 'shoulder_down_deg', 'elbow_down_deg'] as const
const statusLabels: Record<string, string> = { disconnected: '未连接', connecting: '连接中', calibrating: '静置校准中', valid: '数据有效', stale: '数据已过期', invalid: '数据无效', incompatible: '固件协议不兼容' }
const reasonLabels: Record<string, string> = {
  DATA_STALE: 'IMU 数据已过期，实时目标已保持',
  INPUT_DISCONNECTED: '请连接真实腕端 IMU',
  IMU_INVALID: 'IMU 姿态无效，请静置并松开两个按钮',
  OPERATOR_STOP: '软件已停止，请重新启用虚拟控制',
  ANGLE_AMBIGUOUS: '大角度姿态有歧义，回到启用参考附近恢复',
}
const inputStatus = computed(() => !device.fresh ? 'offline' : state.value?.input.status ?? 'disconnected')
const inputLabel = computed(() => inputStatus.value === 'offline' ? '服务未连接' : statusLabels[inputStatus.value] ?? inputStatus.value)
const buttonsFresh = computed(() => buttonTelemetryFresh(device.fresh, state.value?.input.kind ?? '',
  inputStatus.value, state.value?.input.age_ms, state.value?.input.wireless_fresh))
const relativeMapping = computed(() => state.value?.control.mapping === 'COORDINATED_RELATIVE_ANGLE')
const runLabel = computed(() => !device.fresh ? '等待有效遥测' : replayReserved.value ? physicalPhaseLabel(state.value?.physical_replay) : coordinatedFollowLabel(!!state.value?.control.enabled, !!state.value?.control.armed))
const history = computed(() => showHistoryInMain(state.value, preview.value))
const historyMapping = computed(() => recordedMapping(detail.value?.metadata))
const displayHistoryMetadata = computed(() => preview.value || state.value?.replay.active && state.value.replay.record_id === detail.value?.id ? detail.value?.metadata : undefined)
const activeMapping = computed(() => history.value ? recordedMapping(displayHistoryMetadata.value) : liveMapping.value)
const historicalFrames = computed(() => ['virtual', 'robot_no_power', 'robot_powered'].includes(String(detail.value?.metadata?.executor)) &&
  detail.value?.metadata?.angle_convention === 'base_yaw_shoulder_down_elbow_relative_down_gripper_open_ratio_v1'
  ? detail.value.frames.filter((f) => isPose(f.output_target) && isPose(f.requested)) : [])
const previewResult = computed(() => poseAt(historicalFrames.value, cursor.value))
const pose = computed(() => history.value && preview.value && previewResult.value.pose ? previewResult.value.pose : state.value?.joint_state.output_target ?? referencePose)
const requested = computed(() => history.value && preview.value ? previewResult.value.frame?.requested ?? pose.value : state.value?.joint_state.requested ?? referencePose)
const previewGeometry = computed<Geometry>(() => {
  const recorded = detail.value?.metadata?.geometry as Geometry | undefined
  return recorded && Object.keys(fallbackGeometry).every((key) => typeof recorded[key as keyof Geometry] === 'number' && recorded[key as keyof Geometry] > 0) ? recorded : fallbackGeometry
})
const geometry = computed<Geometry>(() => {
  const recorded = detail.value?.metadata?.geometry as Geometry | undefined
  if (history.value && preview.value && recorded && Object.keys(fallbackGeometry).every((key) => typeof recorded[key as keyof Geometry] === 'number' && recorded[key as keyof Geometry] > 0)) return recorded
  if (state.value?.replay.active && state.value.replay.geometry) return state.value.replay.geometry
  return device.model?.geometry ?? fallbackGeometry
})
const activeLimits = computed(() => (history.value && recordedLimits(displayHistoryMetadata.value)) || (powered.value && output.value?.trial_limits_deg ? output.value.trial_limits_deg : device.model?.config.limits_deg ?? defaultConfig.limits_deg))
const chartPoints = computed<Point[]>(() => history.value && preview.value ? historicalFrames.value.flatMap((f, index, all) => {
  const point: Point = { time: f.t_ms, roll: f.imu?.roll_deg ?? null, pitch: f.imu?.pitch_deg ?? null, requested: f.requested, output: f.output_target }
  return index && f.t_ms - all[index - 1]!.t_ms > 250 ? [{ time: f.t_ms - 1, roll: null, pitch: null, requested: null, output: null }, point] : [point]
}) : paused.value ? frozen.value : device.points)
const chartLabel = computed(() => history.value && preview.value ? '历史记录' : paused.value ? '已暂停查看' : chartType.value === 'imu'
  ? device.realReady ? '实时腕端' : '无有效实时输入' : state.value?.replay.active ? '历史目标回放' : device.fresh ? '实时目标' : '历史接收值')
const canStop = computed(() => true)
const canRecord = computed(() => device.realReady && !replayReserved.value && state.value?.control.enabled && !state.value.replay.active && !preview.value)
const configLocked = computed(() => robot.value || !device.fresh || !!state.value?.control.enabled || !!state.value?.replay.active || !!state.value?.recording.active)
const owner = computed(() => localReplay.value ? '实体端本地轨迹' : ({ NONE: '无控制权', WEARABLE: '手腕控制', REPLAY: '虚拟历史回放' })[state.value?.control.owner ?? 'NONE'] ?? '未知')
const reason = computed(() => {
  if (!device.fresh) return '等待本地 FastAPI 遥测服务'
  if (replayReserved.value) return '实体轨迹由 robot 本地执行；腕端仅作停止联锁。任一新 A/B 点击中止并请求开爪，不能用 A 暂停或 B 手动切夹爪。'
  if (history.value) return '历史数据驱动三维预览，与实时腕端输入独立'
  if (state.value?.control.gate_status === 'ANGLE_AMBIGUOUS') return reasonLabels.ANGLE_AMBIGUOUS!
  const raw = state.value?.control.reason
  return raw ? reasonLabels[raw] ?? raw : state.value?.control.armed ? `跟随中；短按 A 暂停，${state.value?.vision?.source === 'CV' ? '稳定手势控制夹爪' : 'B 按住夹紧、松开打开'}` : state.value?.control.enabled ? '已暂停，短按 A 继续；参考保持为本次启用时的手势' : '放稳并启用回初始，再短按 A 开始跟随'
})
const diagnosticWarning = ref(false)
watch(() => [state.value?.imu.norm_g, buttonsFresh.value] as const, ([norm, fresh]) => {
  diagnosticWarning.value = nextAccelerationWarning(diagnosticWarning.value, norm, fresh)
}, { immediate: true })
const referenceQuaternion = computed(() => state.value?.control.follow.reference_quaternion)
const readoutLabel = computed(() => localReplay.value ? '腕端仅作停机联锁 · 姿态不驱动回放' : !state.value?.input.frames ? '尚无输入' : !device.realReady ? '历史值 · 当前不可用于控制' : !referenceQuaternion.value ? '未初始化 · 相对角待建立' : '相对本次启用参考')
const blockers = computed(() => state.value?.control.blockers ?? [])
const gateLabels: Record<string, string> = { REPLAY: '历史回放中', INPUT_INVALID: '等待有效输入', DISABLED: '请启用并回初始', ACTIVE: '跟随中 · 短按 A 暂停', READY: '已暂停 · 短按 A 开始', PROTOCOL_INCOMPATIBLE: '请升级腕端四元数固件', ANGLE_AMBIGUOUS: '大角度有歧义 · 靠近启用参考' }
const gateLabel = computed(() => !device.fresh ? '等待本地服务' : gateLabels[state.value?.control.gate_status ?? ''] ?? runLabel.value)
const canInitialize = computed(() => device.fresh && !replayReserved.value && !!state.value?.control.can_enable && !history.value)
const canDirectObserve = computed(() => powered.value && device.realReady && !replayReserved.value && !!state.value?.control.observation_ready && !history.value)
const fmt = (n: number | null | undefined, digits = 1) => typeof n === 'number' && Number.isFinite(n) ? n.toFixed(digits) : '—'
const vectorLabel = (values: number[] | null | undefined, digits = 3) => values ? values.map((n) => fmt(n, digits)).join(' / ') : '—'
const date = (n: number) => new Date(n).toLocaleString('zh-CN', { month: '2-digit', day: '2-digit', hour: '2-digit', minute: '2-digit' })
const statusName = (s: string) => ({ completed: '已完成', interrupted: '已中断', recording: '录制中', invalid: '不可回放' })[s] ?? s
async function act(work: () => Promise<void>, success = '') {
  if (busy.value) return
  actionBusy.value = true; error.value = ''; message.value = ''
  try { await work(); message.value = success } catch (cause) { error.value = cause instanceof Error ? cause.message : '请求失败' } finally { actionBusy.value = false }
}
async function refreshPorts() {
  ports.value = await request('/api/input/ports')
  if (!ports.value.some((p) => p.device === port.value)) port.value = ports.value.length === 1 ? ports.value[0]!.device : ''
}
async function loadRecords() { recordings.value = await request('/api/recordings') }
function connect() { void act(async () => { await request('/api/input/connect', { port: port.value }) }, '已发起连接，等待腕端身份与校准数据。') }
function connectSelected() { if (!robot.value) return connect(); void act(async () => { await request('/api/executor/connect', { port: port.value }) }, '已发起执行端连接，等待身份和完整无线遥测。') }
function disconnect() { device.releaseManagement(); void act(async () => { await request(robot.value ? '/api/executor/disconnect' : '/api/input/disconnect', {}) }, '串口已断开。') }
function selectExecutor() {
  device.releaseManagement()
  void act(async () => { await request('/api/executor', { kind: executorKind.value }); preview.value = false; await device.loadConfig() }, '执行端已切换；请明确选择跟随初始化或独立回放流程。')
}
function initialize(directObservation = false) {
  preview.value = false
  const epoch = managementEpoch
  void act(async () => {
    if (!device.fresh) throw new Error('等待当前有效遥测并核对执行端配置。')
    const payload = directObservation ? directObservationRequest(state.value, device.managementPayload()) : powered.value ? poweredBound() : {}
    const response = await request<{ manager_token: string }>('/api/executor/initialize', payload)
    if (epoch !== managementEpoch) return
    device.grantManagement(response.manager_token)
    await device.loadConfig()
  }, directObservation ? '已请求直接初始化观察，未记录逐轴通过。初始化完成仍保持暂停；待 robot 遥测确认后短按 A 开始。' : '已请求捕获稳定参考并设置 0° / 45° / 45°、夹爪打开目标；以执行端遥测为准。短按 A 开始。')
}
function prepareOutput() {
  const epoch = managementEpoch
  void act(async () => {
    const response = await request<{ manager_token: string }>('/api/executor/prepare', poweredBound())
    if (epoch !== managementEpoch) return
    device.grantManagement(response.manager_token)
  }, '准备请求已接纳。本操作不改变已有 PWM 状态，尚未授权姿态推进；以最新 robot 遥测为准。')
}
function enableOutput() {
  void act(async () => {
    if (!canEnableOutput.value) throw new Error('请先托住并对齐 0° / 45° / 45°、夹爪打开，现场确认动力已接通。')
    await request('/api/executor/enable-output', { ...poweredBound(), supported: true, startup_aligned: true, power_confirmed: true })
    supportsReady.value = alignedReady.value = powerReady.value = false
  }, '使能请求已接纳，请观察实体是否保持启动姿态。ACK 不代表实体到位。')
}
function testJoint() {
  void act(async () => {
    if (!testOffsets.value.includes(testDelta.value)) throw new Error('单轴检查步长不属于当前只读配置。')
    await request('/api/executor/test-joint', { ...poweredBound(), axis: ['base', 'shoulder', 'elbow'].indexOf(testAxis.value), offset_deg: testDelta.value })
  }, '已接纳受限单轴检查，请现场观察方向和动作；以 robot 遥测确认输出提交。')
}
function acceptAxis() {
  void act(async () => {
    await request('/api/executor/acceptance', { ...poweredBound(), axis: acceptedAxis.value, passed: acceptancePassed.value, note: acceptanceNote.value.trim() })
    acceptanceNote.value = ''
  }, '已保存人工观察记录；不代表完整行程或承载验收。')
}
function disableOutput() {
  void act(async () => {
    if (!releaseSupported.value) throw new Error('释放承重轴 PWM 前，请先托住机械臂并确认。')
    await request('/api/executor/disable-output', { ...poweredBound(), supported: true })
    releaseSupported.value = false
  }, '已请求释放 PWM。请确认 robot 输出遥测；人工断电时继续托住机械臂。')
}
function stop() {
  ++managementEpoch
  ++physicalEpoch.value
  device.releaseManagement()
  // STOP bypasses the normal busy gate; heartbeat loss remains a local fallback.
  void sendSafetyStop(request, state.value, physicalBusy.value).then(() => {
    device.releaseManagement()
    message.value = powered.value ? '已请求停止推进并开爪；承重轴保持最后提交目标。' : '已请求停止跟随并打开夹爪。'
  }).catch((cause) => { error.value = cause instanceof Error ? cause.message : '停止请求失败；管理心跳已停止。' })
}
function reset() { void act(async () => { await request('/api/virtual/reset', {}) }, '已复位到 45° 仿真启动目标。') }
function saveConfig() {
  void act(async () => { await request('/api/virtual/config', { ...form.value }); await device.loadConfig() }, '仿真参数已保存，需重新启用控制。')
}
function toggleChart() { if (!paused.value) frozen.value = [...device.points]; paused.value = !paused.value }
function startRecording() {
  void act(async () => { const record = await request<Recording>('/api/recordings/start', { name: recordName.value.trim() || '腕端示教 ' + new Date().toLocaleTimeString('zh-CN') }); lastRecordingId.value = record.id; await loadRecords() }, '已接纳录制请求，请以实时录制状态及动作档案的最终结果为准。')
}
const endingRecording = ref(false)
async function stopRecording() {
  if (endingRecording.value) return
  endingRecording.value = true; error.value = ''
  try { await request('/api/recordings/stop', {}); await loadRecords(); message.value = '录制已归档。' }
  catch (cause) { error.value = cause instanceof Error ? cause.message : '结束录制失败' }
  finally { endingRecording.value = false }
}
function selectRecord(record: Recording) {
  void act(async () => {
    const value = await inspectRecording(record.id, (path) => request<RecordingDetail>(path))
    detail.value = value; cursor.value = 0; preflight.value = null
    preview.value = historicalFrames.value.length > 0 && !robot.value
  })
}
function exitPreview() { preview.value = false; preflight.value = null }
function replayRecord() {
  void act(async () => {
    if (robot.value || !canViewHistory(state.value)) throw new Error('历史仅在虚拟执行端回放。请先停止、断开实体管理，再显式切换虚拟执行端。')
    if (!detail.value) return
    const result = await request<Preflight>('/api/replays/preflight', { record_id: detail.value.id })
    preflight.value = result
    if (!result.ok || !result.preflight_id) throw new Error(result.violations.join('；') || '该录制不能连续回放。')
    await request('/api/replays/start', { preflight_id: result.preflight_id })
    preview.value = false
  }, '已开始历史回放，实时腕端不参与控制。')
}
watch(() => device.model, (model) => { if (model) form.value = structuredClone(model.config) })
watch(() => state.value?.executor.kind, (kind) => { if (kind) executorKind.value = kind })
watch([testAxis, testOffsets], () => { if (!testOffsets.value.includes(testDelta.value)) testDelta.value = 0 })
watch([() => state.value?.executor.kind, () => state.value?.executor.boot_id, () => state.value?.executor.profile_hash, () => device.fresh], () => {
  ++managementEpoch
  supportsReady.value = alignedReady.value = powerReady.value = releaseSupported.value = false
})
watch(() => route.path, () => { if (library.value) void loadRecords().catch(() => {}) })
watch(() => state.value?.recording.active, (active, before) => {
  if (active) lastRecordingId.value = state.value?.recording.record_id ?? lastRecordingId.value
  if (before && !active) void loadRecords().then(() => {
    const record = recordings.value.find((r) => r.id === lastRecordingId.value)
    message.value = record ? `录制${statusName(record.status)}${record.note ? '：' + record.note : '。'}` : '录制已结束或中断，请查看动作档案最终状态。'
  }).catch(() => { message.value = '录制已结束或中断，请刷新动作档案确认最终状态。' })
})
let refreshTimer: ReturnType<typeof setInterval> | undefined
onMounted(() => {
  device.start()
  void refreshPorts().catch(() => {})
  void loadRecords().catch(() => {})
  refreshTimer = setInterval(() => { if (library.value) void loadRecords().catch(() => {}) }, 4000)
})
onBeforeUnmount(() => { device.stop(); clearInterval(refreshTimer) })
</script>

<template>
  <div class="app-layout">
    <aside class="sidebar">
      <RouterLink to="/" class="brand" aria-label="MotionArm 首页"><span class="brand-glyph"><svg viewBox="0 0 32 32"><path d="M6 27h20M10 25v-7l8-7 7 5M18 11l-3-6M23 14l4-4M9 18l-3-4"/><circle cx="10" cy="18" r="3"/><circle cx="18" cy="11" r="3"/></svg></span><span>MotionArm<small>MOTION CONTROL LAB</small></span></RouterLink>
      <div class="sidebar-label">工作空间</div>
      <nav class="main-nav">
        <RouterLink to="/"><span>◈</span>实时控制台<small>01</small></RouterLink>
        <RouterLink to="/recordings"><span>◷</span>录制与回放<small>02</small></RouterLink>
        <RouterLink to="/settings"><span>⚙</span>仿真设置<small>03</small></RouterLink>
      </nav>
      <div class="sidebar-foot"><span class="connected-line"><i class="status-dot" :class="{ good: device.fresh }"></i>{{ device.fresh ? '本地服务已连接' : '等待本地服务' }}</span><small>FastAPI · Vue 3 · Three.js</small><p>真实传感输入<br>执行端目标与估算预览</p><span class="build-label">EXECUTOR CONSOLE / V6</span></div>
    </aside>
    <div class="main-layout">
      <header class="topbar">
        <div class="breadcrumb">实验工作台 <span>/</span><strong>{{ settings ? '仿真设置' : library ? '录制与回放' : '实时控制台' }}</strong></div>
        <div class="top-status"><span class="chip"><i class="status-dot" :class="{ good: device.realReady }"></i>{{ replayReserved ? '腕端停机联锁' : '真实 IMU 输入' }}</span><span class="chip virtual-chip">◈ {{ executorLabel }}</span><button class="stop-button" :disabled="!canStop" @click="stop">■ 停止</button></div>
      </header>
      <main>
        <div class="page-heading"><div><span class="eyebrow">MOTIONARM / {{ settings ? 'SIMULATION PROFILE' : library ? 'MOTION ARCHIVE' : 'LIVE TELEMETRY' }}</span><h1>{{ settings ? '仿真参数' : library ? '动作记录与回放' : '机械臂三维控制台' }}<span v-if="history" class="history-pill">历史回放</span></h1><p>{{ settings ? '独立仿真配置，不作为实体机械臂的安全标定。' : '真实手腕输入与执行端软件目标；无实体位置反馈。' }}</p></div><span class="session-indicator"><i class="status-dot" :class="{ good: device.realReady, warning: inputStatus === 'stale' }"></i>{{ inputLabel }}<small>{{ state?.input.port || 'USB / 未选择端口' }}</small></span></div>
        <div v-if="device.incompatible" class="notice danger" role="alert">{{ device.incompatible }} <b>本界面实时控制已锁定。</b></div>
        <div v-if="!device.fresh && !device.incompatible" class="notice warning" role="status">遥测服务{{ device.connection === 'connecting' ? '连接中' : '已断开或过期' }}，实时入口已锁定。请检查本机 FastAPI 服务。</div>
        <div v-if="device.model?.warning" class="notice warning" role="status">{{ device.model.warning }}</div>
        <div v-if="robot && gripper?.limit_ms === 5000" class="notice warning" role="status">机械臂端仍为旧版 B 点击开合、5 秒保护。请在关闭舵机动力后更新 robot 固件，才能使用 B 按住夹紧、松开打开及 30 秒上限。</div>
        <div v-if="error" class="notice danger" role="alert">{{ error }}<button aria-label="关闭错误提示" @click="error = ''">×</button></div>
        <div v-if="message" class="notice success" role="status">{{ message }}<button aria-label="关闭提示" @click="message = ''">×</button></div>

        <section v-if="!settings" class="panel executor-panel">
          <label>执行端 <select v-model="executorKind" :disabled="busy || !device.fresh || !!state?.control.enabled || !!state?.recording.active || !!state?.replay.active || replayReserved || pwmActive && !!state?.executor.connected" @change="selectExecutor"><option value="virtual">虚拟执行端</option><option value="robot_no_power">实体执行端 · 无动力联调</option><option value="robot_powered">实体执行端 · 空载小范围</option></select></label>
          <span>{{ executorLabel }} · {{ state?.executor.identity || '身份待确认' }}</span>
          <strong v-if="robot && !powered">硬件输出{{ state?.executor.output_locked ? '已锁定' : '状态异常' }} · 舵机动力电源保持关闭</strong>
          <strong v-if="powered">{{ outputLabel }} · {{ state?.control.enabled ? '姿态控制已初始化' : '姿态推进未授权' }}</strong>
          <span v-if="robot">ESP-NOW {{ state?.input.wireless_fresh ? '数据新鲜' : '未确认/过期' }} · PCA9685 {{ state?.health?.pca_readable ? '逻辑可读' : '未确认' }}</span>
          <span v-if="robot">无线接收 {{ state?.health?.wireless?.received ?? '—' }} · 拒绝 {{ state?.health?.wireless?.rejected ?? '—' }} · 重复 {{ state?.health?.wireless?.duplicates ?? '—' }} · 倒序 {{ state?.health?.wireless?.out_of_order ?? '—' }}</span>
          <span>输入 boot {{ state?.input.boot_id ?? '—' }} · {{ robot ? '输入年龄（执行端上报）' : '输入年龄' }} {{ state?.input.age_ms == null ? '未知' : state.input.age_ms + ' ms' }}</span>
          <span v-if="robot">执行端遥测缓存 {{ state?.executor.age_ms == null ? '未知' : state.executor.age_ms + ' ms' }} · 无线传输年龄未知</span>
          <span v-if="robot">管理会话 {{ state?.health?.manager_active ? '有效' : '未取得或已停止' }}</span>
          <small v-if="robot">{{ powered ? 'PWM 提交与 ACK 均不代表实体到位；实际动作由现场观察记录。5V / 6A 为人工提供的电源额定值。' : '仅检查逻辑请求与目标，不能据此确认舵机方向、行程或实体到位。' }}</small>
        </section>
        <section v-if="powered && !settings" class="panel powered-panel" aria-labelledby="powered-heading">
          <div class="panel-heading"><div><h2 id="powered-heading">空载输出操作</h2><p>受限观察范围：底座 −45～+45° · 双臂 20–60° · 三轴 15°/s · 30°/s² · 死区 5°。这不是机械安全极限；配置变更后需重新准备、初始化，不自动恢复。</p></div><span class="tiny-tag">ROBOT USB V4 · 230400</span></div>
          <div class="powered-summary"><span>robot boot <b>{{ state?.executor.boot_id ?? '—' }}</b></span><span>配置 <code>{{ output?.profile_hash ?? '尚未确认' }}</code></span><span>动力 <b>{{ output?.power_confirmed ? '现场已报告接通（无电压传感器）' : '未由本会话确认' }}</b></span><span>PWM <b>{{ !output || !state?.executor.connected || !device.fresh ? '未确认' : output.stage === 'unknown' ? '状态未知' : pwmActive ? '持续输出' : '未启用' }}</b></span><span>最后成功写入 <b>{{ output?.last_write_ms == null ? '—' : output.last_write_ms + ' ms · robot 时钟' }}</b></span><span>写入错误 <b>{{ output?.write_errors ?? '—' }}</b></span></div>
          <p v-if="output?.stage === 'unknown'" class="inline-warning">PCA 通信异常，输出状态未知。不要依据软件判断保持或开爪成功；请现场托住并人工处置，禁止自动恢复。</p>
          <div class="powered-steps">
            <div><strong>1 · 准备</strong><p>确认板卡、配置和 PCA，输出保持当前状态。页面刷新后不自动恢复管理权。</p><button class="button secondary" :disabled="busy || !canPrepare" @click="prepareOutput">准备当前执行端</button></div>
            <div><strong>2 · 首次使能前现场确认</strong><p>请先托住机械臂，对齐底座 0°、大臂 45°、小臂 45°、夹爪打开，再接通独立动力。首次 PWM 从未知位置不保证平滑。</p><label><input v-model="supportsReady" type="checkbox" :disabled="busy || pwmActive">已托住机械臂</label><label><input v-model="alignedReady" type="checkbox" :disabled="busy || pwmActive">已人工对齐启动姿态并打开夹爪</label><label><input v-model="powerReady" type="checkbox" :disabled="busy || pwmActive">现场已接通 5V / 6A 动力，可直接人工掐断</label><button class="button primary" :disabled="busy || !canEnableOutput" @click="enableOutput">使能 PWM 并暂停保持</button></div>
            <div><strong>3 · 逐轴小范围检查</strong><p>常规诊断依次检查底座、大臂、小臂；本次也可使用直接观察入口省略剩余诊断。正常通电保持 PWM 后无需持续托扶。底座诊断仅 0 / ±5 / ±10 / ±15°，双臂仅 0 / ±5 / ±10°；底座 ±45°为跟随限位，不增加诊断步长分档。</p><label>关节<select v-model="testAxis" :disabled="busy || !canTest"><option value="base">底座</option><option value="shoulder">大臂</option><option value="elbow">小臂</option></select></label><label>相对启动目标<select v-model.number="testDelta" :disabled="busy || !canTest"><option v-for="offset in testOffsets" :key="offset" :value="offset">{{ offset === 0 ? '回启动目标' : (offset > 0 ? '+' : '') + offset + '°' }}</option></select></label><button class="button secondary" :disabled="busy || !canTest" @click="testJoint">提交一次单轴检查</button></div>
            <div><strong>4 · 人工观察记录</strong><p>常规验收逐轴记录实际结果；也可按本次选择直接初始化受限观察，省略的逐轴检查不会记为通过。记录不是传感器反馈。</p><label>已观察通过<select v-model="acceptedAxis" :disabled="busy || !canObserve"><option v-for="(label, key) in acceptanceLabels" :key="key" :value="key">{{ label }}</option></select></label><label>观察结果<select v-model="acceptancePassed" :disabled="busy || !canObserve"><option :value="true">通过本次空载检查</option><option :value="false">未通过</option></select></label><label>现场说明<input v-model="acceptanceNote" maxlength="240" placeholder="方向、动作与异常观察" :disabled="busy || !canObserve"></label><button class="button secondary" :disabled="busy || !canObserve || !acceptanceNote.trim()" @click="acceptAxis">保存人工观察</button><small v-for="item in state?.executor.acceptance ?? []" :key="item.axis">{{ acceptanceLabels[item.axis] ?? item.axis }} · {{ item.passed ? '通过' : '未通过' }} · {{ item.note }}</small></div>
            <div><strong>5 · 结束与计划断电</strong><p>先停止跟随并请求开爪，承重轴继续保持。释放 PWM 或人工断电前，必须先托住；不要直接断电让机械臂下垂。</p><button class="button secondary" :disabled="!canStop" @click="stop">停止推进并请求开爪 · 保持 PWM</button><label><input v-model="releaseSupported" type="checkbox" :disabled="busy || !canReleaseOutput">已托住，可释放承重轴 PWM</label><button class="button secondary" :disabled="busy || !canReleaseOutput || !!state?.control.enabled || !releaseSupported || output?.diagnostic_active" @click="disableOutput">确认托住后释放 PWM</button><small>停止或管理会话失效后，仍可在当前连接中确认托住并请求释放输出，无需重新准备。断电时继续托住。</small></div>
          </div>
          <dl class="pwm-targets"><div v-for="(ticks, i) in output?.pwm_ticks ?? []" :key="i"><dt>{{ [...axisLabels, '夹爪'][i] }} {{ output?.stage === 'holding' ? '最近成功提交 PWM' : '历史 PWM 提交' }}</dt><dd>{{ ticks }} counts</dd></div></dl>
          <p v-if="(!state?.executor.connected || output?.stage !== 'holding') && state?.joint_state.last_committed_target" class="input-detail">历史成功提交的软件目标：底座 {{ fmt(state.joint_state.last_committed_target.base_yaw_deg) }}° / 大臂 {{ fmt(state.joint_state.last_committed_target.shoulder_down_deg) }}° / 小臂 {{ fmt(state.joint_state.last_committed_target.elbow_down_deg) }}° / 夹爪 {{ fmt(state.joint_state.last_committed_target.gripper_open_ratio * 100, 0) }}%。这是历史写入记录，不表示当前 PWM 或实体位置。</p>
        </section>
        <PhysicalReplayPanel v-show="library" :state="state" :record="detail" :fresh="device.fresh" :disabled="actionBusy" :epoch="physicalEpoch" @busy="physicalBusy = $event" @stop="stop" />
        <template v-if="!settings">
          <div class="workspace-grid">
            <section class="panel input-panel">
              <div class="panel-heading"><h2>{{ replayReserved ? '腕端停机联锁' : '实时腕端输入' }}</h2><span class="tiny-tag">{{ robot ? 'ESP-NOW → ROBOT USB' : 'WEARABLE USB' }}</span></div>
              <div class="port-picker"><label for="port">设备端口</label><div><select id="port" v-model="port" :disabled="busy || replayReserved || !!state?.control.enabled || !!state?.replay.active"><option value="">选择串口</option><option v-for="p in ports" :key="p.device" :value="p.device">{{ p.device }} · {{ p.description }}</option></select><button class="icon-button" :disabled="busy" aria-label="刷新串口" @click="act(refreshPorts)">↻</button></div><div class="connect-row"><button class="button secondary" :disabled="busy || replayReserved || !device.fresh || !port || !!state?.control.enabled || !!state?.replay.active" @click="connectSelected">{{ robot ? '连接执行端' : '连接腕端' }}</button><button class="text-button" :disabled="busy || !device.fresh || !state?.input.port" @click="disconnect">断开</button></div></div>
              <div class="sensor-state"><i class="status-dot" :class="{ good: device.realReady, warning: inputStatus === 'calibrating' || inputStatus === 'stale' }"></i><strong>{{ inputLabel }}</strong><span>{{ state?.imu.age_ms == null ? '—' : state.imu.age_ms + ' ms' }}</span></div>
              <div v-if="inputStatus === 'calibrating'" class="calibration-progress"><progress :value="state?.imu.calibration_samples ?? 0" max="250"></progress><small>请静置并松开 A / B · {{ state?.imu.calibration_samples ?? 0 }} / 250</small></div>
              <p class="readout-status" :class="{ amber: !device.realReady && !!state?.input.frames }">{{ readoutLabel }}</p>
              <div class="orientation-readout" :class="{ historic: !device.realReady }"><div><span>ROLL <small>侧倾 / 底座</small></span><strong>{{ fmt(state?.imu.roll_deg) }}<em>°</em></strong><div class="angle-track"><i :style="{ left: Math.max(0, Math.min(100, 50 + (state?.imu.roll_deg ?? 0) / 60 * 100)) + '%' }"></i></div></div><div><span>PITCH <small>抬手 / 双臂</small></span><strong>{{ fmt(state?.imu.pitch_deg) }}<em>°</em></strong><div class="angle-track"><i :style="{ left: Math.max(0, Math.min(100, 50 + (state?.imu.pitch_deg ?? 0) / 60 * 100)) + '%' }"></i></div></div></div>
              <div class="button-readouts"><div :class="{ pressed: buttonsFresh && state?.buttons.a }"><kbd>A</kbd><span>A · GPIO25 · {{ replayReserved ? '点击停止回放' : '短按开始/暂停' }}<small>{{ buttonsFresh ? state?.buttons.a ? '已按下' : '已释放' : '不可用' }}</small></span><i class="status-dot" :class="{ good: buttonsFresh && state?.buttons.a }"></i></div><div :class="{ pressed: buttonsFresh && state?.buttons.b }"><kbd>B</kbd><span>B · GPIO26 · {{ replayReserved ? '点击停止并开爪' : state?.vision?.source === 'CV' ? '备用（CV 模式忽略）' : '按住夹紧／松开打开' }}<small>{{ buttonsFresh ? state?.buttons.b ? '已按下' : '已释放' : '不可用' }}</small></span><i class="status-dot" :class="{ good: buttonsFresh && state?.buttons.b }"></i></div></div>
              <div class="toggle-state" :class="{ running: device.fresh && state?.control.enabled && state?.control.armed }"><strong>{{ runLabel }}</strong><small>{{ replayReserved ? 'A/B 仅作停止联锁；开始仍须 Web 明确操作。' : 'A 短按切换运行状态，松手不暂停。' }}</small></div>
              <div class="mode-strip"><span>{{ localReplay ? '实体端本地回放' : 'PITCH 同向协同' }}</span><strong>{{ localReplay ? '姿态来自已验证驻留轨迹' : '大臂 + 小臂 · 1 : 1' }}</strong></div>
              <div class="mapping-guide"><strong>{{ history ? '历史目标回放' : localReplay ? '实体端本地回放' : relativeMapping ? '大小臂协同跟随' : '等待协同跟随模式' }}<span>1 : 1</span></strong><p>{{ history ? '按录制关节目标回放；下方腕端诊断仍属于独立的当前输入。' : localReplay ? '整段轨迹在 robot 本地执行。腕端保持在线，任一 A/B 点击或无线失联中止；历史按钮不作为现场输入。' : '固定手背安装：芯片正面向下，X→右，Y→肘，Z→下。' + rightTiltLabel(liveMapping.signs) + '，抬手双臂抬起。' }}</p></div>
              <dl class="mini-diagnostics"><div><dt>WHO_AM_I</dt><dd>{{ state?.imu.who == null ? '—' : '0x' + state.imu.who.toString(16).toUpperCase() }}</dd></div><div><dt>温度</dt><dd>{{ fmt(state?.imu.temp_c) }} °C</dd></div><div><dt>加速度模长</dt><dd :class="{ amber: diagnosticWarning }">{{ fmt(state?.imu.norm_g, 3) }} g</dd></div><div><dt>I²C 错误</dt><dd>{{ state?.imu.errors ?? '—' }}</dd></div></dl>
              <details class="attitude-diagnostics">
                <summary>完整姿态与三轴诊断 <span>{{ device.realReady ? '当前输入' : '历史接收值' }}</span></summary>
                <p>四元数顺序 w / x / y / z；角速度、加速度按传感器 X / Y / Z 原轴。旋转向量按手腕指尖 / 右侧 / 下方坐标。</p>
                <dl>
                  <div><dt>当前四元数 · 传感器→世界</dt><dd>{{ vectorLabel(state?.imu.quaternion, 6) }}</dd></div>
                  <div><dt>参考四元数 · 当前会话</dt><dd>{{ vectorLabel(referenceQuaternion, 6) }}</dd></div>
                  <div><dt>相对旋转向量 · °</dt><dd>{{ vectorLabel(state?.control.follow.delta_rotation_vector_deg, 2) }}</dd></div>
                  <div><dt>角速度 · °/s · 已扣零偏</dt><dd>{{ vectorLabel(state?.imu.gyro_dps, 2) }}</dd></div>
                  <div><dt>加速度 · g · 原始量</dt><dd>{{ vectorLabel(state?.imu.accel_g, 3) }}</dd></div>
                  <div><dt>陀螺量程 · °/s</dt><dd>±{{ fmt(state?.imu.gyro_range_dps, 0) }}</dd></div>
                  <div><dt>拒绝原因 / 样本数</dt><dd>{{ state?.imu.reject_reason ?? '—' }} / {{ state?.imu.rejected_samples ?? '—' }}</dd></div>
                </dl>
                <p>Z 旋转仅作诊断，不直接驱动底座。MPU6050 无绝对航向，航向仍会漂移；不测量手部平移。</p>
              </details>
              <p class="inline-warning diagnostic-warning-slot" :class="{ active: diagnosticWarning }" :aria-hidden="!diagnosticWarning">加速度模长偏离 1g，连接正常不代表测量精度已验证。</p><p v-if="state?.input.detail" class="input-detail">{{ state.input.detail }}</p>
            </section>

            <div class="model-column">
            <section class="panel model-panel">
              <ArmScene :key="JSON.stringify(geometry)" :pose="pose" :requested="requested" :executor-label="executorLabel" :target-available="hasTargets" :physical="robot" :powered="powered" :geometry="geometry" :muted="!history && !device.realReady" :history="history" :ghost="ghost" :axes="axes" :dimensions="dimensions" :reference="!state?.input.frames" />
              <div class="scene-options"><label><input v-model="ghost" type="checkbox">请求轮廓</label><label><input v-model="axes" type="checkbox">关节坐标</label><label><input v-model="dimensions" type="checkbox">尺寸参考</label><span>无实体关节位置反馈</span></div>
              <div v-if="previewResult.gap && preview" class="history-gap">该时间段存在数据缺口，保持前一帧，不进行插值。</div>
              <div v-if="history && preview" class="preview-timeline"><div><strong>历史预览 · {{ detail?.name }}</strong><button class="text-button" @click="exitPreview">退出预览 ↗</button></div><input v-model.number="cursor" type="range" min="0" :max="detail?.duration_ms || 1" step="20" aria-label="历史录制时间轴"><span>{{ (cursor / 1000).toFixed(2) }}s / {{ ((detail?.duration_ms ?? 0) / 1000).toFixed(2) }}s</span></div>
              <div v-else-if="state?.replay.active" class="preview-timeline"><div><strong>历史回放 · 1×</strong><button class="text-button" :disabled="busy" @click="stop">停止回放</button></div><progress :value="state.replay.progress" max="1"></progress><span>{{ (state.replay.progress * 100).toFixed(0) }}%</span></div>
            </section>

            <VisionCamera v-if="!history" />
            </div>

            <section class="panel output-panel">
              <div class="panel-heading"><h2>关节目标</h2><span class="tiny-tag">{{ powered ? 'ROBOT / ' + (output?.stage ?? 'UNKNOWN').toUpperCase() : robot ? 'PWM LOCKED' : 'VIRTUAL' }}</span></div>
              <div class="target-table-head"><span>关节</span><span>请求</span><span>{{ powered ? '已提交软件目标' : '软件输出目标' }}</span></div>
              <p v-if="powered && !history" class="input-detail">{{ !state?.executor.connected ? '执行端遥测已断开或过期，当前输出目标不可确认。' : output?.stage === 'holding' ? '目标表示最后成功写入的软件目标；无实体位置实测。' : output?.stage === 'unknown' ? 'PCA 状态未知，当前输出目标不可确认。历史提交仅供诊断，不代表仍在输出。' : output?.committed ? 'PWM 当前已禁能，输出目标为空；历史提交仅供诊断。' : '尚无有效 PWM 目标提交；当前仅显示软件参考。' }}</p>
              <div v-for="(label, i) in axisLabels" :key="label" class="joint-row"><div class="joint-label"><span class="axis-dot" :class="'joint-' + i"></span><strong>{{ label }}</strong><small>{{ ['BASE / ψ', 'SHOULDER / α', 'ELBOW / β'][i] }}</small></div><div class="joint-numbers"><span>{{ fmt(displayRequested?.[axisKeys[i]!]) }}<small>°</small></span><b>{{ fmt(displayOutput?.[axisKeys[i]!]) }}<small>°</small></b></div><div class="joint-progress"><i :style="{ width: Math.max(0, Math.min(100, (pose[axisKeys[i]!] - activeLimits[i]![0]) / (activeLimits[i]![1] - activeLimits[i]![0]) * 100)) + '%' }"></i></div><div class="limit-label"><span>{{ activeLimits[i]![0] }}° — {{ activeLimits[i]![1] }}°</span><b v-if="!history && state?.joint_state.limits[i]">限位</b><span v-else>{{ robot ? '逻辑限位' : '仿真参数' }}</span></div></div>
              <div class="gripper-protection" role="status"><div class="gripper-readout"><span>夹爪软件开度<small>请求 / 输出目标 · 无实测反馈</small></span><strong>{{ fmt(displayRequested == null ? null : displayRequested.gripper_open_ratio * 100, 0) }} / {{ fmt(displayOutput == null ? null : displayOutput.gripper_open_ratio * 100, 0) }}<em>%</em></strong></div><dl v-if="gripper && !history"><div><dt>保护状态</dt><dd>{{ gripper.state }} · 周期 {{ gripper.cycle_id }}</dd></div><div><dt>已用 / 剩余</dt><dd>{{ fmt(gripper.elapsed_ms / 1000, 2) }} / {{ fmt(gripper.remaining_ms == null ? null : gripper.remaining_ms / 1000, 2) }} s</dd></div><div><dt>自动打开原因</dt><dd>{{ gripper.auto_open_reason ? gripperReasons[gripper.auto_open_reason] ?? gripper.auto_open_reason : '—' }}</dd></div><div v-if="gripper.reclose_blocked"><dt>再次闭合</dt><dd>{{ state?.vision?.source === 'CV' ? '等待稳定张手及软件开爪到位，再稳定握拳' : '等待软件打开目标，松开 B 后再按住' }}</dd></div></dl><p>{{ state?.vision?.source === 'CV' ? '稳定张手打开，稳定握拳闭合；每次闭合最多 30 秒，超时后须重新张手准备。' : '按住 B 夹紧，松开 B 打开；每次闭合最多 30 秒（含推进），超时后需松开再按。' }}暂停跟随不暂停保护。</p></div>
              <VisionControl v-if="!history" :state="state" :fresh="device.fresh" :history="history" :busy="busy" :management-payload="visionManagementPayload" />
              <div class="control-state"><span>控制权</span><strong :class="{ cyan: state?.control.owner !== 'NONE' }">{{ owner }}</strong><small>{{ runLabel }}</small></div>
              <div class="neutral-guide" role="status">
                <div class="gate-heading"><strong>{{ gateLabel }}</strong><span>A 短按切换</span></div>
                <p class="follow-anchor-hint">{{ history ? '此处为实时腕端参考；历史模型只使用录制目标。' : replayReserved ? '回放忽略腕端姿态；A/B 仅用于停机，开始必须明确操作。' : '参考只在启用时捕获；A 仅切换开始/暂停。' }}</p>
                <div class="neutral-angle-label"><span>相对启用参考</span><b>R {{ fmt(state?.imu.roll_deg) }}° / P {{ fmt(state?.imu.pitch_deg) }}°</b></div>
                <div class="neutral-angle-label"><span>会话参考</span><b>{{ referenceQuaternion ? '四元数已捕获' : '尚未初始化' }}</b></div>
                <div class="neutral-angle-label"><span>{{ history ? '记录映射符号' : '关节映射符号' }}</span><b>{{ mappingSignsLabel(activeMapping.signs) }}</b></div>
                <ul class="gate-blockers"><li v-for="blocker in blockers.slice(0, 2)" :key="blocker">{{ blocker }}</li></ul>
              </div>
              <button class="button primary full-width prepare-button" :disabled="busy || !canInitialize" @click="initialize()">{{ powered ? '初始化参考并限速回初始' : '启用并回初始' }}<span>↗</span></button>
              <p class="prepare-hint">{{ powered ? '常规初始化要求逐轴记录；直接观察入口仅省略该项，仍需准备、稳定输入及 PWM 保持。松开 A/B 放稳 0.5 秒，初始化后保持暂停，短按 A 开始。' : '松开 A/B 放稳 0.5 秒，启用回初始；短按 A 开始，夹爪按所选来源控制。' }}</p>
              <div v-if="powered" class="direct-observation-group"><button class="button secondary full-width direct-observation-button" :disabled="busy || !canDirectObserve" @click="initialize(true)">直接初始化并观察</button>
              <p v-if="powered" class="prepare-hint">按本次选择省略剩余逐轴诊断，仅进行批准范围内空载跟随观察，不补写验收通过。此按钮只初始化；完成后仍暂停，A 点击才开始。</p><p v-if="state?.control.direct_observation" class="prepare-hint">本次直接观察：{{ state.control.direct_observation.note }} 未验收轴：{{ state.control.direct_observation.unaccepted_axes.map((axis) => acceptanceLabels[axis] ?? axis).join(' / ') || '无（以现有人工记录为准）' }}。</p></div>
              <button v-if="!robot" class="button secondary full-width reset-button" :disabled="busy || configLocked || preview || robot" @click="reset">复位至 45° 启动目标</button>
              <p class="control-hint">{{ reason }}</p>
              <p class="follow-limit-hint" :class="{ active: !history && state?.joint_state.limits.some(Boolean) }">{{ replayReserved ? '回放范围与限速由完整派生包验证；腕端姿态不改变回放轨迹。' : '超出范围已截住；退回有效角区继续跟随，回到启用手势回初始。' }}</p>
              <p v-if="state?.control.fault" class="inline-warning">{{ statusLabels[state.control.fault] ?? state.control.fault }}</p>
            </section>
          </div>

          <div class="lower-grid">
            <section class="panel telemetry-panel"><div class="panel-heading"><h2>信号与目标曲线<span class="live-pill" :class="{ inactive: !(history && preview) && (paused || (chartType === 'imu' ? !device.realReady : !device.fresh)) }">{{ chartLabel }}</span></h2><div class="segmented"><button :class="{ active: chartType === 'imu' }" @click="chartType = 'imu'">IMU 姿态</button><button :class="{ active: chartType === 'joints' }" @click="chartType = 'joints'">关节目标</button><button v-if="!(history && preview)" :aria-pressed="paused" @click="toggleChart">{{ paused ? '继续' : '暂停' }}</button></div></div><TelemetryChart :points="chartPoints" :type="chartType" :live="!(history && preview)" /></section>
            <section class="panel activity-panel"><div class="panel-heading"><h2>事件记录</h2><span class="tiny-tag">{{ state?.events.length ?? 0 }} EVENTS</span></div><ul class="event-list"><li v-for="(event, i) in (state?.events ?? []).slice(-5).reverse()" :key="event.time_ms + '-' + i"><time>{{ new Date(event.time_ms).toLocaleTimeString('zh-CN', { hour12: false }) }}</time><span>{{ event.message }}</span></li><li v-if="!state?.events.length" class="empty-events">连接腕端后，事件将在这里显示。</li></ul><div class="transport-stats"><span>接收 <b>{{ state?.input.frames ?? 0 }}</b></span><span>解析丢弃 <b>{{ state?.input.parse_errors ?? 0 }}</b></span><span>遥测 <b>{{ robot ? '5 Hz' : '25 Hz' }}</b></span></div></section>
          </div>

          <section class="panel recording-panel"><div class="recording-overview"><span class="record-icon" :class="{ recording: state?.recording.active }">●</span><div><h2>{{ state?.recording.active ? '正在录制' : '示教录制' }}</h2><p>{{ state?.recording.active ? state.recording.frames + ' 帧 · 松开 A 继续记录保持状态' : '记录真实 IMU、按钮、软件目标和夹爪保护事件' }}</p></div></div><div class="recording-actions"><input v-model="recordName" aria-label="录制名称" placeholder="为这次动作命名" maxlength="120" :disabled="!!state?.recording.active || busy"><button v-if="!state?.recording.active" class="button secondary" :disabled="busy || !canRecord" @click="startRecording">● 开始录制</button><button v-else class="button record-stop" :disabled="endingRecording" @click="stopRecording">■ 结束并保存</button><RouterLink v-if="!library" to="/recordings" class="text-button">查看动作库 →</RouterLink></div></section>

          <section v-if="preview && robot" class="panel passive-history-panel">
            <div class="panel-heading"><div><h2>只读历史虚拟预览 · {{ detail?.name }}</h2><p>此模型不是实体端已接纳的目标；上方真实输出、PWM 与夹爪保护继续显示。</p></div><button class="text-button" @click="exitPreview">关闭预览</button></div>
            <ArmScene :key="JSON.stringify(previewGeometry)" :pose="previewResult.pose ?? referencePose" :requested="previewResult.frame?.requested ?? referencePose" :geometry="previewGeometry" :muted="false" :history="true" :ghost="false" :axes="axes" :dimensions="dimensions" executor-label="历史查看器" />
            <div class="preview-timeline"><input v-model.number="cursor" type="range" min="0" :max="detail?.duration_ms || 1" step="20" aria-label="只读历史时间轴"><span>{{ (cursor / 1000).toFixed(2) }}s / {{ ((detail?.duration_ms ?? 0) / 1000).toFixed(2) }}s · {{ previewResult.gap ? '数据缺口，保持保存目标' : '保存目标预览' }}</span></div>
          </section>

          <section v-if="library" class="panel library-panel"><div class="panel-heading"><div><h2>动作档案</h2><p>选择、导出和预览只读，不停止控制或切换执行端；实体回放另行预检、上传和明确开始。</p></div><button class="button secondary" :disabled="busy" @click="act(loadRecords)">刷新列表</button></div><div v-if="!recordings.length" class="empty-library"><span>◷</span><strong>还没有动作记录</strong><p>连接真实输入并显式初始化控制后可录制；已有记录可只读查看和导出。</p></div><div v-else class="recording-list"><article v-for="record in recordings" :key="record.id" :class="{ selected: detail?.id === record.id }"><span class="recording-symbol">▥</span><div class="recording-name"><strong>{{ record.name }}</strong><small>{{ date(record.created_ms) }} · {{ (record.duration_ms / 1000).toFixed(1) }}s · {{ record.frame_count }} 帧 · {{ record.source }}</small><p v-if="record.note">{{ record.note }}</p></div><span class="record-status" :class="record.status">{{ statusName(record.status) }}</span><button class="button secondary" :disabled="busy || record.status === 'recording'" @click="selectRecord(record)">查看</button><a class="text-button" :href="'/api/recordings/' + record.id + '/export?format=json'" download>JSON ↓</a><a class="text-button" :href="'/api/recordings/' + record.id + '/export?format=csv'" download>CSV ↓</a></article></div><div v-if="detail" class="selected-record"><div><strong>{{ detail.name }}</strong><p v-if="!historicalFrames.length" class="amber">旧数据的角度约定不明确，仅支持查看元数据和导出。</p><p v-else-if="detail.status !== 'completed'" class="amber">录制不完整，可逐帧查看；不允许连续自动回放。</p><p v-else>{{ robot ? '当前仅只读预览；虚拟自动回放须明确停止并切换到虚拟执行端。' : '虚拟执行端 · 历史目标数据 · 1× 回放' }}</p><p>记录映射 {{ historyMapping.version ?? '未记录' }} · {{ mappingSignsLabel(historyMapping.signs) }}</p></div><button v-if="robot" class="button secondary" :disabled="!historicalFrames.length" @click="preview = true">只读预览保存目标</button><button class="button primary" :disabled="busy || robot || !device.fresh || !historicalFrames.length || detail.status !== 'completed' || !!state?.replay.active || !!state?.recording.active || !!state?.control.enabled" @click="replayRecord">▶ 开始虚拟回放</button></div></section>
        </template>

        <template v-else>
          <div class="settings-grid"><section class="panel settings-panel"><div class="panel-heading"><div><h2>运动与输入参数</h2><p>停止控制后可编辑，保存后需要重新启用。</p></div><span class="tiny-tag">仿真参数</span></div><form @submit.prevent="saveConfig"><fieldset :disabled="configLocked || busy"><div class="settings-fields"><label>角度软死区 <span><input v-model.number="form.deadzone_deg" type="number" min="0.5" max="20" step="0.5" required> °</span></label><div class="mapping-reference"><span>大小臂同向协同</span><strong>1 : 1</strong><small>输出目标保留限速和加速度约束。</small></div><div class="fixed-mounting"><span>固定手背安装</span><strong>X 向右 · Y 指向手肘 · Z 向下</strong><small>芯片正面向下。控制坐标：Roll = −Y，Pitch = +X；关节映射符号：{{ mappingSignsLabel(liveMapping.signs) }}。</small></div></div><div class="settings-axis" v-for="(name, i) in axisLabels" :key="name"><strong>{{ name }}</strong><label>最小角 °<input v-model.number="form.limits_deg[i]![0]" type="number" :min="i === 0 ? -90 : 0" :max="i === 0 ? 89 : 89" step="1" required></label><label>最大角 °<input v-model.number="form.limits_deg[i]![1]" type="number" min="1" max="90" step="1" required></label><label>速度 °/s<input v-model.number="form.max_velocity_deg_s[i]" type="number" min="1" max="90" step="1" required></label><label>加速度 °/s²<input v-model.number="form.max_acceleration_deg_s2[i]" type="number" min="1" max="360" step="1" required></label></div><div class="settings-footer"><button type="submit" class="button primary">保存仿真参数</button><span>{{ configLocked ? '请先停止控制和录制' : '仅影响虚拟执行端' }}</span></div></fieldset></form></section><section class="panel model-reference"><div class="panel-heading"><h2>装配与手势参考</h2></div><div class="reference-glyph">⊥</div><h3>竖直零姿态</h3><p>大臂与小臂均竖直，底座偏航 0°。模型定义与 45° 启动目标分开保存。</p><dl><div v-for="(value, key) in device.model?.geometry ?? fallbackGeometry" :key="key"><dt>{{ ({ base_width: '底板宽', table_to_shoulder_axis: '肩轴高度', shoulder_to_elbow_axis: '肩肘轴距', elbow_to_gripper_mount: '肘至安装面', gripper_mount_to_tip: '安装面至爪尖' })[key] }}</dt><dd>{{ value }} mm</dd></div></dl><div class="neutral-reference"><span>当前会话参考四元数（w / x / y / z）</span><strong>{{ vectorLabel(referenceQuaternion, 4) }}</strong><small>只在“启用并回初始”时捕获，不写入配置、不跨重启恢复；A 仅切换开始/暂停。</small></div></section></div><section class="panel profile-info"><span class="eyebrow">PROFILE IDENTITY</span><p><strong>仿真配置</strong><code>{{ device.model?.config_id ?? '等待配置' }}</code></p><p><strong>几何基线</strong><code>{{ device.model?.baseline_id ?? '等待配置' }}</code></p><p><strong>真实轴角</strong><span>未配备外部位置反馈 · measured = null</span></p></section>
        </template>
        <footer class="page-footer"><span>MotionArm Lab <i>/</i> {{ executorLabel }} · 软件目标／估算预览</span><span>仿真参数不代表实机安全标定</span></footer>
      </main>
    </div>
  </div>
</template>
