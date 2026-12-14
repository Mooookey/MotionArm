<script setup lang="ts">
import { computed, reactive, ref, watch } from 'vue'
import { request } from './api'
import { useDevice } from './device'
import { PhysicalReplaySession, physicalPhaseLabel, physicalRecordProblem, validPhysicalRun } from './physicalReplay'
import type { PhysicalRun, RecordingDetail, Telemetry } from './types'

const props = defineProps<{ state: Telemetry | null; record: RecordingDetail | null; fresh: boolean; disabled: boolean; epoch: number }>()
const emit = defineEmits<{ busy: [value: boolean]; stop: [] }>()
const device = useDevice()
const session = reactive(new PhysicalReplaySession(request, () => props.state, () => device.managementPayload(), () => props.fresh, () => device.model?.profile_hash ?? null))
const error = ref(''), message = ref(''), runs = ref<PhysicalRun[]>([]), logError = ref(''), selectedRun = ref<PhysicalRun | null>(null)
const replay = computed(() => props.state?.physical_replay)
const powered = computed(() => props.state?.executor.kind === 'robot_powered')
const problem = computed(() => physicalRecordProblem(props.record, props.state, device.model?.profile_hash))
const mayPreflight = computed(() => powered.value && props.fresh && !props.disabled && !session.busy && !problem.value && !!replay.value?.can_preflight)
const plan = computed(() => session.plan)
const seconds = (n: number | null | undefined) => n == null ? '—' : (n / 1000).toFixed(2) + ' s'
const runLabels: Record<string, string> = { completed: '软件完成', interrupted: '通信中断', aborted: '已中止', fault: '故障', running: '本地执行中', starting: '开始结果待确认' }
watch(() => props.record?.id, (id) => { session.select(id ?? null); error.value = ''; message.value = '' }, { immediate: true })
watch([() => props.state?.executor.kind, () => props.state?.executor.boot_id, () => props.state?.executor.profile_hash, () => props.fresh, () => props.epoch], () => { session.invalidate(); message.value = '' })
watch(() => props.state?.health?.manager_active, (active, before) => { if (before === true && active !== true) session.invalidate() })
watch(() => session.busy, (value) => emit('busy', value))
async function execute(kind: 'preflight' | 'upload' | 'start') {
  if (!props.record || props.disabled || session.busy) return
  error.value = ''; message.value = ''
  try {
    if (kind === 'preflight') {
      const answer = await session.preflight(props.record)
      if (answer) message.value = '派生轨迹预检通过；尚未上传或开始，不会使能 PWM。'
    } else if (kind === 'upload') {
      if (await session.upload(props.record)) message.value = '整段上传请求已确认；等待 robot 验证就绪，尚未开始动作。'
    } else {
      const run = await session.start(props.record)
      if (run) message.value = '开始请求已接纳；运行与最终开爪状态以 robot 后续遥测为准。'
    }
  } catch (cause) {
    const communicationLost = cause instanceof TypeError || cause instanceof Error && ['TimeoutError', 'AbortError'].includes(cause.name)
    error.value = communicationLost ? '通信请求未得到确认，执行结果未知；不会自动重试开始，请查看遥测或明确停止。' : cause instanceof Error ? cause.message : '请求失败。'
  }
}
async function loadRuns() {
  logError.value = ''
  try {
    const value = await request<unknown>('/api/physical-replays/runs')
    if (!Array.isArray(value) || !value.every(validPhysicalRun)) throw new Error('实体执行日志格式不兼容。')
    runs.value = value
  } catch (cause) { logError.value = cause instanceof Error ? cause.message : '日志读取失败。' }
}
async function loadRun(runId: string) {
  logError.value = ''
  try {
    const value = await request<unknown>('/api/physical-replays/runs/' + encodeURIComponent(runId))
    if (!validPhysicalRun(value) || value.run_id !== runId || !Array.isArray(value.events) || value.final_state === undefined) throw new Error('实体执行日志详情不兼容。')
    selectedRun.value = value
  } catch (cause) { logError.value = cause instanceof Error ? cause.message : '日志详情读取失败。' }
}
watch(() => replay.value?.phase, (phase, before) => {
  if (phase !== before && ['completed', 'aborted', 'fault'].includes(phase ?? '')) void loadRuns()
})
</script>

<template>
  <section class="panel physical-replay-panel" aria-labelledby="physical-replay-title">
    <div class="panel-heading"><div><h2 id="physical-replay-title">实体单次回放 <span class="tiny-tag">ROBOT LOCAL · 1×</span></h2><p>三轴 + 夹爪，整段上传后由 robot 本地执行。预检、上传和开始是三个独立操作。</p></div><button class="stop-button" :disabled="!powered" @click="emit('stop')">■ 停止并请求开爪</button></div>
    <div class="physical-replay-content">
      <p>仅当前配置的完整实体记录可执行；按原录制时间轴 1× 回放，夹爪时刻同步；关节轨迹在原限速内平滑，最大目标偏差 3°。仅首点衔接和末尾开爪另计时间。历史 IMU / 按钮不重新解释或执行。</p>
      <p v-if="!powered" class="amber">当前为虚拟或无动力执行端，仅可查看。实体回放不会自动切换来源、使能 PWM 或初始化。</p>
      <p v-if="problem" class="amber">{{ problem }}</p>
      <p>已选记录：<strong>{{ record?.name ?? '未选择' }}</strong></p>
      <div class="physical-replay-actions"><button class="button secondary" :disabled="!mayPreflight" @click="execute('preflight')">1 · 预检派生轨迹</button><button class="button secondary" :disabled="disabled || !session.canUpload(record)" @click="execute('upload')">2 · 整段上传并验证</button><button class="button primary" :disabled="disabled || !session.canStart(record)" @click="execute('start')">3 · 明确开始 1× 单次</button></div>
      <p v-if="session.busy" role="status">正在处理明确请求；停止入口始终可用。请勿依据 ACK 判断已到位。</p>
      <p v-if="error" class="amber" role="alert">{{ error }}</p><p v-if="message" role="status">{{ message }}</p>
      <dl v-if="plan" class="physical-plan"><div><dt>保存目标点 / 曲线节点</dt><dd>{{ plan.source_knots }} / {{ plan.knot_count }}（另含当前目标起点）</dd></div><div><dt>原记录 / 姿态执行 / 含释放预计</dt><dd>{{ seconds(plan.source_duration_ms) }} / {{ seconds(plan.motion_duration_ms) }} / {{ seconds(plan.estimated_duration_ms) }}</dd></div><div><dt>首点衔接 / 夹爪事件</dt><dd>{{ seconds(plan.entry_duration_ms) }} / {{ plan.event_count }}</dd></div><div><dt>轨迹身份</dt><dd><code>{{ plan.trajectory_id }}</code></dd></div><div><dt>配置 / 原记录摘要 / 执行包摘要</dt><dd><code>{{ plan.profile_hash }}</code><br><code>{{ plan.source_sha256 }}</code><br><code>{{ plan.payload_sha256 }}</code></dd></div></dl>
      <ul v-if="plan?.changes.length"><li v-for="change in plan.changes" :key="change">{{ change }}</li></ul>
      <div class="physical-replay-state" role="status"><strong>{{ physicalPhaseLabel(replay) }}</strong><span>{{ seconds(replay?.elapsed_ms) }} / {{ seconds(replay?.duration_ms) }}</span><progress :value="replay?.progress ?? 0" max="1"></progress><span>来源 {{ replay?.record_id ?? '—' }} · run {{ replay?.run_id ?? '—' }}</span><span v-if="replay?.reason">原因：{{ replay.reason }}</span></div>
      <ul class="physical-replay-blockers"><li v-for="blocker in replay?.blockers ?? []" :key="blocker">{{ blocker }}</li></ul>
      <p>腕端必须在线，仅作停止联锁：任一新 A / B 点击或无线失联均中止并请求开爪。每次闭合最多 30 秒真实时间；到期强制打开时姿态可继续。结束需成功提交软件打开目标后才“软件完成”，无实体位置反馈。</p>
      <div class="physical-run-heading"><strong>实体执行日志</strong><button class="text-button" @click="loadRuns">只读刷新日志</button></div><p v-if="logError" class="amber">{{ logError }}</p>
      <ul class="physical-run-list"><li v-for="run in runs.slice(0, 10)" :key="run.run_id"><span>{{ runLabels[run.status] ?? run.status }} · {{ run.reason ?? '—' }}</span><code>{{ run.run_id }}</code><small>源记录 {{ run.record_id }}</small><button class="text-button" @click="loadRun(run.run_id)">只读查看事件与最终状态</button></li></ul>
      <div v-if="selectedRun"><strong>{{ runLabels[selectedRun.status] ?? selectedRun.status }} · {{ selectedRun.reason ?? '—' }}</strong><p>最终已知软件状态{{ selectedRun.final_state ? '已保存，仍无实体位置反馈' : '未确认，不能推断开爪完成' }}。</p><ul><li v-for="(event, i) in selectedRun.events ?? []" :key="i">{{ String(event.message ?? event.code ?? '事件') }}</li></ul></div>
    </div>
  </section>
</template>
