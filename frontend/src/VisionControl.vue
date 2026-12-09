<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import { request } from './api'
import { canChangeGripperSource, cvEnableBlockers, gestureLabel, visionStatusLabels } from './visionPresentation'
import type { Telemetry, VisionParameters } from './types'
const props = defineProps<{
  state: Telemetry | null; fresh: boolean; history: boolean; busy: boolean
  managementPayload: () => ({ manager_token: string } & Record<string, unknown>) | null
}>()
const stopping = ref(false)
const pending = ref(false), error = ref(''), message = ref('')
const vision = computed(() => props.state?.vision)
const source = computed(() => vision.value?.source ?? 'CV')
const selectedSource = ref<'CV' | 'B'>('CV')
const locked = computed(() => props.busy || pending.value || !props.fresh || props.history)
const sourceAllowed = computed(() => !locked.value && canChangeGripperSource(props.state, props.fresh, props.history))
const enableBlockers = computed(() => cvEnableBlockers(props.state, props.fresh, props.history, !!props.managementPayload()))
const enableAllowed = computed(() => !locked.value && !stopping.value && !vision.value?.enabled && enableBlockers.value.length === 0)
const status = computed(() => !props.fresh ? '等待服务新鲜遥测' : !vision.value ? '当前服务未提供 CV 通道' : visionStatusLabels[vision.value.status])
const defaults: VisionParameters = { tau_ms: 150, threshold: .85, confirm_ms: 800, min_samples: 8, max_gap_ms: 250, fresh_ms: 1000 }
const parameters = ref<VisionParameters>({ ...defaults })
const configAllowed = computed(() => !locked.value && !!vision.value && !vision.value.enabled && !props.state?.recording.active && !props.state?.replay.active && !props.state?.physical_replay?.active)
watch(() => vision.value?.source, (s) => { if (s) selectedSource.value = s }, { immediate: true })
watch(() => JSON.stringify(vision.value?.parameters), () => { if (vision.value?.parameters) parameters.value = { ...vision.value.parameters } }, { immediate: true })
const pct = (v: number | undefined) => v == null ? '—' : `${(v * 100).toFixed(1)}%`
async function action(path: string, payload: Record<string, unknown>, success: string, method?: 'PATCH') {
  if (locked.value) return
  pending.value = true; error.value = ''; message.value = ''
  try { await request(path, { ...props.managementPayload(), ...payload }, method); message.value = success }
  catch (cause) { error.value = cause instanceof Error ? cause.message : '请求失败' }
  finally { pending.value = false }
}
function changeSource() { void action('/api/gripper/source', { source: selectedSource.value }, '已请求切换来源，请以执行端状态为准。') }
function enable() { void action('/api/vision/enable', {}, 'CV 已请求启用；先保持张手完成准备。') }
async function disable() {
  // Revocation must stay available during a pending enable, stale telemetry or history.
  stopping.value = true; error.value = ''; message.value = ''
  try { await request('/api/vision/disable', {}); message.value = '已请求停用 CV 并打开夹爪。' }
  catch (cause) { error.value = cause instanceof Error ? cause.message : '停用失败' }
  finally { stopping.value = false }
}
function save() { void action('/api/vision/config', { parameters: { ...parameters.value } }, '稳定参数已更新，确认过程已清空。', 'PATCH') }
</script>

<template>
  <section class="vision-control" aria-label="视觉夹爪控制">
    <div class="vision-title"><strong>夹爪控制来源</strong><span :class="{ ready: fresh && vision?.enabled }">{{ status }}</span></div>
    <div class="vision-source">
      <select v-model="selectedSource" aria-label="夹爪控制来源" :disabled="!sourceAllowed || !vision"><option value="CV">CV · 稳定手势</option><option value="B">B · 按住夹紧</option></select>
      <button class="button secondary" :disabled="!sourceAllowed || !vision || selectedSource === source" @click="changeSource">切换</button>
    </div>
    <p v-if="!sourceAllowed" class="vision-help">切换前先停止控制、停用 CV，等待软件夹爪打开，并结束录制或回放。</p>
    <p v-if="vision && !vision.supported" class="vision-warning">CV 不支持：当前执行端未声明视觉夹爪能力。请更新 robot 固件，或停止后手动选择 B。</p>
    <template v-if="source === 'CV'">
      <div class="vision-actions"><button class="button primary" :disabled="!enableAllowed" @click="enable">启用 CV</button><button class="button secondary" :disabled="stopping" @click="disable">{{ stopping ? '停用中…' : '停用并开爪' }}</button></div>
      <div v-if="!vision?.enabled && enableBlockers.length" class="vision-warning" role="status"><strong>启用前还需完成：</strong><div v-for="reason in enableBlockers" :key="reason">• {{ reason }}</div></div>
      <p class="vision-help">点击上方打开摄像头识别 → 完成系统连接和初始化 → 启用 CV → 稳定张手 → 握拳控制。右手持续放在绿框内；二分类暂不检测有手／无手。</p>
      <p v-if="vision?.reason" class="vision-warning">{{ vision.reason }}</p>
      <dl class="vision-status"><div><dt>识别数据</dt><dd>{{ fresh && vision?.fresh ? '新鲜' : '无新鲜结果' }}</dd></div><div><dt>准备门槛</dt><dd>{{ vision?.ready ? '已准备' : '等待稳定张手及软件开爪到位' }}</dd></div><div><dt>已确认手势</dt><dd>{{ gestureLabel(vision?.confirmed) }}</dd></div><div><dt>执行端软件状态</dt><dd>{{ state?.gripper?.state ?? '等待回传' }}</dd></div></dl>
      <div class="vision-probabilities"><div class="vision-prob-head"><span>手势</span><span>原始</span><span>平滑</span></div><div v-for="name in (['open', 'closed'] as const)" :key="name"><span>{{ gestureLabel(name) }}</span><b>{{ pct(vision?.raw?.[name]) }}</b><b>{{ pct(vision?.smoothed?.[name]) }}</b></div></div>
      <div class="vision-confirm"><label for="vision-confirmation">{{ vision?.candidate ? gestureLabel(vision.candidate) + '确认中' : '等待持续达标' }}<span>{{ ((vision?.progress ?? 0) * 100).toFixed(0) }}%</span></label><progress id="vision-confirmation" :value="vision?.progress ?? 0" max="1"></progress></div>
      <p class="vision-help">{{ vision?.parameters.confirm_ms ?? 800 }} ms 连续确认，至少 {{ vision?.parameters.min_samples ?? 8 }} 个新样本。分数短暂波动保持已确认状态。每次闭合最多 30 秒；失联 1 秒请求松开并撤销使能。</p>
      <small class="vision-model">模型 {{ vision?.model_id ?? '等待识别连接' }}</small>
      <details class="vision-settings"><summary>稳定参数 · 停用 CV 后修改</summary><form @submit.prevent="save"><fieldset :disabled="!configAllowed"><label>平滑时间 ms<input v-model.number="parameters.tau_ms" type="number" min="10" max="2000" required></label><label>确认概率 0–1<input v-model.number="parameters.threshold" type="number" min="0.51" max="1" step="0.01" required></label><label>持续时间 ms<input v-model.number="parameters.confirm_ms" type="number" min="200" max="10000" required></label><label>最少新样本<input v-model.number="parameters.min_samples" type="number" min="2" max="150" step="1" required></label><label>样本间隔上限 ms<input v-model.number="parameters.max_gap_ms" type="number" min="50" max="250" required></label><label>失联期限 ms<input v-model.number="parameters.fresh_ms" type="number" min="100" max="1000" required></label><button type="submit" class="button secondary">保存并重置确认</button></fieldset></form></details>
    </template>
    <p v-else class="vision-help">按住 B 夹紧，松开 B 打开。切入 B 后先释放再按下；连续夹持最多 30 秒。CV 此时不控制夹爪。</p>
    <p v-if="error" class="vision-warning" role="alert">{{ error }}</p><p v-if="message" class="vision-help" role="status">{{ message }}</p>
  </section>
</template>

<style scoped>
.vision-control{margin:12px 18px 16px;padding:13px 10px;border:1px solid #294752;border-radius:5px;background:#0e222c;min-width:0;font-size:10px;color:#a9c9d6;grid-column:1/-1}
.vision-title{display:flex;gap:10px;justify-content:space-between;flex-wrap:wrap;line-height:1.6}.vision-title strong{font-weight:500;color:#d1e3eb}.vision-title>span{color:#d3bb83}.vision-title>span.ready{color:#76dcc2}
.vision-source,.vision-actions{display:flex;gap:8px;margin:12px 0}.vision-source select{min-width:0;flex:1;background:#0a1c26;border:1px solid #36505d;border-radius:4px;color:#bed7e0;padding:7px;font:inherit}.vision-control .button{min-height:32px;font-size:10px;white-space:normal;line-height:1.5}.vision-actions .button{flex:1}.vision-help,.vision-warning{font-size:9px;line-height:1.8;margin:9px 0;color:#8da6b4;overflow-wrap:anywhere}.vision-warning{color:#e8bc89}
.vision-status{margin:10px 0!important;font-size:9px!important}.vision-status>div{display:flex;justify-content:space-between;gap:10px;padding:5px 0}.vision-status dt{color:#7f9da9}.vision-status dd{margin:0;text-align:right;color:#c0d9e3}
.vision-probabilities{margin-top:12px}.vision-probabilities>div{display:grid;grid-template-columns:1fr 1fr 1fr;gap:5px;padding:5px 0;border-top:1px solid #223d4b;font-size:10px}.vision-probabilities b{font-family:monospace;font-weight:400;text-align:right}.vision-prob-head span:not(:first-child){text-align:right}.vision-prob-head{font-size:9px!important;color:#7395a6}
.vision-confirm{margin-top:12px}.vision-confirm label{display:flex;justify-content:space-between;gap:8px;font-size:9px}.vision-confirm progress{display:block;width:100%;height:6px;margin-top:7px;accent-color:#68d7c1}.vision-model{display:block;overflow-wrap:anywhere;font-size:8px;color:#6f94a6}
.vision-settings{margin-top:12px;border-top:1px solid #223d4b;padding-top:10px}.vision-settings summary{cursor:pointer;line-height:1.6;font-size:9px}.vision-settings fieldset{min-width:0;border:0;padding:10px 0 0;margin:0}.vision-settings label{display:flex;justify-content:space-between;align-items:center;gap:8px;margin:8px 0;font-size:9px}.vision-settings input{min-width:0;width:75px;background:#0a1c26;border:1px solid #36505d;border-radius:3px;padding:5px;color:#bed7e0;font:inherit}.vision-settings .button{width:100%;margin-top:7px}
@media(max-width:650px){.vision-control{margin-inline:12px}}
</style>
