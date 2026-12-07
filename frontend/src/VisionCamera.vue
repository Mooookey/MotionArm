<script setup lang="ts">
import { onMounted, onBeforeUnmount, ref } from 'vue'
import { request } from './api'
interface ClientStatus { running: boolean; state: string; message: string; preview: boolean; inference_ms?: number | null; sample_age_ms?: number | null }
const client = ref<ClientStatus | null>(null), pending = ref(false), ending = ref(false)
const error = ref(''), image = ref(''), imageReady = ref(false)
let alive = true, timer: ReturnType<typeof setTimeout> | undefined, epoch = 0
let frameTimer: ReturnType<typeof setTimeout> | undefined, frameAbort: AbortController | undefined
let imageUrl = '', frameEpoch = 0
const transferMs = ref<number | null>(null)
const frameAspect = ref('16 / 9')
function frameLoaded(event: Event) {
  const element = event.target as HTMLImageElement
  if (element.naturalWidth && element.naturalHeight) {
    frameAspect.value = `${element.naturalWidth} / ${element.naturalHeight}`
  }
  imageReady.value = true
}
function clearFrame() {
  ++frameEpoch; frameAbort?.abort()
  image.value = ''; imageReady.value = false
  if (imageUrl) URL.revokeObjectURL(imageUrl)
  imageUrl = ''
}
async function nextFrame() {
  const attempt = frameEpoch
  try {
    if (!client.value?.running || !client.value.preview || document.hidden) return
    frameAbort = new AbortController()
    const started = performance.now()
    const response = await fetch('/api/vision/client/preview', {cache:'no-store', signal:frameAbort.signal})
    if (response.status !== 200) { imageReady.value = false; return }
    const blob = await response.blob()
    if (!alive || attempt !== frameEpoch) return
    // Exactly one request at a time: slow frames cannot form a backlog.
    const url = URL.createObjectURL(blob)
    const old = imageUrl
    imageUrl = url; image.value = url; transferMs.value = Math.round(performance.now()-started)
    if (old) URL.revokeObjectURL(old)
  } catch { if (alive && attempt === frameEpoch) imageReady.value = false }
  finally { if (alive) frameTimer = setTimeout(nextFrame, 50) }
}
async function poll() {
  try {
    const status = await request<ClientStatus>('/api/vision/client')
    if (!alive) return
    client.value = status
    if (!status.preview && image.value) clearFrame()
  } catch { if (alive) clearFrame() }
  finally { if (alive) timer = setTimeout(poll, 400) }
}
async function start() {
  const attempt = ++epoch
  pending.value = true; error.value = ''
  try {
    const status = await request<ClientStatus>('/api/vision/client/start', {})
    if (attempt === epoch) client.value = status
  } catch (cause) { if (attempt === epoch) error.value = cause instanceof Error ? cause.message : '启动失败' }
  finally { if (attempt === epoch) pending.value = false }
}
async function end() {
  ++epoch; pending.value = false; ending.value = true; error.value = ''
  try {
    client.value = await request<ClientStatus>('/api/vision/client/stop', {})
    clearFrame()
  } catch (cause) { error.value = cause instanceof Error ? cause.message : '结束失败，请使用顶部停止按钮' }
  finally { ending.value = false }
}
onMounted(() => { void poll(); void nextFrame() })
onBeforeUnmount(() => { alive = false; clearFrame(); if (timer) clearTimeout(timer); if (frameTimer) clearTimeout(frameTimer) })
</script>
<template>
  <section class="vision-camera panel" aria-label="实时手势摄像头">
    <div class="camera-heading"><div><h2>实时手势摄像头</h2><p>右手放在绿框内 · 张手打开，握拳闭合</p></div><span>{{ client?.running ? '摄像头运行中' : '摄像头已关闭' }}</span></div>
    <div class="camera-buttons">
      <button class="button secondary" :disabled="pending || ending || client?.running" @click="start">{{ pending ? '启动中…' : client?.running ? '识别运行中' : '打开摄像头识别' }}</button>
      <button class="button secondary camera-end" :disabled="ending" @click="end">{{ ending ? '正在结束…' : '结束识别并开爪' }}</button>
    </div>
    <div class="camera-frame" :style="{ aspectRatio: frameAspect }">
      <img v-if="image" :src="image" alt="实时摄像头画面，绿框为手势识别区域" @load="frameLoaded" @error="imageReady = false">
      <span v-if="!imageReady">{{ client?.message ?? '点击上方按钮，在本页打开摄像头' }}</span>
    </div>
    <div class="camera-metrics"><span>推理 {{ client?.inference_ms == null ? '—' : Math.round(client.inference_ms) + ' ms' }}</span><span>样本年龄 {{ client?.sample_age_ms == null ? '—' : Math.round(client.sample_age_ms) + ' ms' }}</span><span>预览传输 {{ transferMs == null ? '—' : transferMs + ' ms' }}</span><span>稳定确认 800 ms</span></div>
    <p role="status">{{ client?.message ?? '识别未启动' }}</p>
    <p v-if="error" class="camera-error" role="alert">{{ error }}</p>
    <small>摄像头启动不使能机械臂；结束识别请求开爪，承重关节继续保持。切换页面不自动结束识别。</small>
  </section>
</template>
<style scoped>
.camera-heading{display:flex;justify-content:space-between;align-items:center;gap:12px;margin-bottom:12px}.camera-heading h2{margin:0;font-size:15px;color:#d1e3eb}.camera-heading p{margin:6px 0 0}.camera-heading>span{font-size:11px;color:#89baae}.camera-metrics{display:flex;flex-wrap:wrap;gap:10px 22px;margin-top:12px;font-size:11px;color:#9ebdca}

.vision-camera{margin:0;padding:16px;border:1px solid #294752;border-radius:5px;background:#0a1c26}
.camera-buttons{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:10px}.camera-buttons button{flex:1;font-size:10px;min-height:34px}.camera-end{border-color:#856345;color:#edc79e}
.camera-frame{position:relative;aspect-ratio:16/9;background:#07131a;display:grid;place-items:center;overflow:hidden;border-radius:4px;color:#92aebb;font-size:10px;text-align:center}.camera-frame img{position:absolute;inset:0;display:block;width:100%;height:100%;object-fit:contain}.camera-frame span{position:absolute;padding:16px}
p,small{font-size:10px;line-height:1.7;overflow-wrap:anywhere}small{color:#8da6b4}.camera-error{color:#e8bc89}
</style>
