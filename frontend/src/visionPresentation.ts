import type { Telemetry } from './types.ts'

export const gestureLabel = (value: string | null | undefined) => value === 'open' ? '张手' : value === 'closed' ? '握拳' : '尚未确认'
export const visionStatusLabels: Record<string, string> = {
  DISABLED: 'CV 未启用', WAITING_OPEN: '等待稳定张手', CONFIRMING: '手势确认中',
  CONFIRMED: '手势已确认', DISCONNECTED: '识别已断开', TIMEOUT: '闭合超时 · 待重新准备', UNSUPPORTED: 'CV 不支持',
}
/** Source changes are deliberate: stopped, software claw open, no history operations. */
export function canChangeGripperSource(state: Telemetry | null, fresh: boolean, history = false): boolean {
  const g = state?.gripper
  return !!state && fresh && !history && !state.control.enabled && !state.control.armed &&
    !state.vision?.enabled && !state.physical_replay?.active && !state.recording.active && !state.replay.active && !!g &&
    g.state === 'OPEN_READY' && g.requested_open_ratio >= 0.999 &&
    g.output_open_ratio !== null && g.output_open_ratio >= 0.999
}

/** Explain the same prerequisites used by the CV enable button. */
export function cvEnableBlockers(state: Telemetry | null, fresh: boolean, history: boolean, managed: boolean): string[] {
  if (!fresh || !state) return ['等待网页连接后端并收到有效遥测。']
  if (history) return ['先退出历史回放页面。']
  const v = state.vision
  if (!v) return ['当前后端没有 CV 通道，请更新服务。']
  if (v.enabled) return []
  const reasons: string[] = []
  if (v.source !== 'CV') reasons.push('先停止控制，将夹爪来源切换为 CV，再初始化。')
  if (!v.supported) reasons.push('当前固件不支持 CV，请更新 robot 固件。')
  if (!v.fresh) reasons.push('识别窗口没有新结果：点击本页「打开摄像头识别」，等待画面及识别数据。')
  if (state.control.fault) reasons.push(`执行端故障：${state.control.fault}，先恢复硬件状态。`)
  if (!state.control.enabled) reasons.push('尚未初始化成功：先「准备当前执行端」，放稳 IMU 并松开 A/B，再点「直接初始化并观察」。')
  if (state.replay.active || state.physical_replay?.active) reasons.push('先停止回放。')
  if (!managed) reasons.push('本页面没有管理会话：重新点「准备当前执行端」，然后初始化；操作期间不要刷新页面。')
  return reasons
}
