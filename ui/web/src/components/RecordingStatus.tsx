import { TeleopStatusPanel } from "./TeleopStatusPanel";
import type { EpisodeLifecycleMessage, EpisodeStatusMessage, TeleopStatusMessage } from "../lib/protocol";
import "./recording-status.css";

import { recordingSummary } from "../lib/recording-status";

export function RecordingStatus({connected, episode, lifecycle, keyboardHint, teleopStatus = [], compact = false}: {
  compact?: boolean;
  connected: boolean; episode: EpisodeStatusMessage | null; lifecycle: EpisodeLifecycleMessage | null; keyboardHint?: string; teleopStatus?: TeleopStatusMessage[];
}) {
  const summary = recordingSummary(connected, episode, lifecycle);
  if (compact) return <section className={`collect-status collect-status--${summary.state}`} aria-label="录制状态与保存结果">
    <div className="collect-status__line">
      <strong role="status">{summary.title}</strong>
      <span>本段时长 <b>{summary.elapsed}</b></span>
      <span>已保存 <b>{connected && episode ? episode.episode_count : "—"}</b> 集</span>
    </div>
    <TeleopStatusPanel compact groups={teleopStatus} connected={connected} />
    {(lifecycle || !connected) && <div className="collect-receipt" role="status">{summary.receipt}</div>}
    <details className="collect-operation"><summary>录制操作说明</summary>
      <p>{summary.hint}</p><p>{keyboardHint}</p>
    </details>
  </section>;
  return <section className={`recording-status recording-status--${summary.state}`} aria-label="录制状态与保存结果">
    <div className="recording-status__headline">
      <div role="status" aria-live="polite"><span className="recording-status__dot" aria-hidden="true" /> <strong>{summary.title}</strong></div>
      <span className="recording-status__timer">本段时长 <b>{summary.elapsed}</b></span>
    </div>
    <TeleopStatusPanel groups={teleopStatus} connected={connected} />
    <p>{summary.hint}</p>
    <div className="recording-status__steps">开始录制 → 结束录制 → 确认保存 → 等待保存成功 ｜ 录制中／待确认时可丢弃</div>
    {keyboardHint && <p>{keyboardHint}</p>}
    <div className="recording-status__receipt" role="status" aria-live="polite">{summary.receipt}</div>
    <small>“待机”不等于已保存。刷新或重新连接后，历史回执请在采集日志或数据目录核对。</small>
  </section>;
}
