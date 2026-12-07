import { useEffect, useState, type ReactNode } from "react";
import type { EpisodeLifecycleMessage, EpisodeStatusMessage, TeleopStatusMessage } from "../lib/protocol";
import { episodeName, formatElapsed } from "../lib/recording-status";
import type { EpisodeKeyBindings } from "../lib/runtime-config";
import { teleopReadiness, type TeleopReadiness } from "../lib/teleop-status";
import "./collect-hud.css";

type HudState = "unknown" | "idle" | "recording" | "pending";

const TITLES: Record<HudState, string> = {
  unknown: "未连接",
  idle: "待机",
  recording: "正在录制",
  pending: "待确认保存",
};

const STEPS = ["待机", "录制中", "待确认", "保存"];

function Key({ children, hint, keyboard }: { children: ReactNode; hint: string; keyboard: string }) {
  return (
    <kbd className="hud-key" title={hint}>
      {children}
      <small aria-label={`键盘 ${keyboard}`}>{keyboard}</small>
    </kbd>
  );
}

function nextStep(state: HudState, connected: boolean, readiness: TeleopReadiness, keys: EpisodeKeyBindings): ReactNode {
  const trigger = (
    <Key keyboard={keys.triggerKey.toUpperCase()}
      hint={`手柄按控制组配置的录制键；电脑键盘按 ${keys.triggerKey.toUpperCase()}`}>录制键</Key>
  );
  const abort = (
    <Key keyboard={keys.abortKey.toUpperCase()}
      hint={`手柄按控制组配置的丢弃键；电脑键盘按 ${keys.abortKey.toUpperCase()}`}>丢弃键</Key>
  );
  if (state === "unknown") {
    return connected
      ? <>正在等待采集服务同步当前状态…</>
      : <>采集服务未连接，暂时无法确认录制与保存状态</>;
  }
  if (state === "recording") return <>按 {trigger} 结束本条<span className="hud-sep" />{abort} 放弃</>;
  if (state === "pending") return <>按 {trigger} 确认保存<span className="hud-sep" />{abort} 放弃本条</>;
  switch (readiness.level) {
    case "stale": return <>机械臂状态超时，请先检查采集服务</>;
    case "switching": return <>机械臂正在切换模式，请稍候</>;
    case "blocked":
      return readiness.canToggle
        ? <>先按手柄 <kbd className="hud-key">模式键</kbd> 让双臂进入跟随，再开始录制</>
        : <>等待机械臂就绪（回零或切换完成后可操作）</>;
    default: return <>按 {trigger} 开始录制</>;
  }
}

function receiptOf(
  lifecycle: EpisodeLifecycleMessage | null,
  nextIndex: number | null,
): { tone: string; text: string; title?: string } {
  if (!lifecycle) return { tone: "muted", text: "本次连接暂无保存记录" };
  switch (lifecycle.type) {
    case "episode_stored": {
      const index = lifecycle.dataset_episode_index;
      const text = index === undefined ? "已保存" : `已保存 ${episodeName(index)}`;
      return { tone: "ok", text, title: lifecycle.output_path };
    }
    case "episode_discarded":
      return {
        tone: "muted",
        text:
          nextIndex === null
            ? "已丢弃本条录制"
            : `已丢弃本条录制 · 下一条仍为 ${episodeName(nextIndex)}`,
      };
    case "episode_undone": {
      const target = episodeName(lifecycle.dataset_episode_index);
      return {
        tone: "muted",
        text: `已撤销 ${target} · 下一条仍为 ${target}`,
      };
    }
    default:
      return {
        tone: "saving",
        text: nextIndex === null ? "正在写入…" : `正在写入 ${episodeName(nextIndex)}…`,
        title: "已提交保存，看到“已保存”才算完成",
      };
  }
}

export function CollectHud({ connected, episode, lifecycle, teleopStatus, keyBindings }: {
  connected: boolean;
  episode: EpisodeStatusMessage | null;
  lifecycle: EpisodeLifecycleMessage | null;
  teleopStatus: TeleopStatusMessage[];
  keyBindings: EpisodeKeyBindings;
}) {
  const [now, setNow] = useState(Date.now);
  useEffect(() => {
    const timer = window.setInterval(() => setNow(Date.now()), 250);
    return () => window.clearInterval(timer);
  }, []);

  const live = connected ? episode : null;
  const state: HudState = live?.state ?? "unknown";
  const readiness = teleopReadiness(teleopStatus, connected, now);
  const event = connected ? lifecycle : null;
  const saving = state === "idle" && (event?.type === "episode_kept" || event?.type === "episode_ready");
  const step = state === "recording" ? 1 : state === "pending" ? 2 : saving ? 3 : state === "idle" ? 0 : -1;
  const receipt = receiptOf(event, live ? live.episode_count : null);
  const stateTitle = state === "unknown" && connected ? "等待状态" : TITLES[state];

  return (
    <section className={`hud hud--${state}`} aria-label="录制状态与保存结果">
      <div className="hud__main">
        <div className="hud__state">
          <span className="hud__dot" aria-hidden="true" />
          <strong role="status" aria-live="polite">{stateTitle}</strong>
          <span className="hud__timer" aria-label="本段时长">
            {live && state !== "idle" ? formatElapsed(live.elapsed_ms) : "--:--.-"}
          </span>
        </div>

        <div className="hud__guide">
          <p className="hud__next">{nextStep(state, connected, readiness, keyBindings)}</p>
          <ol className="hud__steps" aria-label="录制流程">
            {STEPS.map((label, index) => (
              <li key={label} data-state={index < step ? "done" : index === step ? "current" : "todo"}>
                {index === 3 && saving ? "保存中" : label}
              </li>
            ))}
          </ol>
        </div>

        <div className="hud__count">
          <b>{live ? live.episode_count : "—"}</b>
          <span>数据集已保存</span>
          {live && (
            <span className="hud__next-id">
              {state === "idle" && !saving ? "下一条" : "当前"} {episodeName(live.episode_count)}
            </span>
          )}
        </div>
      </div>

      <div className="hud__meta">
        <div className={`hud__ready hud__ready--${readiness.level}`} aria-label="机械臂录制条件">
          <strong>{readiness.label}</strong>
          {readiness.sides.map(side => (
            <span key={side.side} className="hud__side" data-ok={side.ok}>
              {side.side}<em>{side.text}</em>
            </span>
          ))}
        </div>
        {connected && (
          <div className={`hud__receipt hud__receipt--${receipt.tone}`} role="status" title={receipt.title}>
            {receipt.text}
          </div>
        )}
      </div>
    </section>
  );
}
