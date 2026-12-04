import type { TeleopStatusMessage } from "./protocol";

const MODES: Record<string, string> = {
  disabled: "Disabled · 失能", enabled: "Enabled · 已使能", "free-drive": "FreeDrive · 自由拖动",
  "command-following": "CommandFollowing · 命令跟随", identifying: "Identifying · 辨识", park: "Park · 回零中",
};
const BLOCKERS: Record<string, string> = {
  member_feedback_missing: "设备模式反馈缺失或超时",
  awaiting_member_reports: "等待设备模式反馈", mode_switch_in_progress: "等待模式切换完成",
  not_command_following: "控制组尚未进入命令跟随", controller_or_route_unhealthy: "手柄输入或遥操路由未就绪／已超时",
  disabled_settling: "失能稳定等待中",
};
function memberLabel(id: string) {
  return id.replace(/^piper_left\//, "左侧 / ").replace(/^piper_right\//, "右侧 / ")
    .replace(/\/ arm$/, "/ 机械臂").replace(/\/ gripper$/, "/ 夹爪");
}
export function teleopSummary(groups: TeleopStatusMessage[], connected: boolean, now: number) {
  if (!connected || groups.length === 0) return [{id:"unknown", ready:false, stale:true, expiresAt:0,
    title:"机械臂状态未知 · 等待实时反馈", members:["左臂：未知", "右臂：未知"],
    hint:"启动采集服务后显示真实模式。未收到模式与许可反馈前，不能判断是否满足录制条件。", toggle:""}];
  return groups.map(group => {
    const age = now - group.timestamp_us / 1000;
    const stale = age > 1500 || age < -1000;
    const ready = !stale && group.phase === "stable" && group.following_permitted
      && group.members.every(member => member.mode === "command-following");
    const title = stale ? "机械臂状态已过期 · 无法确认跟随许可" : ready ? "跟随许可就绪 · 待机时可开始录制"
      : group.phase === "switching" ? `正在切换到 ${MODES[group.target_mode || ""] || "目标模式"}`
      : "跟随许可未就绪 · 不能开始新录制";
    const members = group.members.map(member => `${memberLabel(member.id)}：${stale ? "未知（反馈超时）" : MODES[member.mode || ""] || "等待反馈"}`);
    const hint = stale ? "状态超过 1.5 秒未更新，请检查服务连接。"
      : ready ? "机械臂和夹爪均已确认命令跟随，控制组许可有效。按录制键后仍以“正在录制”为准。"
      : group.blockers.map(reason => BLOCKERS[reason] || reason).join("；") || "等待控制组授予跟随许可";
    const toggle = stale ? "" : group.toggle_disabled_following
      ? `${group.can_toggle ? "模式键可用" : "模式键暂未就绪"}：Disabled ↔ CommandFollowing；当前配置不使用重力补偿。`
      : `${group.can_toggle ? "模式键可用" : "模式键暂未就绪"}：FreeDrive ↔ CommandFollowing（自由拖动的具体实现取决于驱动）。`;
    return {id:group.group_id, ready, stale, expiresAt:group.timestamp_us / 1000 + 1500, title, members, hint, toggle};
  });
}
export type TeleopSummary = ReturnType<typeof teleopSummary>;

/** Plain-language mode names for the compact collection HUD. */
const PLAIN_MODES: Record<string, string> = {
  disabled: "未使能", enabled: "已使能", "free-drive": "自由拖动",
  "command-following": "跟随中", identifying: "辨识中", park: "回零中",
};
const PLAIN_BLOCKERS: Record<string, string> = {
  member_feedback_missing: "设备反馈超时", awaiting_member_reports: "等待设备反馈",
  mode_switch_in_progress: "模式切换中", not_command_following: "机械臂未进入跟随",
  controller_or_route_unhealthy: "手柄或遥操链路未就绪", disabled_settling: "失能稳定中",
};

export type ReadinessLevel = "ready" | "blocked" | "switching" | "stale" | "unknown";
export interface SideReadiness { side: string; ok: boolean; text: string }
export interface TeleopReadiness {
  level: ReadinessLevel;
  /** Short headline, e.g. "可以录制" / "未就绪 · 机械臂未进入跟随". */
  label: string;
  /** One chip per physical side (arm + gripper merged). */
  sides: SideReadiness[];
  /** True when the mode key is currently able to toggle following. */
  canToggle: boolean;
}

function sideOf(id: string): {side: string; part: string} {
  const [prefix, part = ""] = id.split("/");
  const side = /left/i.test(prefix) ? "左侧" : /right/i.test(prefix) ? "右侧" : prefix;
  const partLabel = /gripper/i.test(part) ? "夹爪" : /arm/i.test(part) ? "臂" : part;
  return {side, part: partLabel};
}

export function teleopReadiness(groups: TeleopStatusMessage[], connected: boolean, now: number): TeleopReadiness {
  if (!connected || groups.length === 0) {
    return {level: "unknown", label: "机械臂状态未知", sides: [], canToggle: false};
  }
  const bySide = new Map<string, {part: string; mode: string | null; stale: boolean}[]>();
  let stale = false, switching = false, allReady = true, canToggle = false;
  const blockers: string[] = [];
  for (const group of groups) {
    const age = now - group.timestamp_us / 1000;
    const groupStale = age > 1500 || age < -1000;
    stale ||= groupStale;
    switching ||= group.phase === "switching";
    canToggle ||= group.can_toggle && !groupStale;
    const ready = !groupStale && group.phase === "stable" && group.following_permitted
      && group.members.every(member => member.mode === "command-following");
    allReady &&= ready;
    if (!ready && !groupStale) blockers.push(...group.blockers);
    for (const member of group.members) {
      const {side, part} = sideOf(member.id);
      const list = bySide.get(side) ?? [];
      list.push({part, mode: member.mode, stale: groupStale});
      bySide.set(side, list);
    }
  }
  const sides = [...bySide.entries()].map(([side, members]) => {
    if (members.some(member => member.stale)) return {side, ok: false, text: "反馈超时"};
    const modes = [...new Set(members.map(member => member.mode))];
    const ok = modes.length === 1 && modes[0] === "command-following";
    const text = modes.length === 1
      ? PLAIN_MODES[modes[0] ?? ""] ?? "等待反馈"
      : members.map(member => `${member.part}${PLAIN_MODES[member.mode ?? ""] ?? "等待反馈"}`).join(" · ");
    return {side, ok, text};
  });
  if (stale) return {level: "stale", label: "机械臂状态超时", sides, canToggle};
  if (allReady) return {level: "ready", label: "可以录制", sides, canToggle};
  if (switching) return {level: "switching", label: "模式切换中", sides, canToggle};
  const reason = blockers.map(item => PLAIN_BLOCKERS[item] ?? item)[0] ?? "等待跟随许可";
  return {level: "blocked", label: `未就绪 · ${reason}`, sides, canToggle};
}
