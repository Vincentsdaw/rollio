"""One operator-started PiPER RTC or synchronous trial, or a summary of previous trials."""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "output/infer_logs/rtc_compare"
CLIENT = ROOT / "scripts/run_piper_pi05_rtc_client.py"
DEFAULT_TASK = ROOT / "config/piper-pi05-book-cup.json"
RTC_STEPS = (8, 4, 1)
SYNC_STEPS = (*RTC_STEPS, 30, 40)
WATER_PROFILES = ("ww-water-h50", "ww-water-h50-trimmed")
FAST_C2_ACCELERATION = 6.0
FAST_C2_GRIPPER_SPEED = 0.45
FAST_C2_GRIPPER_ACCELERATION = 3.5
FAST_C2_SMOOTH_MAX_RAD = 0.015


def load_task(path):
    task = json.loads(path.read_text(encoding="utf-8"))
    if (not isinstance(task, dict) or set(task) - {"profile"} != {"policy_url", "exp_name", "prompt", "checkpoint_step"}
            or task.get("profile", "h30") not in (
                "h30", "h50-aligned", "h50-trained-rtc", *WATER_PROFILES
            )
            or not isinstance(task["policy_url"], str) or not task["policy_url"].startswith(("ws://", "wss://"))
            or not isinstance(task["exp_name"], str) or not task["exp_name"].strip()
            or not isinstance(task["prompt"], str) or not task["prompt"].strip()
            or type(task["checkpoint_step"]) is not int or task["checkpoint_step"] < 0):
        raise ValueError(f"{path} 需要 policy_url、非空 exp_name、非空 prompt 和非负整数 checkpoint_step")
    return task


def client_args(steps, execute, directory, seconds=90, adaptive=False, *, task=None, legacy_timing=False, sync=False,
                direct=False, fast_c2: bool = False, c2_accel: float | None = None, align_prefix=False,
                water_place_xy=False, water_start_retry=False):
    if task is None:
        task = load_task(DEFAULT_TASK)
    profile = task.get("profile", "h30")
    if (water_place_xy or water_start_retry) and (
        profile not in WATER_PROFILES or steps != 8 or not execute or not adaptive or sync or direct
        or fast_c2 or align_prefix or legacy_timing
    ):
        raise ValueError("松杯前 XY 纠偏和起步重试仅用于倒水任务 live 8 --adaptive 标准 C2")
    horizon = 30 if profile == "h30" else 50
    if align_prefix:
        if sync or legacy_timing:
            raise ValueError("--align-prefix 不能与 --sync 或 --legacy-timing 一起使用")
        adaptive = True
    if fast_c2 and (direct or sync or legacy_timing):
        raise ValueError("--fast-c2 不能与 --direct、--sync 或 --legacy-timing 一起使用")
    if c2_accel is not None and not fast_c2:
        raise ValueError("--c2-accel 仅适用于 --fast-c2")
    if c2_accel is not None and (not math.isfinite(c2_accel) or c2_accel <= 0):
        raise ValueError("--c2-accel 必须为正数")
    if direct and (sync or legacy_timing):
        raise ValueError("--direct 不能与 --sync 或 --legacy-timing 一起使用")
    if sync and (adaptive or legacy_timing or profile == "h50-trained-rtc"):
        raise ValueError("--sync 仅支持普通 H30/H50，不能与自适应 RTC 或旧版重定时一起使用")
    if sync and steps > horizon:
        raise ValueError(f"H{horizon} 同步执行每段最多 {horizon} 步，当前请求 {steps} 步")
    if sync:
        scheduling = ["--no-rtc", "--require-fresh-inputs"]
    elif direct:
        scheduling = ["--rtc-trajectory", "direct", "--rtc-adaptive"]
    elif fast_c2:
        accel = FAST_C2_ACCELERATION if c2_accel is None else float(c2_accel)
        scheduling = [
            "--rtc-trajectory", "c2", "--rtc-faster-overlap", "--rtc-smooth-waypoints",
            "--rtc-adaptive",
            "--rtc-retime-relaxation", "0.7",
            "--rtc-c2-acceleration", f"{accel:g}",
            "--rtc-c2-gripper-speed", f"{FAST_C2_GRIPPER_SPEED:g}",
            "--rtc-c2-gripper-acceleration", f"{FAST_C2_GRIPPER_ACCELERATION:g}",
            "--rtc-c2-smooth-max-rad", f"{FAST_C2_SMOOTH_MAX_RAD:g}",
        ]
    else:
        scheduling = [
            "--rtc-trajectory", "c2", "--rtc-faster-overlap", "--rtc-smooth-waypoints",
            *(["--rtc-adaptive"] if adaptive else []),
            "--rtc-retime-relaxation", "0.7" if adaptive and not legacy_timing else "1.0",
        ]
    # Omitting the tick limit does not disable task-specific stop conditions.
    if not execute:
        seconds = 10
    return [
        "--execute" if execute else "--dry-run",
        "--policy-url", task["policy_url"], "--prompt", task["prompt"],
        "--expected-checkpoint-step", str(task["checkpoint_step"]),
        "--expected-exp-name", task["exp_name"],
        "--action-horizon", str(horizon), "--action-hz", "30", "--execute-steps", str(steps),
        *(["--training-rtc"] if profile == "h50-trained-rtc" else []),
        *(["--water-cycle"] if execute and profile in WATER_PROFILES else []),
        *(["--water-place-xy"] if water_place_xy else []),
        *(["--water-start-retry"] if water_start_retry else []),
        *(["--rtc-align-prefix"] if align_prefix else []),
        *scheduling,
        "--image-encoding", "jpeg224", "--jpeg-quality", "85",
        "--infer-timeout", "1.5",
        *(["--max-ticks", str(30 * seconds)] if seconds is not None else []),
        "--require-open-grippers" if execute else "--no-open-grippers-on-start",
        "--log-dir", str(directory),
    ]


def percentile(values, p):
    if not values:
        return "-"
    seq = sorted(values)
    pos = p * (len(seq) - 1)
    lo = math.floor(pos)
    result = seq[lo] + (pos - lo) * (seq[math.ceil(pos)] - seq[lo])
    return f"{result:.2f}"


def summarize(path):
    args, meta, stop = {}, {}, "未见结束事件"
    water_phase = None
    release_tick = None
    placement = {}
    starts = 0
    handoff_rejects = 0
    release_retries = 0
    chunks, ticks, rejects = {}, [], 0
    requests = []
    retries = 0
    with path.open() as stream:
        for line in stream:
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                if not line.endswith("\n"):
                    break  # in-progress writer
                raise
            kind = row["event"]
            if kind == "start":
                args, meta = row["args"], row.get("policy_meta") or {}
            elif kind == "chunk":
                chunks[row["chunk_id"]] = row
            elif kind == "rtc_rejected":
                rejects += 1
                handoff_rejects += row.get("reason", "").startswith(("first_free_", "handoff_step"))
            elif kind == "sync_retry":
                retries += 1
            elif kind == "rtc_dispatch":
                requests.append(row)
            elif kind == "water_phase":
                water_phase = row["phase"]
            elif kind == "water_release_latched":
                release_tick = row["tick"]
            elif kind in ("water_grasp_memory", "water_lift_stop", "water_xy_plan", "water_xy_aligned", "water_place_ready",
                          "water_place_released"):
                placement[kind] = row
            elif kind == "water_place_retry":
                release_retries += 1
            elif kind == "water_start_retry":
                starts += 1
            elif kind == "stop":
                if row.get("reason") == "water_cycle_complete" and not row.get("error"):
                    stop = "倒水动作收尾完成"
                else:
                    stop = row.get("error") or ("已到上限" if args.get("max_ticks") is not None else "运行结束")
            elif "cmd" in row:
                ticks.append(row)
    if water_phase and water_phase != "complete":
        stop += f"  倒水最后阶段={water_phase}"
    steps = args.get("execute_steps")
    guided = [c for c in chunks.values() if c["mode"] == "rtc_v3"]
    # The runner polls, dispatches, then samples read_idx before advancing the cursor.
    # Use the first eligible tick of each source chunk, including the final in-flight request.
    dispatch = {}
    last_read = {}
    if steps and not args.get("no_rtc") and not args.get("async_blend"):
        for t in ticks:
            if t["event"].startswith("water_"):
                continue
            last_read[t["chunk_id"]] = t["read_idx"]
            if steps <= t["read_idx"] and t["event"] != "endpoint_hold":
                dispatch.setdefault(t["chunk_id"], t["ts"])
    adaptive = args.get("rtc_adaptive")
    times = [r["ts"] for r in requests] if adaptive else list(dispatch.values())
    gaps = [(b - a) * 1000 for a, b in zip(times, times[1:])]
    rtt = [c["rtt_ms"] for c in guided]
    holds = sum(t["event"].endswith("_hold") for t in ticks)
    errors = [t["max_arm_delta_deg"] for t in ticks if t.get("max_arm_delta_deg") is not None]
    elapsed = ticks[-1]["ts"] - ticks[0]["ts"] if ticks else 0
    if args.get("no_rtc"):
        rtt = [c["rtt_ms"] for c in chunks.values()]
        print(f"{path.name}  同步 s={steps}  {'实机' if args.get('execute') else '只读'}  "
              f"ckpt={meta.get('checkpoint_step')}  超时重试={retries}  推理块={len(chunks)}  "
              f"跟随等待tick={sum(t['event'] == 'sync_follow' for t in ticks)}  "
              f"持位tick={sum(t['event'] == 'sync_hold' for t in ticks)}  "
              f"RTT P50/P95={percentile(rtt, .5)}/{percentile(rtt, .95)}ms  结束={stop}")
        return
    rtc = meta.get("piper_rtc", {})
    label = "逐行 RTC" if args.get("rtc_trajectory") == "direct" else ("自适应" if adaptive else "基线")
    print(f"{path.name}  {label} s={steps}  {'实机' if args.get('execute') else '只读'}  "
          f"ckpt={meta.get('checkpoint_step')}  {rtc.get('prefix_conditioning')}  "
          f"去噪={rtc.get('num_steps')}  衰减={rtc.get('decay_steps', '全重叠区')}")
    print(f"  {elapsed:.1f}s  接入RTC块={len(guided)}  拒收={rejects}  持位tick={holds}  "
          f"{'' if adaptive else '估计'}派发间隔P50/P95={percentile(gaps, .5)}/{percentile(gaps, .95)}ms  "
          f"RTT P50/P95={percentile(rtt, .5)}/{percentile(rtt, .95)}ms  "
          f"最大臂角差P95={percentile(errors, .95) if args.get('execute') else '-'}°  "
          f"结束={stop}")
    if adaptive:
        print(f"  时间触发={sum(r['reason']=='elapsed' for r in requests)}")
        if not args.get("rtc_align_prefix") and (handoff_rejects or any("first_free_idx" in c for c in guided)
                                                  or any(r["reason"] == "overlap_retry" for r in requests)):
            free = [c["first_free_overlap_deg"] for c in guided if c.get("first_free_overlap_deg") is not None]
            capped = sum(r["d"] < r["d_uncapped"] for r in requests if "d_uncapped" in r)
            print(f"  已接入首个自由节点误差P95={percentile(free, .95)}°  接续拒收={handoff_rejects}  "
                  f"提前重试={sum(r['reason']=='overlap_retry' for r in requests)}  缩短前缀={capped}")
    if args.get("water_start_retry"):
        reach = math.radians(30)
        reached = next((t for t in ticks if t["state"][1] >= reach), None)
        elapsed_reach = f"{reached['ts'] - ticks[0]['ts']:.1f}s" if reached else "未达到"
        startup = [c for c in chunks.values() if "startup_actions" in c]
        predicted = [(c["chunk_id"], next((i for i, a in enumerate(c["startup_actions"]) if a[1] >= reach), None))
                     for c in startup]
        flat = sum(i is None for _, i in predicted)
        unexecuted = sum(i is not None and key + 1 in chunks and i > last_read.get(key, -1)
                         for key, i in predicted)
        print(f"  左臂J2实测首次达到30°={elapsed_reach}  起步重试={starts}  "
              f"已接入={sum(c['mode']=='water_start_replan' for c in chunks.values())}  "
              f"起步预测块={len(startup)}  整块J2低于30°={flat}  读到30°节点前换块={unexecuted}")
    if args.get("water_place_xy"):
        def mm(event, field):
            return f"{placement[event][field]:.1f}" if event in placement else "-"
        print(f"  已记忆抓杯点={'是' if 'water_grasp_memory' in placement else '否'}  "
              f"接入距离={mm('water_xy_plan', 'distance_mm')}mm  "
              f"悬停偏差={mm('water_xy_aligned', 'error_mm')}mm  "
              f"允许松杯时偏差={mm('water_place_ready', 'error_mm')}mm  "
              f"确认松杯时偏差={mm('water_place_released', 'error_mm')}mm")
        if "water_lift_stop" in placement:
            row = placement["water_lift_stop"]
            print(f"  起杯保护 {row['reason']} ({row['source']})  "
                  f"抬升={row['dz_mm']:.1f}mm  横移={row['xy_mm']:.1f}mm")
        waiting = [c for c in chunks.values() if c.get("waiting_release")]
        if waiting:
            def predicts_open(c, key):
                start = 0 if key == "policy_actions" else c.get("first_free_idx", 0)
                return any(a[6] >= .090 for a in c[key][start:])
            ready_tick = placement["water_place_ready"]["tick"]
            waiting_ticks = [t for t in ticks if ready_tick <= t["tick"]
                             and (release_tick is None or t["tick"] <= release_tick)]
            peak = max((t["cmd"][6] for t in waiting_ticks), default=0.0)
            print(f"  等待松杯={len(waiting)}块  无前缀重试={release_retries}  "
                  f"含开爪预测的块数 原始/可执行后缀={sum(predicts_open(c, 'policy_actions') for c in waiting)}/"
                  f"{sum(predicts_open(c, 'controller_actions') for c in waiting)}  "
                  f"保留持续开爪={sum(c.get('protected_open_idx') is not None for c in waiting)}  "
                  f"左爪指令峰值={peak*1000:.1f}mm")
    if release_tick is not None:
        after = [t for t in ticks if t["tick"] >= release_tick]
        conflicts = sum(any(width < .085 for width in c.get("predicted_left_m", [])) for c in chunks.values())
        replans = sum(c["mode"] == "water_release_replan" for c in chunks.values())
        held = sum(t["event"] == "water_release_hold" for t in after)
        print(f"  松杯保护  持位tick={held}  无前缀重规划接入={replans}  含回夹预测的块={conflicts}  "
              f"左爪低于85mm的周期数 指令/实测={sum(t['cmd'][6] < .085 for t in after)}/"
              f"{sum(t['state'][6] < .085 for t in after)}")
    if args.get("rtc_align_prefix"):
        def metric(name, p=.5):
            return percentile([c[name] for c in guided if c.get(name) is not None], p)
        print(f"  执行轨迹前缀  臂补偿P50={metric('arm_lead_ticks')}帧  "
              f"首个自由目标偏差P95={metric('first_free_overlap_deg', .95)}°  "
              f"服务端推理P50/P95={metric('infer_ms')}/{metric('infer_ms', .95)}ms")
        if args.get("execute"):
            print("  回包时设备目标预测误差（原节点/对齐）"
                  f"  P50={metric('unadjusted_sent_err_deg')}/{metric('prefix_sent_err_deg')}°"
                  f"  P95={metric('unadjusted_sent_err_deg', .95)}/{metric('prefix_sent_err_deg', .95)}°")
    if guided and ticks and args.get("rtc_trajectory") == "c2":
        if adaptive and not args.get("rtc_align_prefix"):
            # Use sample timestamps at both ends, including for older logs.
            # A cut-short chunk may never reach its first free node.
            installed, waits = {}, {}
            for row in ticks:
                key = row["chunk_id"]
                chunk = chunks.get(key)
                if not chunk or chunk["mode"] != "rtc_v3" or key in waits:
                    continue
                installed.setdefault(key, row["ts"])
                first = chunk.get("first_free_idx", max(chunk["d"], chunk.get("actual_r") or 0))
                if row["event"] == "tick" and row["read_idx"] >= first:
                    waits[key] = (row["ts"] - installed[key]) * 1000
            print(f"  接入至首个自由节点P50/P95={percentile(waits.values(), .5)}/"
                  f"{percentile(waits.values(), .95)}ms  完整观测={len(waits)}/{len(guided)}")
        # Count only superseded chunks. The last one may be cut short by the operator.
        early = sum(c["chunk_id"] + 1 in chunks and last_read.get(c["chunk_id"], c["d"]) < c.get("first_free_idx", c["d"])
                    for c in guided)
        plans = [c["plan_ms"] for c in guided if c.get("plan_ms") is not None]
        planning = (f"规划P95={percentile(plans, .95)}ms  超过单周期={sum(p > 1000/30 for p in plans)}/{len(plans)}  "
                    if plans else "")
        c2_extra = (
            f"  C2加速度={args.get('rtc_c2_acceleration', 3.0):g}  去噪={args.get('rtc_c2_smooth_max_rad', 0.005):g}rad"
            if args.get("rtc_c2_acceleration", 3.0) != 3.0 or args.get("rtc_c2_smooth_max_rad", 0.005) != 0.005
            else ""
        )
        print(f"  重定时系数={args.get('rtc_retime_relaxation', 1.0)}{c2_extra}  {planning}"
              f"新后缀尚未单独采样就换块={early}  "
              f"轨迹时长倍率P50={percentile([c['trajectory_scale'] for c in guided], .5)}")
        # A recovery creates a new time origin, so don't stitch across recoveries.
        if len(chunks) == len(guided) + 1 and ticks[-1]["chunk_id"] == guided[-1]["chunk_id"]:
            if args.get("rtc_align_prefix"):
                # Sampled handoffs change the knot grid. Only count intervals
                # actually crossed, never the new chunk's time offset.
                advanced = sum(max(0, t["chunk_cursor"] - t["read_idx"]) for t in ticks if t["event"] == "tick")
            else:
                advanced = sum(c["s"] for c in guided) + ticks[-1]["chunk_cursor"]
            print(f"  轨迹游标累计推进={advanced} 个模型节点")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("dry", "live", "summary"))
    parser.add_argument("steps", nargs="?", type=int, choices=SYNC_STEPS,
                        help="RTC: 8, 4, 1. With --sync also 30 or 40 (40 requires H50).")
    scheduling = parser.add_mutually_exclusive_group()
    scheduling.add_argument("--adaptive", action="store_true", help="Use adaptive RTC with incremental C2 retiming")
    scheduling.add_argument("--sync", action="store_true", help="Wait for arm feedback and replan at rest without RTC")
    parser.add_argument("--direct", action="store_true",
                        help="Keep adaptive RTC and use action rows without C2, waypoint smoothing or retiming")
    parser.add_argument("--fast-c2", action="store_true",
                        help="保留 C2 平滑与自适应 RTC，提高臂/爪加速度上限并略放宽五点去噪以提速")
    parser.add_argument("--align-prefix", action="store_true",
                        help="按 30 Hz 执行轨迹生成 RTC 前缀，实机读取本地 PiPER 已发送目标。自动启用自适应 RTC")
    parser.add_argument("--c2-accel", type=float, default=None,
                        help="覆盖 --fast-c2 的双臂加速度上限 (rad/s²，默认 6.0)")
    parser.add_argument("--sync-retry", action="store_true",
                        help="On a sync inference timeout reconnect and replan once with fresh observations")
    parser.add_argument("--water-place-xy", action="store_true",
                        help="倒水 live --adaptive，记忆抓杯位置，放瓶后在上方对准原位再下降")
    parser.add_argument("--water-start-retry", action="store_true",
                        help="倒水 live --adaptive，近零位起步停滞时最多重新推理两次")
    parser.add_argument("--legacy-timing", action="store_true", help="Compare adaptive RTC using the old C2 timing")
    parser.add_argument("--task-config", type=Path, default=DEFAULT_TASK, help="Task JSON with policy_url, exp_name, prompt, checkpoint_step")
    duration = parser.add_mutually_exclusive_group()
    duration.add_argument("--seconds", type=int, choices=(90, 180),
                          help="Live tick budget at 30 Hz (default 300 ticks for sync, 2700 for RTC)")
    duration.add_argument("--continuous", action="store_true",
                          help="Run live without a tick limit until Ctrl+C or a stop condition")
    args = parser.parse_args()
    if args.align_prefix and (args.sync or args.legacy_timing or args.sync_retry):
        parser.error("--align-prefix 不能与 --sync、--sync-retry 或 --legacy-timing 一起使用")
    if args.direct and (args.sync or args.legacy_timing):
        parser.error("--direct 不能与 --sync 或 --legacy-timing 一起使用")
    if args.fast_c2 and (args.direct or args.sync or args.legacy_timing or args.sync_retry):
        parser.error("--fast-c2 不能与 --direct、--sync、--legacy-timing 或 --sync-retry 一起使用")
    if args.c2_accel is not None and not args.fast_c2:
        parser.error("--c2-accel 仅适用于 --fast-c2")
    if args.c2_accel is not None and (not math.isfinite(args.c2_accel) or args.c2_accel <= 0):
        parser.error("--c2-accel 必须为正数")
    if args.sync_retry and (not args.sync or args.mode == "summary"):
        parser.error("--sync-retry 仅适用于 dry/live --sync")
    if args.steps is not None and not args.sync and args.steps not in RTC_STEPS:
        parser.error("30、40 步仅适用于 --sync，RTC 请选择 8、4 或 1")
    if args.legacy_timing and (not args.adaptive or args.mode == "summary"):
        parser.error("--legacy-timing 仅适用于 dry/live --adaptive")
    logs = LOGS if args.task_config.resolve() == DEFAULT_TASK else LOGS / "tasks" / args.task_config.name
    if (args.seconds is not None or args.continuous) and args.mode != "live":
        parser.error("--seconds 和 --continuous 仅适用于 live")
    if args.mode == "summary":
        files = sorted(logs.glob("s*/run_*.jsonl"), key=lambda f: f.name)
        if not files:
            print(f"没有对比日志 {logs}")
        for path in files:
            group, _, variant = path.parent.name.partition("_")
            if args.align_prefix != variant.endswith("_aligned"):
                continue
            if args.water_place_xy and "_xy" not in variant:
                continue
            if args.water_start_retry and "_start" not in variant:
                continue
            variant = variant.removesuffix("_start").removesuffix("_xy")
            variant = variant.removesuffix("_aligned")
            if args.sync and variant != "sync":
                continue
            if args.fast_c2 and variant != "adaptive_fast":
                continue
            if args.direct and variant != "direct":
                continue
            if args.adaptive and not args.direct and not args.fast_c2 and variant not in ("adaptive", "adaptive_r070", "adaptive_fast"):
                continue
            if args.steps is None or group == f"s{args.steps}":
                summarize(path)
        return 0
    if args.steps is None:
        parser.error("请指定每段执行步数，例如 dry 8 或 dry 30 --sync")
    execute = args.mode == "live"
    seconds = None if args.continuous else (args.seconds or (10 if args.sync else 90))
    variant = ""
    if args.direct:
        variant = "_direct"
    elif args.fast_c2:
        variant = "_adaptive_fast"
    elif args.sync:
        variant = "_sync"
    elif args.adaptive or args.align_prefix:
        variant = "_adaptive" if args.legacy_timing else "_adaptive_r070"
    if args.align_prefix:
        variant += "_aligned"
    if args.water_place_xy:
        variant += "_xy"
    if args.water_start_retry:
        variant += "_start"
    group = logs / f"s{args.steps}{variant}"
    try:
        task = load_task(args.task_config)
        options = client_args(args.steps, execute, group, seconds, args.adaptive, task=task,
                              legacy_timing=args.legacy_timing, sync=args.sync, direct=args.direct,
                              fast_c2=args.fast_c2, c2_accel=args.c2_accel, align_prefix=args.align_prefix,
                              water_place_xy=args.water_place_xy, water_start_retry=args.water_start_retry)
        if args.sync_retry:
            options.append("--sync-retry")
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    group.mkdir(exist_ok=True, parents=True)
    with (LOGS / ".lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error("已有对比客户端运行，请先结束上一轮")
        print(f"{args.task_config.name}  {task['policy_url']}  step={task['checkpoint_step']}  "
              f"实验={task['exp_name']}  组别={group.name}\n{task['prompt']}", flush=True)
        if args.align_prefix:
            print("执行轨迹前缀已开启。双臂按执行时钟对齐，夹爪不做臂延时补偿。", flush=True)
        if args.direct:
            print("逐行 RTC，保留自适应调度、启动渐入和跟踪保护。跳过 C2、平滑和重定时，换段时动作可能更突然。", flush=True)
        elif args.fast_c2:
            accel = FAST_C2_ACCELERATION if args.c2_accel is None else args.c2_accel
            print(f"提速 C2 RTC（臂加速度={accel:g} rad/s²，爪={FAST_C2_GRIPPER_SPEED:g} m/s / {FAST_C2_GRIPPER_ACCELERATION:g} m/s²，五点去噪=±{FAST_C2_SMOOTH_MAX_RAD:g} rad），保留 C2 连续性和跟踪保护。", flush=True)
        if execute:
            if args.water_place_xy:
                print("已开启起杯保护、XY 纠偏和到位松杯重试。请确认杯子起初在杯垫中心，杯垫固定，左臂返回原位的上方通道无障碍。"
                      "将保持右臂并主动移动左臂。系统未检测现场碰撞或杯底接触。")
            if args.water_start_retry:
                print("已开启起步重试。近零位停滞时会自动用新观测重试，最多两次。")
            if "--water-cycle" in options:
                print("倒水单轮执行。双爪达到 99 mm 并稳定、三路画面刷新后开始。检测到抓放和撤回后自动停止发送新目标。")
                if not args.sync:
                    print("RTC 确认松杯后会短暂持位，用新观测重新推理。左爪保持张开至本轮结束，不再重抓。")
            if args.sync_retry:
                print("每段推理超时后会自动重连并用新观测重试一次，成功后继续动作。再次超时则停止。")
            if args.continuous:
                warning = "未识别到完整收尾时仍会继续执行" if "--water-cycle" in options else "任务完成后仍会继续执行"
                print(f"持续推理，无时长上限。{warning}，请全程监看，按 Ctrl+C 停止发送新目标，不自动松爪。")
            elif args.sync:
                print(f"同步分段执行，每段 {args.steps} 步。上限 {30 * seconds} tick，推理等待会延长实际用时。"
                      "按 Ctrl+C 停止发送新目标，不自动松爪。")
            else:
                print(f"上限 {30 * seconds} tick（约 {seconds} 秒）。到时客户端停止发新目标，不自动松爪。")
            print("本轮会先按需开爪，再执行双臂动作。请确认没有其他控制客户端，场景已复位，"
                  "双爪空载、开爪路径无干涉，人员已离开工作区，急停可用。")
            if input(f"输入 LIVE {args.steps} 开始本轮，其他输入取消 > ").strip() != f"LIVE {args.steps}":
                return 1
        command = [
            "uv", "run", "--offline", "--no-sync", "--project", str(ROOT / "robots/policy-client"),
            "--with", "msgpack", "--with", "pillow", "python", "-B", "-u", str(CLIENT),
            *options,
        ]
        if args.water_place_xy:
            # Use the existing Pinocchio model in the driver venv. Isolate it
            # from ROS's Python and native libraries, without touching the shell.
            command = [
                "env", "-u", "LD_LIBRARY_PATH", "uv", "run", "--offline", "--no-sync",
                "--project", str(ROOT / "robots/piper"), "--with", "websockets>=14,<15",
                "--with", "av>=14", "--with", "msgpack", "--with", "pillow",
                "python", "-E", "-B", "-u", str(CLIENT), *options,
            ]
        # Replace the launcher so terminal interrupts go directly to the client.
        os.set_inheritable(lock.fileno(), True)
        os.execvp(command[0], command)


if __name__ == "__main__":
    sys.exit(main())
