# 双臂 PiPER 书本杯子归位 · π0.5 推理

[统一启动脚本](../scripts/compare_piper_pi05_rtc.py)默认使用 **H30 自适应 Guided RTC**。本次验证普通 H50，请先看[服务器部署](#服务器部署)，选 `h50-aligned` 和权重 `24999`。两者都按 30 Hz 执行，最早推进 8 步后重新请求。

## 工作站启动

推理服务默认地址为 `ws://127.0.0.1:18012`（远程部署时，请在任务 JSON 或 `config/local/` 副本中将 `policy_url` 改为 `ws://<policy-server-host>:18012`，也可通过环境变量 `ROLLIO_POLICY_URL` 覆盖客户端默认值）。服务状态未知时先做[服务端检查](#服务端检查)，无需启动机械臂。

### 1. 终端一启动 Rollio

同一配置已在运行时跳过此步。**启动和正常退出都可能使双臂回零。** 先确认双爪空载、回零路径畅通、人员离开工作区且急停可用。若仍夹着物体，先按现场流程处置。

```bash
cd /path/to/Rollio
source config/local/rollio-runtime-env.sh &&
target/debug/rollio-config validate --config config/local/piper-pi05-book-cup-infer.toml &&
target/debug/rollio collect --config config/local/piper-pi05-book-cup-infer.toml
```

保持此终端运行，Rollio 在 `ws://127.0.0.1:9100` 提供三路相机和双臂、双爪状态。

### 2. 终端二选择任务并只读试跑

在同一个终端中完成第 2～4 步。下方三行 `TASK` 只启用一行。默认选日常 H30，普通 H50 和 Training RTC 分别选第二、第三行。若已在此终端做过探针检查，可沿用当时的 `TASK`，直接执行最后一行。

```bash
cd /path/to/Rollio
TASK=config/piper-pi05-book-cup.json
# TASK=config/piper-pi05-book-cup-h50-aligned.json
# TASK=config/piper-pi05-book-cup-h50-trained-rtc.json
python3 scripts/compare_piper_pi05_rtc.py dry 8 --adaptive --task-config "$TASK"
```

试跑 300 个控制周期，约 10 秒，不发送动作或开爪指令。确认三路图像和双臂状态已就绪、试跑正常结束，核对实验名、步数和 RTC 模式。以下为 H30 示例，普通 H50 应显示 `exp=full_delta_h50_aligned_v21_fp32_25k_seed42 horizon=50`，其余轨迹参数相同。

```text
Policy connected: step=24999 exp=full_delta_allfp32_1gpu_25k_seed42 horizon=30 dim=14 prefix_mode=soft-vjp-v1
RTC trajectory: c2 (faster_overlap=True, smooth_waypoints=True, adaptive=True, retime_relaxation=0.7)
```

### 3. 终端二实机执行

确认上轮已结束、无其他控制客户端、场景已复位、双爪空载且开爪路径畅通，人员已离开工作区，急停可用。沿用只读试跑的 `TASK`，下面两种方式任选一种。

**限时执行**，约 180 秒（5400 个控制周期）。

```bash
cd /path/to/Rollio
python3 scripts/compare_piper_pi05_rtc.py live 8 --adaptive --seconds 180 --task-config "${TASK:?请先完成只读试跑}"
```

**持续推理**，用 `--continuous` 替换 `--seconds 180`。书本杯子归位后模型仍可能继续动作，请全程监看，完成后在终端二按 `Ctrl+C`。两种时长选项不能同时使用，都省略时默认约 90 秒。

```bash
cd /path/to/Rollio
python3 scripts/compare_piper_pi05_rtc.py live 8 --adaptive --continuous --task-config "${TASK:?请先完成只读试跑}"
```

按提示输入 **`LIVE 8`** 后，客户端按需开爪。对书本杯子任务，若 30 个控制周期内任一夹爪仍未达到 90 mm，客户端会在执行模型动作前退出。倒水任务有[单独的启动和停止条件](#倒水任务的单轮执行)。

持续模式只取消控制周期上限，保留观测检查、跟踪保护和通信超时处理，异常退出后不会自动重启。到达上限或在终端二按 `Ctrl+C` 会停止发送新目标，**不会自动松爪**。遇到危险直接按物理急停。

书本杯子任务的 C2 和 `--direct` 模式在夹爪开合期间按正常 RTC 节奏执行，模型可以再次闭爪。倒水任务仅在确认松杯后启用下述保护。

### 4. 查看运行结果

```bash
cd /path/to/Rollio
python3 scripts/compare_piper_pi05_rtc.py summary 8 --adaptive --task-config "${TASK:?请先选择任务配置}"
```

汇总包含旧记录。当前组看 `重定时系数=0.7`，H30 默认日志在 `output/infer_logs/rtc_compare/s8_adaptive_r070/`，其他配置在 `output/infer_logs/rtc_compare/tasks/<配置文件名>/s8_adaptive_r070/`。检查拒收、持位、跟踪误差和结束原因。书本是否上架、杯子是否落垫、有无重抓或人工介入需现场记录。

## 倒水任务的单轮执行

使用 `TASK=config/piper-pi05-ww-water-h50-trimmed.json` 或 `TASK=config/piper-pi05-ww-water-h50.json` 时，统一启动脚本在 `live` 下自动加上 `--water-cycle`。同步、RTC 和 `--direct` 均生效，`dry` 保持只读。无需改命令或重启推理服务。

1. **起步**。若双爪尚未完全张开，客户端保持双臂姿态并下发 100 mm 开爪目标。双爪实测开度都需达到 99 mm，连续 5 次新反馈中每爪的开度波动范围不超过 0.5 mm。三路相机都解码出稳定后的新帧，客户端才使用实测状态和图像开始本轮推理。开爪和等待合计最多 30 个控制周期，超时或观测过期就退出。
2. **松杯保护（仅 RTC，含 `--direct`）**。依次识别夹杯、倾倒及回正放瓶后，要求左臂 J2 大于 60° 且双爪开度都至少 90 mm，连续 3 次新反馈才确认松杯。确认当拍保持上次双臂和右爪目标。左爪保持实测开度与上次目标中的较大值，上限 100 mm，直到本轮退出。后续预测即使要求重新抓杯也不会执行该闭爪动作。
3. **松杯后重新推理（仅 RTC）**。客户端停止使用旧轨迹，若有在途请求会先收完并丢弃旧回包。待全部机器人反馈与三路已解码画面都晚于确认时刻、双爪仍张开且跟踪误差允许时，用实测状态和新画面发起一次无前缀推理。等待期间保持原位，收到有效结果后从持位目标恢复执行。通信失败、观测过期或等待超时会停止发送新目标。统一启动脚本的交接总时限为 3.25 秒，原有的单次推理超时和自适应回包时限仍生效。
4. **收尾**。所有模式均按实测关节角和开度依次识别左爪夹杯、双爪夹持并倾倒、回正放瓶、放杯和双臂撤回，每步至少 3 次新反馈。最后要求双爪均已张开至 90 mm，全部臂关节连续 3 次在零位 ±0.12 rad 内，最后一次在 ±0.10 rad 内。此时取消在途请求，停止发送新目标并退出客户端。下一轮需手动启动。

`--continuous` 仅取消时长上限。若未松杯、未撤回或抓放顺序不同，可能一直执行，请全程监看。开度和关节反馈无法确认杯底已落垫或珠子已倒入杯中。松杯保护不会提前打开夹爪、校正落点或主动回零，也会阻止松杯后的主动重抓纠偏。

JSONL 的 `water_phase` 事件记录各阶段。正常收尾记录 `stop.reason=water_cycle_complete`，`summary` 显示“倒水动作收尾完成”。中途停止可看最后阶段，例如 `bottle_released` 表示已识别放瓶但尚未确认放杯，`both_released` 表示双爪已打开但尚未确认撤回。

RTC 日志中，`water_release_latched` 记录保持开度、旧块剩余的左爪目标和要丢弃的请求，`water_release_hold` 记录等待期间的控制周期。`rtc_dispatch.reason=water_release` 应满足 `oldest_us > after_us`。成功接入的第一块标记为 `chunk.mode=water_release_replan`。之后每块的 `predicted_left_m` 保留原始预测。汇总中“含回夹预测的块”统计任一步预测低于 85 mm 的块数，包括尚未执行的远期动作。另看保护后实际指令和反馈各有几个周期低于 85 mm，分别核对客户端输出与夹爪响应。

### 自适应 C2 的接续检查与拒收重试

普通自适应 C2 在覆盖本地前缀前检查三个位置。先核对回包时已消耗的节点 `r`，再比较新旧轨迹在首个自由节点 `max(r, d)` 的 12 轴目标，最后检查旧轨迹实际接续点到新目标的幅度。三项沿用同一个角度上限，默认 10°。缺少可比较的重叠节点时也会拒收。原有逐拍限速、C2 插值和跟踪暂停继续生效。执行时钟对齐、Training RTC、逐行与同步模式保留各自的接续规则。

拒收后继续沿用原有轨迹。跟踪正常、三路解码画面和机器人反馈均晚于拒收时刻、按时延估计仍有共享自由节点时，从当前游标重新请求。每个旧块最多提前重试 2 次，也受 `--max-recovery-attempts` 限制。余量不足或次数用完后，仍走原来的块末持位及有限次恢复流程。新请求记录 `rtc_dispatch.reason=overlap_retry`。核对 `first_free_idx`、`first_free_overlap_deg`、`handoff_step_deg`、`handoff_reverse_deg` 和 `rtc_rejected.reason` 可以区分回包偏差和实际接续偏差。

### 倒水任务可选的放杯纠偏与起步重试

两个开关默认都关闭，可独立使用。当前仅支持上述两个倒水配置的 `live 8 --adaptive` 标准 C2。不能与 `--direct`、`--fast-c2`、`--align-prefix`、`--legacy-timing` 或同步模式组合。去掉这两个开关即可恢复原来的单轮执行流程。

任一开关启用时，按当前 C2 轨迹在推理时延内预计推进的节点数调整前缀。常规延迟估计取上限 `max(4, d_proj + 1)`，只缩短过长的前缀。当上一拍指令到原接续区间末端的任一夹爪目标跨度超过 5 mm 时，保留常规估计。日志保留调整前的 `d_uncapped`、上限 `d_cap`、夹爪变化标记 `gripper_transition` 和实际发送的 `d`。最小派发步数仍为 8。

**现场假设**是粉杯最初放在杯垫中心，杯垫固定，杯子未在爪内滑动，左臂基座、桌面和 133 mm 工具偏移与示教一致。控制器用左爪中心近似抓杯点，无法从中测出杯垫位置、杯底接触、滑杯或障碍物。启用纠偏会额外移动左臂并恢复抓杯时的腕部姿态。先核实放瓶后的右臂持位和左臂回程都有足够空间，按本页实机流程确认人员离开工作区、急停可用。当前仅经离线回放验证。

Rollio 和匹配的推理服务就绪后，以下命令会等待现场输入 `LIVE 8`。示例上限为 5400 个控制周期，到时即使仍持物也会停止发送新目标。保护退出和 Ctrl+C 都不会自动放下杯子。

```bash
cd /path/to/Rollio
TASK=config/piper-pi05-ww-water-h50-trimmed.json
python3 scripts/compare_piper_pi05_rtc.py live 8 --adaptive --water-place-xy --water-start-retry --seconds 180 --task-config "$TASK"
python3 scripts/compare_piper_pi05_rtc.py summary 8 --adaptive --water-place-xy --water-start-retry --task-config "$TASK"
```

**抓杯记忆和放杯纠偏**（`--water-place-xy`）

1. 确认夹杯后，从左爪开度 60–78 mm 的连续 3 次新反馈中选取最接近中位位置的实测位姿。开度波动最多 0.5 mm，位置各轴波动最多 2 mm，记录前的升降不超过 6 mm。本工位抓杯高度范围为左臂基座坐标系下的 25–70 mm。只在本轮使用。
2. 从确认夹杯开始检查左爪实际位置和待下发的每个 C2 样本。抓杯点稳定前用首次夹持位置作临时参考。抬升不足 10 mm 时若水平位移超过 35 mm，或 90 拍仍未记录到稳定抓杯点，停止发新目标。记忆后第 90 拍起要求抬升至少 10 mm，第 180 拍起要求达到 50 mm。首次达到 50 mm 后结束起杯检查。触发时记录 `water_lift_stop`，不补发提杯或开爪动作。门槛根据本工位历史轨迹选择，无法判断杯底接触。
3. 确认抬高至少 50 mm、倾倒并放瓶，右爪反馈与目标连续 10 次张开至 90 mm 后，等待左爪在抓杯点上方 30–45 mm、水平距离不超过 110 mm。先减速并等反馈停稳，再保持右臂和双爪，用左臂关节五次多项式轨迹移到原位上方。先检查关节限位、速度、路径高度和逆解连续性。若抓杯点不可靠、接入过低或过快、逆解失败或跟踪超差，就停止发新目标。
4. 悬停实测水平偏差 ≤12 mm、高度偏差 ≤10 mm、姿态差 ≤6°，连续 3 次新反馈到位后用新观测重新推理。将左臂预测的高度限制在抓杯高度与悬停高度之间，沿抓杯点正上方的竖线下降，右侧保持原位。下降期间忽略提前开爪的预测。
5. 实测水平偏差 ≤12 mm、实测与目标高度偏差都 ≤9 mm、姿态差 ≤6° 且指令接近静止，连续 3 次达标后保持双臂，再用新观测推理。仅执行模型给出的左爪开合，避免撤回动作带走杯子。可执行后缀中出现连续至少 3 个开度 ≥90 mm 的预测节点时，保留该段并保持这次开爪的预测峰值，等待实测松杯。期间持续检查姿态、跟踪与超时，不再换块覆盖这次开爪。
6. 若仍夹杯且没有上述持续开爪预测，最近 5 次新反馈确认位置和夹持稳定、跟踪正常且没有在途请求时，可再次用全套新观测发起无前缀推理。首次至少等待 90 拍，间隔至少 90 拍，最多两次。下降和等待松杯各限 900 个周期，重试不延长时限。超时不会强制开爪。确认松杯后恢复上文的松杯保护和撤回流程。

**起步重试**（`--water-start-retry`）

开爪和相机就绪后，若 120 拍内仍未伸手，双爪目标与反馈均 ≥90 mm、全部臂关节及目标在零位 ±15° 内，最近 15 次新反馈及目标每轴合计跨度 ≤2.5°，则在停滞时重新推理。最多两次，间隔至少 120 拍。离开起步阶段或任一臂关节达到 ±30° 后停用。本轮第一次预测和起步重试若预示左 J2 稍后持续伸向 30°，可把下一次派发从第 8 个节点延至首次达到 15° 的节点，最迟第 22 个节点。仍保留延迟余量和跟踪保护。不会注入固定伸手动作。两次重试后继续普通 RTC，模型仍可能停在原位。

所有切换都收完并丢弃旧回包，等待全套新图像与反馈，用无前缀请求接续。两项都开时日志目录以 `s8_adaptive_r070_xy_start` 结尾。起步阶段的 `chunk.startup_actions` 保留每块 50 行原始预测，`water_start_retry` 记录重试。汇总分别统计整块左 J2 未达 30°、读到该节点前就换块的次数。预测节点和重定时后的实测关节角可能有差异。

放杯依次检查 `water_grasp_memory`、`water_xy_plan`、`water_xy_aligned`、`water_place_ready`、`water_place_released`。接入距离取自减速后规划起点，后三项的 `error_mm` 为实测左爪中心相对记忆点的水平距离。最终落杯偏差仍需现场测量。

启用 XY 纠偏后，`chunk.policy_actions` 记录接入块的原始预测，`chunk.controller_actions` 记录约束和前缀拼接后的完整节点。已消耗部分不会重放，检查可执行后缀从 `first_free_idx` 开始。等待松杯的块带有 `waiting_release=true`，`protected_open_idx` 标明被保留的持续开爪首节点。无前缀重试记录为 `water_place_retry`，对应回包模式为 `water_place_retry_replan`。逐拍对比 `raw_target`（插值后）、`cmd`（实际下发目标）和 `state`（反馈）的第 7 列，区分预测、接续与实际夹爪响应。

纠偏使用 `robots/piper` 虚拟环境里的 Pinocchio 和设备限位报告。启动脚本在子进程中隔离 ROS 库并离线加载通信依赖。新工作站若缺少缓存，可先运行下列离线测试命令准备依赖。首次下载依赖需要网络，测试不连接机械臂。

```bash
env -u LD_LIBRARY_PATH uv run --no-sync --project robots/piper \
    --with 'websockets>=14,<15' --with 'av>=14' --with msgpack --with pillow \
    python -E -B -m unittest scripts.tests.test_piper_water_place
```

## 暂时跳过客户端轨迹处理，保留 RTC

在原来的 `--adaptive` 命令后加 `--direct`，本轮按 30 Hz 逐行读取模型目标，跳过 C2 接续、五点平滑、重叠区加速和重定时。下次去掉 `--direct` 就恢复原来的 C2 模式。单独用 `--direct` 也会启用自适应 RTC。支持普通 H30、普通 H50 和 H50 Training RTC，步数可选 1、4 或 8。不能与 `--sync`、`--sync-retry`、`--legacy-timing` 或 `--fast-c2` 合用。

以下以 **H50 Training RTC、权重 24999、最少 4 步** 为例。先按工作站启动第 1 步确认 Rollio 就绪，服务端需已加载匹配的权重。只读试跑不发动作。

```bash
cd /path/to/Rollio
TASK=config/piper-pi05-book-cup-h50-trained-rtc.json
python3 scripts/compare_piper_pi05_rtc.py dry 4 --adaptive --direct --task-config "$TASK"
```

核对 `step=24999`、`prefix_mode=training-rtc-v1` 和下方输出，确认 300 个周期正常结束。

```text
RTC trajectory: direct (faster_overlap=False, smooth_waypoints=False, adaptive=True, retime_relaxation=off)
```

逐行模式按每个推进周期一行估算延迟，仍校验 RTC 前缀，保留观测和回包时效检查、启动渐入、关节限幅和跟踪持位。底层双臂 Ruckig 配置不变。**换段时速度和加速度可能突变**，只读通过不能验证实机跟随。按工作站启动第 3 步完成现场检查，在同一终端运行下方命令，输入 `LIVE 4` 确认。全程监看，按 `Ctrl+C` 停止发送新目标，不自动松爪。

```bash
python3 scripts/compare_piper_pi05_rtc.py live 4 --adaptive --direct --seconds 90 --task-config "${TASK:?请先完成只读试跑}"
```

逐行模式单独记录到 `s4_direct/`。结束后可单独查看这组结果。

```bash
python3 scripts/compare_piper_pi05_rtc.py summary 4 --adaptive --direct --task-config "${TASK:?请先选择任务配置}"
```

## 提速 C2（`--fast-c2`）

保留 C2 连续性和自适应 RTC，仅放宽把旧 C2 拖慢的保守限幅：默认将臂加速度从 `3.0` 提到 **`6.0 rad/s²`**、夹爪速度/加速度从 `0.25 m/s` / `0.75 m/s²` 提到 **`0.45 m/s` / `3.5 m/s²`**、五点去噪幅度上限从 `±0.005` 放宽到 **`±0.015 rad`**（仍不动首尾节点和夹爪），臂速度上限保持 `1.35 rad/s`。如需微调臂加速度，可附加 `--c2-accel 5.0` 或 `--c2-accel 7.5`。日志单独写入 `s8_adaptive_fast/`，不改动原有 `--adaptive` 默认配置。

```bash
cd /path/to/Rollio
TASK=config/piper-pi05-book-cup-h50-trained-rtc.json

# 只读试跑
python3 scripts/compare_piper_pi05_rtc.py dry 8 --adaptive --fast-c2 --task-config "$TASK"

# 实机运行（需现场检查后输入 LIVE 8）
python3 scripts/compare_piper_pi05_rtc.py live 8 --adaptive --fast-c2 --seconds 90 --task-config "$TASK"

# 单独查看提速 C2 日志（或去掉 --fast-c2 与旧 C2 同看）
python3 scripts/compare_piper_pi05_rtc.py summary 8 --adaptive --fast-c2 --task-config "$TASK"
```

## 按设备目标对齐 RTC 前缀（`--align-prefix`）

普通 H50 保持现有 Guided RTC 服务即可。在原命令上加 `--align-prefix` 会自动启用自适应调度，去掉它即可恢复原来的前缀处理。支持默认 C2、`--fast-c2` 和 `--direct`。不与同步分段或 `--legacy-timing` 合用。

先在已经运行 Rollio 的工作站只读试跑。此时使用模拟的命令历史，不发送动作，也不验证设备目标流或实机跟踪效果。

```bash
cd /path/to/Rollio
TASK=config/piper-pi05-book-cup-h50-aligned.json
python3 scripts/compare_piper_pi05_rtc.py dry 8 --fast-c2 --align-prefix --task-config "$TASK"
```

确认试跑通过并完成[实机执行前的现场检查](#3-终端二实机执行)后，全程监看，按提示输入 `LIVE 8`。沿用启动时的开爪检查、关节限步和跟踪保护。按 `Ctrl+C` 停止发送新目标，不自动松爪。

```bash
python3 scripts/compare_piper_pi05_rtc.py live 8 --fast-c2 --align-prefix --seconds 90 --task-config "${TASK:?请先完成只读试跑}"
```

查看本组结果。对齐日志目录以 `_aligned` 结尾，去掉 `--align-prefix` 只看原组。若服务端已切换为 Training RTC，改用 `TASK=config/piper-pi05-book-cup-h50-trained-rtc.json` 重新只读试跑。逐行模式把三条命令中的 `--fast-c2` 都换成 `--direct`。

```bash
python3 scripts/compare_piper_pi05_rtc.py summary 8 --fast-c2 --align-prefix --task-config "${TASK:?请先选择任务配置}"
```

### 如何判断前缀是否更准

- 实机从本机 PiPER 的 `piper_left`、`piper_right` 两路 `arm/actions/joint_position_target` 读取驱动下发的关节目标。当前推理配置已启用 `record_sent_actions` 和 `record_home_training_actions`。目标缺失、时间戳回退或超过 50 ms 等异常会终止本轮。编码器反馈仍用于跟踪保护。
- C2 在当前执行曲线上按 30 Hz 重新采样，逐行模式预演启动渐入和限步。双臂用最近实际发出的客户端命令和驱动目标估计额外延迟，初值为 C2 3 帧、逐行 5 帧，最多 7 帧。回包后按同一次请求的补偿值接续，避免重放旧命令。夹爪不加双臂延迟。
- 日志的 `d` 等于控制等待预算 `control_delay` 加实际补偿 `arm_lead_ticks`。可用重叠区和 Training RTC 的 20 帧上限会限制补偿。比如 16 帧等待加 2 帧余量后，Training RTC 最多再补 2 帧。若跟踪暂停打断了预测，客户端丢弃对应回包并在恢复后重新请求。
- 实机摘要的「回包时设备目标预测误差」对每个接入块取 12 个关节中最大的绝对角差，再汇总 P50 和 P95。左值用本轮旧动作块中相应的原节点，右值用发给模型的对齐前缀，两者都与回包时的驱动目标比较。右值越低，说明前缀越接近设备目标。该指标不等于编码器跟踪误差，也不能代替两次实机对照。
- 同时看「首个自由目标偏差」、持位和拒收次数。如果前缀误差已降低，首个可执行的新目标偏差仍大，应继续检查模型换块输出。摘要将服务端推理耗时与请求往返时间 RTT 分开显示。

## 同步分段试跑

普通 H30 和普通 H50 可沿用上面的 Guided RTC 服务。客户端用 `--sync` 替换 `--adaptive`，每段独立推理，省去 RTC 前缀和 C2 接续。Training RTC 专项配置不支持此模式。

普通 H50 同步模式支持每段 1、4、8、30 或 40 步，普通 H30 最多 30 步。下例使用 8 步。试 30 或 40 步时，把 `dry`、`live` 和 `summary` 后的数字一起替换，实机确认也相应输入 `LIVE 30` 或 `LIVE 40`。每段越长，等待推理的次数通常越少，模型根据新画面修正动作的机会也越少。关节反馈仍逐行检查。

同步模式启动时应看到 `Sync tolerances: tracking=0.2 rad settle=0.1 rad retry=0.03 rad`。三个阶段各自检查双臂关节中的最大绝对误差，夹爪开度不参与此计算。

| 阶段 | 默认位置容差 | 通过条件 |
| --- | --- | --- |
| 段内跟随 | 0.20 rad（11.46°） | 当前行的关节目标已完整下发，反馈在容差内 |
| 段末稳定 | 0.10 rad（5.73°） | 位置在容差内且最大关节速度不超过 0.10 rad/s，连续保持 5 个周期后再次确认 |
| 超时重连 | 0.03 rad（1.72°） | 重试前后均需用新反馈核对上次指令，超限即停止 |

逐行跟随和段末稳定各保留 5 秒超时。同步日志的 `chunk` 事件记录 `settle_tolerance_rad` 和 `retry_drift_rad`。只读试跑跳过真实跟随和稳定判定，不能用它确认实机是否到位。

下面假设 18012 已部署普通 H50 的 20000 步权重，且本机已有对应的 `config/local/h50-20000.json`。按工作站启动第 1 步确认 Rollio 就绪，再在终端二只读试跑。

```bash
cd /path/to/Rollio
python3 scripts/compare_piper_pi05_rtc.py dry 8 --sync --task-config config/local/h50-20000.json
```

确认显示 `step=20000`、`inference=sync_chunk`、`sync_chunk s=8 d=0`，三路图像和双臂状态就绪，300 个周期正常结束。只读模式不发动作，也不验证机械臂实际跟随能力。

按工作站启动第 3 步检查现场，确认双爪空载、开爪路径畅通、无其他控制客户端、人员已离开工作区且急停可用。执行下方命令，按提示输入 `LIVE 8`，全程监看。

```bash
python3 scripts/compare_piper_pi05_rtc.py live 8 --sync --task-config config/local/h50-20000.json
```

每次取预测序列的前 8 行。关节反馈未跟上时重复当前目标，段末保持末行目标，等待双臂稳定后重新取图推理。等待推理时暂停下发新目标，段间会停顿。读取观测时检查三路画面和机器人反馈时间戳，超过 250 ms 即停止。此检查不包含随后等待推理的时间。同步模式没有自适应 RTC 的 850 ms 回包检查，仍有 1.5 秒通信超时和 5 秒跟随或稳定等待上限。网络抖动仍可能造成停机。

同步实机默认上限为 300 个控制周期，包含跟随和稳定等待，实际用时受推理延迟影响。需要持续执行时加 `--continuous`。书本杯子任务完成后不会自动停止。按 `Ctrl+C` 停止发送新目标，不自动松爪。查看同步日志汇总可执行

```bash
python3 scripts/compare_piper_pi05_rtc.py summary 8 --sync --task-config config/local/h50-20000.json
```

### 同步请求超时后重试一次

默认在推理请求超过 1.5 秒时停止。需要应对偶发延迟时，可在 `--sync` 后加 `--sync-retry`。每段最多重试一次，**重试成功后会自动继续动作**。客户端关闭旧连接，重新连接并核对模型，等相机和机器人反馈都更新后再推理。重试期间暂停发送目标，收到结果后再等一次新观测。实机恢复时检查关节与上次目标的偏差。模型不匹配、关节偏差超限、观测过期、重连失败或重试再次超时都会停止。跟随超时不会触发通信重试。

以每段 30 步为例，先用只读模式确认本轮配置和网络状态。

```bash
python3 scripts/compare_piper_pi05_rtc.py dry 30 --sync --sync-retry --task-config config/local/h50-20000.json
```

只读通过并完成上面的实机前检查后，再启动有周期上限的实机试跑。输入 `LIVE 30` 确认。重连时仍要全程监看。

```bash
python3 scripts/compare_piper_pi05_rtc.py live 30 --sync --sync-retry --task-config config/local/h50-20000.json
```

用 `summary 30 --sync` 查看重试次数与结束原因。事件日志的 `sync_retry` 表示触发重连，`sync_retry_ready` 表示重试后的观测检查通过。

## 当前 H30 参数

| 项目 | 设置 |
| --- | --- |
| 模型 | 权重 `24999`，5 步去噪。训练使用关节增量，服务返回 14 维绝对目标，每侧 6 关节和 1 夹爪 |
| 引导 | Guided RTC v3，`soft-vjp-v1`，全重叠区 EXP 衰减，最大权重 5.0，无硬锁和提前截断 |
| 调度 | 至少推进 8 步且走过一个未锁定节点后再请求。一次只发一个请求，结合最近 10 次延迟的 P90、1 个周期余量和实际轨迹进度估计延迟步数 |
| 轨迹 | C2 连续接续，重叠区加速、五点平滑、重定时系数 0.7，底层 Ruckig 以 200 Hz 插值 |
| 关节保护 | 参考速度 ≤1.35 rad/s，加速度 ≤3.0 rad/s²，每周期变化 ≤0.045 rad。跟踪误差超过 0.20 rad 时持位 |
| 观测与回包 | 三路 `jpeg224`，质量 85。观测超过 250 ms 会停止，常规 RTC 回包超过 0.85 秒会拒收，通信超时 1.5 秒 |

## 服务器部署

**只需在首次开服、更换模型或切换权重时部署。** 服务已运行时直接做[服务端检查](#服务端检查)。以下使用推理服务器上已有的训练快照和权重，不需要从工作站上传模型。旧脚本 `serve_pi05_book_cup_soft_rtc.sh` 固定使用 H30 实验名。

### 1. 选择模型和权重

| 场景 | 服务端 `--preset` | 可选 `--checkpoint-step` | 工作站任务配置 |
| --- | --- | --- | --- |
| 日常 H30 / 回退 | `h30` | `20000`、`24999` | [H30](../config/piper-pi05-book-cup.json) |
| **本次普通 H50** | `h50-aligned` | `5000`、`10000`、`15000`、`20000`、**`24999`** | [普通 H50](../config/piper-pi05-book-cup-h50-aligned.json) |
| H50 Training RTC | `h50-trained-rtc` | 仅限 **大于 20000** 的专项权重，待 `24999` 保存并验证后使用 | [训练式 H50](../config/piper-pi05-book-cup-h50-trained-rtc.json) |

表中权重按 2026-12-22 核对，实际以服务器目录为准。`24999` 是 25,000 次更新后的最终权重。`h50` 指向早期实验，本次两个 H50 分支共用 `20000` 起点。[服务端](../scripts/serve_piper_pi05_book_cup.py)按预设选择实验目录，从选定权重加载 `params/` 及同目录的 `assets/rollio/piper_book_cup_v1/norm_stats.json`。

### 2. 登录并检查资源

在工作站新开终端执行 `ssh <user>@<policy-server-host>`。下列命令在服务器的同一个 Bash 终端执行。

```bash
nvidia-smi
ss -ltn 'sport = :18012 or sport = :18013'
export TMUX_TMPDIR=/data/rollio/tmp
tmux ls
cd /data/rollio/checkpoints
ls -d pi05_rollio_piper_book_cup_v2_full_delta{,_h50_aligned_v21}/full_delta*/[0-9]*/params
```

选择空闲 GPU 和未监听的端口。示例使用 GPU 7，请先核实可用，避开 GPU 0 和正在训练的卡。三份任务配置默认都连接 `18012`，同一端口同时只能运行一个服务。

重新登录后，查看或停止本节的会话前也要执行 `export TMUX_TMPDIR=/data/rollio/tmp`。保留训练会话 `piper_h50_5k`。

### 3. 启动推理服务

下面四个变量分别控制模型、权重、GPU 和端口。整段复制即可启动普通 H50。要部署下表中的其他组合，替换第一行再执行整段。

```bash
PRESET=h50-aligned STEP=24999 GPU=7 PORT=18012
export TMUX_TMPDIR=/data/rollio/tmp
DIR=/data/rollio/logs/pi05_book_cup_h50_aligned_v21_seed42_5k
SESSION="piper_infer_${PORT}"
LOG="/data/rollio/logs/${SESSION}_${PRESET}_${STEP}_gpu${GPU}_$(date +%Y%m%d_%H%M%S).log"

if ss -Hltn "sport = :$PORT" | grep -q . || tmux has-session -t "=$SESSION" 2>/dev/null; then
  echo "端口或会话已占用，请先核对已有服务"
else
  tmux new-session -d -s "$SESSION" -c "$DIR" bash -c '
    set -euo pipefail
    exec >"$1" 2>&1
    # 按训练文档导出 PYTHONPATH、ROLLIO_TRAINING_STORAGE、缓存目录及 $py 路径（例如 py=/path/to/venv/bin/python），run=$PWD
    unset JAX_PLATFORMS
    export CUDA_VISIBLE_DEVICES="$2" JAX_COMPILATION_CACHE_DIR=/data/rollio/cache/jax_infer_rtc
    exec "$py" -u "$run/serve_piper_pi05_book_cup.py" \
      --mode serve --preset "$3" --checkpoint-step "$4" --rtc --num-steps 5 \
      --host <policy-server-host> --port "$5"
  ' piper-serve "$LOG" "$GPU" "$PRESET" "$STEP" "$PORT" && echo "$LOG"
fi
```

`cpu-env` 只加载快照的 Python 路径和缓存环境，随后切回选定 GPU，不启动训练。保留 `--num-steps 5`，服务端默认值 10 会被工作站拒绝。预设自动选择前缀模式，H30 和普通 H50 使用 Soft VJP 全重叠 EXP，Training RTC 使用 `trained`。不要额外设置 `--rtc-decay-steps`。

| 其他部署示例 | 替换启动命令的第一行 |
| --- | --- |
| 恢复日常 H30 | `PRESET=h30 STEP=24999 GPU=7 PORT=18012` |
| 对比普通 H50 中间权重，另开端口 | `PRESET=h50-aligned STEP=20000 GPU=4 PORT=18013` |
| 专项训练完成后部署 Training RTC | `PRESET=h50-trained-rtc STEP=24999 GPU=7 PORT=18012` |

### 4. 检查启动结果与切换

在服务器上运行 `tail -f "$LOG"`。首次加载需要预热，等到 `RTC_WARMUP` 和 `PIPER_RTC_POLICY_READY` 后按 `Ctrl+C` 退出日志查看，后台推理继续运行。普通 H50 的就绪信息如下。

```text
PIPER_RTC_POLICY_READY <policy-server-host>:18012 (checkpoint=24999, horizon=50, rtc=True, rtc_prefix_mode=soft, num_steps=5)
```

运行 `curl --noproxy '*' -fsS "http://<policy-server-host>:$PORT/healthz"` 应返回 `OK`。若启动失败，先检查日志中的权重路径、归一化文件、显存和端口错误。

**同端口换模型**时先停止工作站推理客户端。用 `tmux ls` 核实会话，再执行 `tmux kill-session -t =piper_infer_18012`，仅停止上面创建的 18012 推理会话。确认端口释放后重跑第 3 步。保留已有服务时改用另一空闲 GPU 和端口，无需停止原服务。

## 关闭模型推理进程
ssh <user>@<policy-server-host> 'TMUX_TMPDIR=/data/rollio/tmp tmux kill-session -t =piper_infer_18012'

## 服务端检查

回到工作站执行。下例检查普通 H50 的最终权重，只发推理请求，不连接机械臂。检查其他模型时，替换 `TASK` 为对应的任务配置路径。探针会按配置自动校验服务端。

```bash
cd /path/to/Rollio
TASK=config/piper-pi05-book-cup-h50-aligned.json
uv run --offline --no-sync --project robots/policy-client --with msgpack --with pillow \
  python -B - "$TASK" <<'PY'
import sys
from pathlib import Path
from scripts import compare_piper_pi05_rtc as launch, run_piper_pi05_rtc_client as client
task = launch.load_task(Path(sys.argv[1]))
args = launch.client_args(8, False, launch.LOGS, adaptive=True, task=task)
sys.exit(client.main([*args, "--probe-server", "--dataset-root", "output/书本和杯子归位"]))
PY
```

确认 `PROBE_SUMMARY` 的实验名、步数、动作长度和 5 步去噪符合选择，两次 RTC 请求均为 `roundtrip_passed=true`。普通模型应显示 `soft-vjp-v1`，训练式模型应显示 `training-rtc-v1`。若显示 `synthetic_rgb`，说明使用了合成图像。探针通过后，在[工作站启动](#工作站启动)第 2 步选用同一份配置，再做真机只读试跑。

### 在 18013 对比普通 H50 的 20000 权重

按上表在服务器另开服务。工作站将下面的配置保存为 `config/local/h50-20000-18013.json`，探针和只读试跑都使用 `TASK=config/local/h50-20000-18013.json`。同一实验只需改 `policy_url` 和整数 `checkpoint_step`。

```json
{
  "profile": "h50-aligned",
  "policy_url": "ws://<policy-server-host>:18013",
  "exp_name": "full_delta_h50_aligned_v21_fp32_25k_seed42",
  "prompt": "Put the book on the bookshelf and the cup on the coaster.",
  "checkpoint_step": 20000
}
```

仅修改 JSON 不会切换服务器权重。若出现 `RTC profile mismatch`，按报错检查端口对应的模型和配置。
