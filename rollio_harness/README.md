# Rollio Harness

双臂 PiPER 书杯归位、倒水编排的独立 Python 包。当前可离线演练、回放、导出标注数据和拟合候选阈值。**没有已验收的双任务实机路径。**

| 项目 | 当前边界 |
| --- | --- |
| 书杯 H50 | 保留 control 和 training_rtc 两个候选实验名。最终分支、checkpoint 和策略 URL 均待选。 |
| 倒水 | 数据、训练、验收问题和中转位姿均为 PENDING。工具禁用，prepare 只能查看阻断点。 |
| Valen | 默认本地 GGUF，零样本可在 shadow 中识别待归位，不能确认成功。现场 LoRA、模型摘要、温度和风险阈值尚未验收。 |
| 交接 | 默认人工确认且双爪开度均至少 85 mm。开度不能证明空载。自主交接接口始终拒绝。 |

## 离线起步

使用 Python 3.11 或更新版本。包内的 `.venv` 已加入忽略列表。首次创建环境时在仓库根目录执行以下两行，需要本地缓存或软件源。

```bash
uv venv rollio_harness/.venv --python 3.14
uv pip install --python rollio_harness/.venv/bin/python -e './rollio_harness[data,test,rtc]'
```

日常验收无需网络、机器人、模型或 GPU。

```bash
cd /path/to/Rollio
source rollio_harness/.venv/bin/activate
unset PYTHONPATH  # 本 shell 隔离系统 ROS 的 Python 3.10 插件
export RUFF_CACHE_DIR="$PWD/rollio_harness/.ruff_cache"
pytest rollio_harness/tests -q
ruff check rollio_harness
python -m rollio_harness.cli check-config --mode shadow
python -m rollio_harness.cli prepare
python -m rollio_harness.cli prepare --already-arranged
python -m rollio_harness.cli check-config --mode live  # 预期拒绝，退出码 2
```

两种 prepare 都仅使用临时场景、模拟图像、模拟时钟和模拟人工确认，在内存配置副本中开启模拟写回。第一种依次访问书杯工具和倒水占位，第二种只访问倒水占位。两者均输出 `mock=true` 和 `SUBTASK_NOT_READY`，不会写入日常场景。默认文件中的 `allow_auto_commit` 仍为 false。

## 3D 任务指挥台

在仓库根目录运行。首次安装需要 npm、ffmpeg（含 libx264）、curl 和 unzip。建议使用支持 WebGL 2、AudioWorklet 和 H.264 的 Chrome。已有该环境时只需执行第二段。

```bash
unset PYTHONPATH
uv pip install --python rollio_harness/.venv/bin/python -e './rollio_harness[dashboard,voice,rtc,test]'
npm ci --prefix rollio_harness/dashboard --ignore-scripts
bash rollio_harness/dashboard/setup_voice.sh
```

```bash
env -u PYTHONPATH rollio_harness/.venv/bin/python -m rollio_harness.cli dashboard
```

打开 [本机指挥台](http://127.0.0.1:8765/)。命令行运行时 Ctrl+C 停止。如果使用本机临时服务 `rollio-harness-console`，用 `systemctl --user stop rollio-harness-console` 停止，或给第二个进程指定其他 `--port`。界面只绑定回环地址，不提供机器人控制、实机放行、故障解锁或权重切换接口。

### 视图与数据

- 默认回放 `output/书本和杯子归位` 第 0 条示教，初始画面停在第 30 秒或该段末帧。可用 `--dataset 目录 --episode 0` 加载其他同结构的双臂 LeRobot 数据。三路视频首次转为 H.264 4:2:0 并缓存在 `rollio_harness/runs/dashboard`，不改原数据。视频按相对时间跟随状态，末尾缺帧会提示，不能据此认定相机曝光严格同步。
- 拖动旋转，滚轮缩放，点击相机放大，再点画面返回。空格播放或暂停，左右跳转键定位双爪跨越 85 mm 的时刻。轨迹是整段示教的末端估算路径。12 个关节角和两侧开度取自反馈，使用本仓库 PiPER URDF 的固定变换和关节轴。外壳、夹爪末端偏移与双臂基座安装位姿为示意，不能用于碰撞判断或实机定位。
- 任务流程单独运行一次临时 `prepare` 演练，与示教录像没有因果关系。接入检查展示启动时的配置、模拟结果及可刷新的 Shadow 场景标记与最近一条 Valen 审计摘要，默认查 `rollio_harness/runs`，可传 `--run-dir`。审计摘要无现场图像或视觉检测框。
- 起步诊断从 `output/infer_logs/rtc_compare/tasks/*water*` 最近 36 份执行日志提取从零位附近开始的记录。从首条执行反馈计时，任一臂关节绝对值达到 0.05 rad 即为离开零位。未达到时只报告观察时长。启动后新增的日志需重启加载。
- 已有 collect 服务时，可加 `--observe --rollio-url ws://127.0.0.1:9100`。启动时只读订阅一个客户端槽位，页面再切换「现场观测」。画面超时或故障会撤下反馈。终止控制台释放订阅，切换回放不会断开底层连接。此模式不启动策略或发送动作。

### 本机普通话语音

点击「语音助手」再点麦克风，首次使用需授权。说一句后再点结束，最长约 5 秒。可以说「开始播放」「暂停回放」「下一个事件」「左腕视角」「返回三维」「隐藏轨迹」「打开起步诊断」「接入检查」「报告状态」。也可以输入文字、点快捷指令或使用顶部扬声器。仅识别约定的界面指令，暂停只作用于示教回放。

语音依赖可选。安装脚本校验并保存 Vosk 中文小模型与 Piper huayan 中文语音到 `rollio_harness/runs/voice`，外部模型和 npm 依赖不入库。可指定 `--voice-dir`。识别采用 16 kHz 单声道 PCM，音频只传给本机服务，在内存处理，不保存或上云。缺少模型时可用文字与快捷指令，合成优先用本地 Piper，缺失时尝试浏览器本地中文语音。

## 编排与故障

- `core/protocols.py` 定义评估、工具、场景、交接接口。外部 Thea 实现没有被导入或联调。每次调用 `Orchestrator.run` 只尝试一轮。
- PRE_CHECK 将初始书平放或杯在垫外的明确分类视为待归位，允许进入书杯工具。初始帧导出使用相同题面。evaluate_run 遇到 bad_placement 或 edge_or_outside 则判为失败。低置信度或证据不足始终拒识。执行中的 in_progress 不要求双爪张开。
- 只有两个目标类别都满足时才检查框置信度、几何一致性、安全清空、双爪开度、模型摘要和标定阈值，任何一项不达标均为 UNKNOWN。已确认归位可以跳过书杯工具。成功需两次独立观测的视觉判断一致，观测时间间隔至少 3 秒，且双爪开度达标。这是离散复核，无法证明间隔内每一帧都稳定。
- release_detected 或 confirm_close 触发在线检查。成功只发出早停请求。工具退出且没有故障后，独立的 evaluate_run 再做稳定复核。只有成功且允许自动写回才能调用 apply_confirmed_execution。待复核、错误放置、几何冲突或人工未确认均阻断后续工具。
- RTC 读取器优先处理同批故障，并在等待视觉响应时继续读日志。单次 rtc_rejected、瞬时 lag_hold 只记录事件。Harness 默认连续持位达到 1 秒或同轮第 4 次拒收才升级为故障，可通过 RTCEventWatcher 的 lag_hold_timeout_s 和 max_rejections 调整。超时按日志中连续持位样本的时间戳计算。独立硬件故障和带错误的 stop 仍立即阻断。运行故障直接写故障锁，已发出的 HTTP 调用可能完成审计，其结果不会解除故障。观察器只读 snapshot，缓存三路 640×480 RGB、14 维反馈和可用的末端高度。H.264 无错误且没有解出新图像时，沿用该路上次解码的 RGB 及其原始时间戳。解码报错禁止回退。时间倒退、未来时间戳、超过 250 ms 的陈旧反馈均拒绝。启动阶段允许等待完整流，最多 5 秒。
- dry 默认使用 `runs/dry/scene.json`，shadow 保留原 `runs/scene.json` 及其已有屏障。两个场景独立，原子写入并使用 flock。异常退出遗留的 .running 标记使下次启动进入复核。没有自动清锁、回零、张爪或故障重试。人工复核前保留同一运行目录。复核结束后归档原场景、标记和日志，再由操作员明确建立新场景。
- `state.audit.export_bundle(paths, dest)` 复制证据、设为只读并返回清单 SHA-256。将此摘要独立保存后传给 `verify_bundle(dest, digest)`。哈希校验不能替代签名。评估审计仅存请求摘要、阶段、时间、受控原因、标签及分数，不写图像、地址、密钥或响应正文。

指定历史日志在 `output/infer_logs/rtc_compare/s8/run_20261220_163618_execute_rtc.jsonl`。回放工具独立读取旧版非自适应日志中的指令和反馈。相对首个 tick，右爪在 119.564 s 释放，120.931 s 反馈向下穿过 85 mm。两条派生记录标注 source=feedback。历史自适应日志中的 release_detected 和 rtc_dispatch 的 confirm_close 原因仍可读取，后者只表示当时请求了复核。当前自适应客户端在松爪时继续正常调度，不再产生这两种事件，回放工具也不从自适应日志推导这些事件。

## 后续服务接入

1. 复制 configs 目录，通过 `python -m rollio_harness.cli --config 目录 check-config --mode dry` 验证。校验通过仅说明允许该模式。实际 dry、shadow 仍要求在 policies.json 选择分支，填入该分支的策略 WebSocket 地址和最终 step。training_rtc 的 step 必须大于 20000。
2. 从仓库根目录运行，shadow 从仓库 `robots/policy-client/src` 读取 SDK。沿用现有常驻 collect 会话，Harness 从不管理它。默认只读订阅 ws://127.0.0.1:9100，占一个客户端槽位，shadow 同时运行比较客户端时共占两个，默认上限四个。
3. dry 先收策略服务的二进制 msgpack metadata，复用现有 RTC 客户端的分支、step、实验、时域、图像及动作契约检查。默认调用原 compare 启动器的 dry 8 --adaptive，沿用它的 .lock、uv 环境及日志路径。dry 和 shadow 可在子命令后加 `--rollio-url ws://127.0.0.1:9107`。自定义地址时，因原启动器未提供透传参数，Harness 复用其 client_args 和独占锁，从本包环境以 --dry-run 直接启动原 RTC 客户端。shadow 订阅与 RTC 客户端使用同一地址。shadow 增加只读观测和视觉预检，只有明确未归位才进入相同 dry 分支。两者均不写入成功场景。早停通过 Event 协作，仅向自己启动的子进程发 SIGINT，未改原客户端。live 在连接前拒绝，改配置无法启用倒水或自主交接。
4. evaluator_valen.json 中 backend 可选 valen_4b_zeroshot、valen_4b_calib、deepseek、jev_api。后两种由调用方通过 make_backend 的 providers 注入 ReviewBackend，未注册则明确拒绝。Valen 默认使用 http://127.0.0.1:18020/v1/systemone，切换远程 GPU 服务器时将 mode 改为 remote，并设置 base_url 和实际模型别名。远程模式会向指定服务发送三张 JPEG 和状态。实现按 [SystemOne 协议](https://github.com/Valen-Team/Valen/blob/v0.4.2/scripts/validation/check_protocols.py) 解析按 ID 索引的 answers，要求返回同名 model。禁止重定向和自动重试。
5. 单次书杯请求只有五问。倒水单独保留 pour_verify。二维框仅用于否决明显冲突，当前启发式检查杯底中心相对杯垫框的位置，下沿容差为杯垫框高度的 15%，尚未现场验证。低置信度、灰区、缺字段或异常都无法成功。模型摘要是配置声明，HTTP 模型别名不能验证远端文件内容。切换标定模式前需单独核对部署文件。

## 数据与校准

对已按帧对齐的 LeRobot v2.1 数据操作。以下第一步在能读取指定书杯数据的机器上运行，输出目录需为新目录。

```bash
python -m rollio_harness.cli export-data \
  --dataset /data/rollio/datasets/piper/书本杯子归位-aligned-v21 \
  --out /tmp/piper-labels --left-mm 85 --right-mm 85
python -m rollio_harness.cli export-data \
  --index /tmp/piper-labels/candidates.jsonl --labels /tmp/reviewed.jsonl
```

读取 observation.state 的第 6、13 号元素（零起算，米），采集初始帧、双向跨阈值帧、每次开爪后 1 秒和 3 秒的帧，以及最后一帧。按实际 fps 取整换算，越界截到最后一帧并标注 _clipped。同一帧仅导出一次，保留所有选帧原因。无跳变也保留首尾帧，偏移帧是否稳定仍需人工标注。按同一 frame_index 解码三路视频，检查尺寸、帧数和 PTS。有双侧位姿时使用实际 z，缺失时省略。爪宽跳变仅产生候选，无法生成真值。人工标注文件每行提供 group_id 与 targets，后者必须覆盖配置中的五个问题。choice 和 noul 使用完整 probabilities 分布，bbox 使用归一化严格递增 xyxy。仅导出已标注样本。

输出 train.jsonl、calib.jsonl、test.jsonl 与 frames 同级，结构参照 [Valen v0.4.2 schema](https://github.com/Valen-Team/Valen/blob/v0.4.2/valen/data/schema.py)。随机种子 42，按 episode 分组，约 70/15/15，至少三个已标注 episode。固定本次拆分后再训练，标注集改变时不可把重新拆分的结果混入旧实验。

评估与拟合使用独立的预测 JSONL，每行例如 `{"split":"calib","episode_index":12,"label":0,"score":0.81}`。也可用原始 `answers` 和布尔值 `open_grippers` 替换 score，phase 默认为 evaluate_run。两种输入互斥。原始回答复用在线判定和 score_from_answers，离线评估不会发送 HTTP 请求。label 为人工确认的任务成功与否，score 为温度缩放前的联合成功分数。通过确定性检查且两个选择均为目标类别时，取两个获选概率、两个 choice confidence 与 noul 的最小值。其他类别和被否决样本计零。网络和运行故障应单独统计，不能标为任务失败。

```bash
python -m rollio_harness.cli eval-offline /tmp/calib-predictions.jsonl --fit
python -m rollio_harness.cli eval-offline /tmp/test-predictions.jsonl
```

拟合只接受 calib。按 episode 再拆分，用约三分之一拟合二元 NLL 温度 T，其余每个有负例的 episode 取最高负例分数。选择满足 `(误放行 episode 数 + 1) / (负例 episode 数 + 1) <= alpha` 的阈值，含并列分数时取严格高于边界的下一个浮点数。alpha=0.02 至少需要 49 个独立负例 episode 用于风险阶段，样本不足或阈值不可行时 tau_ok 为空。该控制依赖 episode 可交换性，不能保证分布变化后的现场风险。拟合输出只是候选，不自动改配置。

Test 可传 `--temperature T --threshold tau_ok`，默认 1 和 0.5。报告逐样本 Accuracy、FSR（误放行数除以真实负例数）、ECE、Brier、NLL、AURC。没有负例时 FSR 为空。正式接入仍需现场标定、独立测试、实机接口验收，以及倒水数据、模型和交接位姿。
