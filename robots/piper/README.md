# PiPER：FK、IK、控制器与 Rollio IPC 章节

## 采集质量修复（2026-12-01）

- 单/双 PiPER 配置只允许在控制组稳定跟随、permit 心跳有效时开始录制。
  单按 A 退出跟随、组故障或 permit 心跳丢失会把录制转为 Pending。健康跟随时 A+B 回零期间继续录制，下一次 X 停止；
  X 确认保存，Y 丢弃。Disabled/Park 期间仍能保存或丢弃上一条，但不能新建录制。
  Grip 松开只保持目标。开启 `record_home_training_actions` 后，训练动作包含 A+B 回零的实发关节目标、回零后的保持目标，以及夹爪目标开度和使能标记。使能为 0 时执行端应忽略开度。未通过动作校验的录制保留到 `recovery/`。
- Stop 使用收到的 permit 撤销时间裁定行时间边界，而不是控制器较晚轮询的时间。
  PiPER 训练动作保留最近目标，保存前检查因果样本、年龄、维数和有限值。启用对齐导出时，机器人状态和相机也有独立的年龄限制。
  校验失败不生成训练 episode；raw、视频与错误说明移入 `assembler.staging_dir/recovery/`。
  默认 staging 在 `/dev/shm`，恢复数据需在重启前复制到磁盘。
- 新录制输出：单臂 `output/xrobot-piper-v21-home-aligned`，双臂 `output/xrobot-piper-dual-v21-home-aligned`。
  历史 `output/xrobot-piper-dual` 未迁移。保存器拒绝混合不同版本/路径模板/采样率的目录。
- 修正 v2.1 版本字段、RGB 三通道、官方 episode_chunk/video_key 路径模板；视频目录
  使用完整 feature 名（如 `observation.images.wrist_left__color`）。补齐 tasks、episode stats、
  总视频/分块计数、连续 index/global_index 与 train split。图像统计来自解码 RGB，
  按 64×48 缩放后遍历像素；保存期间会增加解码开销。
- 离线三相机合成数据已用官方 LeRobot v2.1 + datasets 3.6.0 + PyAV 加载。
  真实相机 PTS 抖动仍需另行修复，尚未进行新的硬件采集验收。

## 单臂／双臂统一采集入口

所有模式均由 `rollio collect --config ...` 启动；Rollio 根据配置启动驱动实例、路由、编码器、assembler 和 storage：

| 配置 | 机械臂 | RGB 相机 | 训练 action |
|---|---|---|---|
| `config/xrobot-piper.toml` | 单臂 PiPER | 原单臂入口不强制相机，可按双臂配置添加相机设备 | 6 关节 + 夹爪开度 + 夹爪使能 |
| `config/xrobot-piper-dual.toml` | 双臂 PiPER，同一驱动两个独立进程 | 左腕、右腕、第三视角 | 左右各 6 关节 + 夹爪开度 + 夹爪使能 |
| `config/xrobot-nero.toml` | 单臂 Nero | 右腕、第三视角 | 7 关节 IK 目标 + 1 夹爪命令 |

以上入口使用 LeRobot v2.1、30 fps。单臂 PiPER 写入 `output/xrobot-piper-v21-home-aligned/`，避免与原 MCAP 输出目录混用。原 `xrobot-nero-paxini-dual-rgb-collect.toml` 保留为作者的 MCAP／触觉参考配置；其中 dual-rgb 表示两台相机，不是双臂。

```bash
cd /home/www/Rollio
source config/local/rollio-runtime-env.sh
rollio collect --config config/xrobot-piper.toml
# 或：
rollio collect --config config/local/xrobot-piper-dual.toml
# 或：确保 rollio-device-agx-nero 已安装并在 PATH 中
rollio collect --config config/xrobot-nero.toml
```

每次只运行其中一个项目。上述是完成现场配置后的启动命令，PiPER 启动及正常退出都会主动回 Home。源代码变更后需统一重建 Rust 组件，尤其不能混用旧 controller/router/assembler 二进制。双臂配置的两台腕部 D405 使用 `rollio-device-realsense`，第三视角 LRCP IMX586 使用 `rollio-device-v4l2`（本机节点以 `config/local/xrobot-piper-dual.toml` 的 `third_person.id` 为准）。三路均只配置 color，YUYV 输入、CPU 编码、640×480、30 fps，不录深度。每台硬件须实际支持这个 profile；同时检查 USB 带宽及掉帧。

### 首次现场配置

- 本机配置的左 `can0`／右 `can1` 要与实际连接核对。辨认两台实体后，逐侧填写 `id`、`interface` 和自己的 `limits_report`，不能把一台设备报告复制为另一台的实测报告。
- 双臂配置的 `wrist_left`／`wrist_right` 按 RealSense 序列号绑定，`third_person` 按 V4L2 捕获节点绑定；原测试机的 `/dev/video14` 支持 YUYV 640×480@30。本机 `third_person` 使用 `/dev/v4l/by-id/…` 路径，插拔或换机后需核对实际节点和格式。Nero 新入口仍按各自相机序列号配置。相机安装位置由配置定义。
- 每台 PiPER 的 `[devices.kinematics].tcp_pose` 是法兰到 TCP 的 `[x,y,z,qx,qy,qz,qw]`，单位米／xyzw。当前两侧均 `[0,0,0.133,0,0,0,1]`；省略此表兼容原默认值。FK、IK、雅可比和手柄锚点使用一致的 TCP。`check-fk` 仍比较裸法兰；独立有限运动 CLI 保留原默认工具，不会自动读取项目配置中的自定义 TCP。
- 两侧默认 100 mm 夹爪、1 N m 设置、六轴零位 Home、JS 200 Hz，同向基座映射。夹爪参数仍与每侧设备报告及现场读数核对。

辨认硬件并保证空间适合后，由操作者执行查询和配置验证：

```bash
read -r -p "左臂实际 CAN 接口: " PIPER_LEFT_CAN
read -r -p "右臂实际 CAN 接口: " PIPER_RIGHT_CAN
rollio-device-piper inspect "$PIPER_LEFT_CAN" --output robots/piper/device-info-left.json
rollio-device-piper inspect "$PIPER_RIGHT_CAN" --output robots/piper/device-info-right.json
cameras/build-amd64-debug/realsense/rollio-device-realsense probe --json
rollio-config validate --config config/local/xrobot-piper-dual.toml
```

两份报告应完整，分别核对固件、关节范围和夹爪行程。`validate` 检查配置，不证明 CAN 左右对应、序列号或实体安装正确。相机、Nero 驱动的安装与现场设备在线状态需要另行确认。

### 手柄与录制

双臂共用一个模式组：四个通道均报告 Disabled 且稳定 3 s 后，右 A 按住至少 150 ms 再松开，等待四路 CommandFollowing。先松开 Grip，再分别握住捕获各自 TCP 锚点。左 Grip/Trigger 控制左臂/爪，右手控制右臂/爪。松开左 Grip 只让左臂保持；右臂继续跟随。重新握左 Grip 重新锚定左侧，不改右侧锚点和 IK 缓存。Trigger 独立于 Grip。

健康跟随中的右 A+B 请求双臂 Home。启动和正常退出仍自动 Home；两侧独立规划，无双臂碰撞规划。夹爪退出跟随可能失能，收尾前放下物体。A+B 不是硬件急停。

| 左手操作 | 共用 episode 行为 |
|---|---|
| X 第一次 | 开始双臂和全部相机的同一条录制 |
| 右手 A+B（健康输入／路由） | 停止跟随并回 Home；已有录制继续，回零结束后仍继续 |
| X 第二次 | 停止采样，进入 Pending，包括 A+B 之后 |
| X 第三次 | 确认保留，等待全部视频结束后保存 |
| Y | 丢弃正在录制或 Pending 的 episode |
| X+Y | 不触发单独 X/Y 操作 |

终端录制状态显示 `dataset_episode=N`，表示当前准备保存的数据编号；空目录从 0 开始，
丢弃或保存失败不占号，下次开始仍使用该编号。成功保存后按连续的磁盘编号加 1。
`[SAVED]` 会读取保存元数据核对实际编号；内部消息仍使用唯一的采集尝试编号，
诊断日志中明确标为 `recording_attempt`，避免迟到的视频包或确认消息混入下一次录制。

X/Y 沿用作者的按住至少 150 ms、释放后才能再次触发的规则。开始录制前先进入跟随，等各侧反馈、动作和相机流就绪。原始请求 TCP 及实际发送的关节和开度命令保留在 `raw/`。新版 PiPER 双臂训练向量为 16 维，按左、右各六轴目标、夹爪宽度、夹爪使能排列。Nero 的 `joint_position_ik` 是有限 IK 目标。

普通松 Grip 不结束录制。健康 A+B 后，组许可心跳携带仅允许已有录制继续的标记，不能用于启动录制或驱动运动；回零完成后的 Disabled 仍等 X 停止。关节和夹爪动作按事件保留最后实际发送值，真实反馈和相机时间新鲜度检查保留。活动跟随发生输入／路由故障或意外成员模式变化时，组撤权，并请求幂等 Stop：Recording→Pending，不开始新集、不自动保存、不自动恢复运动。驱动子进程退出时主控先停止录制，广播 FaultShutdown，再 Shutdown；健康 PiPER 跳过退出回零。本机错误也继续走原来的控制器停机路径。

LeRobot assembler 正常退出或故障退出时，把尚未确认的机器人原始采样、已收到的视频包及恢复清单保留在 `assembler.staging_dir/recovery/`，不加入有效数据集。双臂默认位置为 `/dev/shm/rollio-xrobot-piper-dual/recovery/`，属于临时内存盘，重启会丢失，需及时复制。故障过程中只能保留已收到的数据；相机包可能不完整，恢复目录不是可直接训练的 LeRobot episode。强制杀死 assembler、断电或磁盘错误无法保证恢复。

### 离线数据检查

本机双臂写入 `output/xrobot-piper-dual-v21/`。公共检查器从元信息读取通道名及动作维度，适用于单臂 PiPER、双臂 PiPER和单臂 Nero，不写死左右设备名。需要 PyArrow，视频检查还需要 ffprobe：

```bash
python scripts/check_episode_alignment.py output/xrobot-piper-dual-v21 --episode 0
# 原脚本路径仍可用，转调同一实现：
python robots/piper/scripts/check_dual_alignment.py output/xrobot-piper-dual-v21 --episode 0
```

机器人每行使用统一 30 Hz 时间网格，选取该时刻之前最近的真实样本；开始前样本的相对时间允许为负。检查器核对落盘值与原始样本，默认关节年龄 ≤15 ms、任意两臂反馈时差 ≤10 ms、其他流年龄 ≤100 ms；视频检查尺寸、PTS 顺序、帧间隔和对时间网格的覆盖，默认容差 100 ms。任一缺失或超限返回失败；各阈值可由命令行调整。

这些检查验证软件时间戳和数据完整性，不代表三台相机与两台机械臂硬件同步曝光／采样。先用一条短真机 episode 检查画面对应、左右方向、Grip 独立性和时间对齐，再批量采集。

## xrobot 遥操作：从手柄到 PiPER（2026-11-29）

入口是仓库根目录的 `config/xrobot-piper.toml`。它只配置 xrobot 和单台 PiPER，包含手臂、夹爪两条路由。已有真机证据是独立关节 IPC，以及请求 link6 上升 30 mm 后，由实测关节角计算的 FK 高度增加 29.481 mm。上次正常退出时模式为 0。本章新增的双通道手柄联动仍待现场验证。

### 当前工具点与 Home

夹爪最大开度是 100 mm。工具长度单独按操作者给出的 133 mm 设置：从 link6 法兰原点沿**法兰局部 +Z**到指尖平面中心，姿态继承法兰。Pinocchio 注册固定工具帧 `piper_gripper_tcp`，FK 发布、Grip 锚点、笛卡尔目标、IK 误差和雅可比都用这个点。`check-fk` 仍用裸法兰与固件比对。旧 link6 绝对位姿不能作为新 TCP 目标直接重放；实物工具方向和旋转中心待现场核对。

手臂 Home 为 J1..J6 = [0,0,0,0,0,0] rad。健康跟随中 A+B 撤销许可并对手臂发一次 Park 请求；从实测角度用既有 JS 位置控制回位。与 Nero 的 3 s 线性参考不同，PiPER 用原有五次轨迹，名义 3 s，按设备速度和加速度限制延长；轨迹结束后固定发送 Home 目标 1 s，再正常回复 Disabled，固件保留最后位置目标。项目显式启用 `motion.home_on_start=true` 和 `motion.home_on_exit=true`。启动先经同一 JS 控制器回 Home，再回复模式 0；正常 IPC shutdown／Ctrl+C 退出前再次回 Home。回位期间报告 Park(5)，丢弃手柄运动目标并继续发布实测状态。退出回位可用再次发送终止信号取消。普通 Disabled 和失联仍撤权保持；反馈、通信或控制故障直接走原有停机路径。夹爪按原有退出流程失能，项目通过 `allow_enable=true` 在启动时自动使能六轴。这些新增回位尚待现场验证。

按操作者 2026-11-30 的新要求，主机主要约束发出的关节目标，不再因为实测关节角超出报告范围而拒绝启动、进入跟随、持续跟随、退出保持或 Home。实测角原样用于 FK、状态发布和诊断；IK 初值单独投影到合法范围。所有正常位置发送路径（含接管、退出保持和 Home）会把目标裁剪到报告范围内，按合法的 0.001° CAN 刻度编码，并保持相邻发送目标的 7° 增量限制。首个命令以实测角在合法范围内的投影作为增量参考；不承诺越界实测角与首条合法命令之间也满足 7°。无效数值、过期反馈、固件／驱动故障、掉使能、时序和取消检查保留。硬件限位、编码器零点和设备报告不变。

之前的“先移动 J2/J3 到 ±1° 再进入跟随”已删除；零位附近的实测残差不会再触发这一额外动作。Home 目标仍为六轴全零，夹爪开度 100 mm、TCP 偏移 133 mm、JS 200 Hz 均保留。输入的有限越界关节跟随目标会饱和到边界；非法数值仍拒绝。普通有限运动 CLI 仍校验用户指定的最终目标、速度及加速度。

Home 按 Nero 的定时参考／保持策略完成：执行既有 JS 五次轨迹（名义 3 s，按 PiPER 速度和加速度限制延长），随后固定发送 Home 目标 1 s，再结束回位阶段。不再要求 ±0.5°、连续静止 0.3 s 或固件报告到达，不会仅因残余位置误差触发超时急停。日志输出 `completion_policy=timed_reference_and_hold`、`arrival_verified=false`、最终六轴反馈及 `feedback_minus_target_deg`，明确记录误差而不把完成发送当成实物精确到位。健康反馈、使能／模式、发送目标限位、循环时序及取消检查保留。此策略用于启动、A+B、正常退出的 Home；普通有限 CLI 运动仍保留原有到位验证。

### 连续 TCP 跟随：横移、姿态与排查

连续 `end_pose` 由 `tracking_ik.py` 从上一个已编码的关节目标解一步；有限运动 `move-pose` 仍用 `ik.py`。每条新位姿最多推进每轴 1°，没有新消息就保持。能在这一步同时达到位置和姿态时优先用完整解，否则在合法关节范围内用阻尼最小二乘追踪 **133 mm TCP**，再用编码后的角做 FK 验证。此时姿态是软目标，权重为 0.04 m/rad，没有硬性角误差保证。在反馈落后时，新目标也不能继续扩大已超过 7° 的关节领先量。这些是关节参考约束，不是物理速度或避碰保证。

离线双向横移／反向、转腕及反馈滞后回归（始终不打开 CAN）：

```bash
robots/piper/.venv/bin/python -m unittest discover -s robots/piper/tests -p test_tracking_ik.py -v
```

现场如需区分手柄映射、IK 和电机跟踪，在**下一次正常启动**前设置 `export ROLLIO_PIPER_TRACE_TCP=1`。跟随时 `rollio-logs/device-piper.log` 每半秒最多输出一行 `PiPER TCP trace:`。比较不同时间的 `requested_mm`（路由来的目标）、`sent_fk_mm`（实际发送的关节参考换算的 TCP）和 `feedback_fk_mm`（发送前反馈换算的 TCP）。三者都是 base_link 的 XYZ，单位 mm；模型吻合不能证明实物指尖标定准确。`ik_angle_error_deg` 是 IK 目标相对请求的姿态误差，不是实测角误差。

### 先读按钮，再看谁执行动作

右手是模式和运动控制器。xrobot 把每帧按键位、Grip、Trigger 和位姿发给 Rollio。共享协调器 `teleop-router/src/coordinator.rs` 中，`observe_controller_input` 区分 A 和组合键，`tick` 处理按住时间，`observe_member_mode` 收集两路设备回复。每个成员各有一对 `control/mode` 请求和 `info/mode` 回复。等待模式切换时，组许可关闭。

| 操作 | Nero 参考配置 | 本章 PiPER 配置 |
|---|---|---|
| 右 A 按住至少 150 ms | 从 Disabled 稳定 3 s 后进入 CommandFollowing，之后在 Disabled 和 CommandFollowing 之间切换（不使用 FreeDrive／重力补偿） | 手臂先完成启动回 Home，再报告 Disabled。两通道均为 0 并稳定 3 s 后，A 请求两路进入 CommandFollowing；两路回复 3、输入与路由健康后开放许可。再单按 A 请求两路回到 0。长按只触发一次，须松开才能再次切换 |
| 右 B 单按 | 无绑定 | 无绑定 |
| 右 A+B | 同帧识别后立即撤权、解除 Grip 门控，向组成员请求 Disabled；Nero 的设备端将七轴沿 3 s 轨迹移到其折叠姿态，夹爪在进入 Disabled 时主动张到 100 mm | 同一套撤权流程。健康跟随时手臂返回六轴全零 Home；夹爪若已发过宽度命令则发送一次失能。两键都松开后才能重新按 A。夹持物可能因夹爪失能而掉落 |
| 右 Grip | 阈值 0.7，按住时驱动相对位姿 | 相同。重新获得许可后先松开 Grip，再握住捕获新锚点 |
| 右 Trigger | 独立于 Grip，发布宽度目标，参考项目使用 parallel_mit | 同一映射，发送 parallel_position。松开为 100 mm、半按为 50 mm、按到底为 0 mm。一旦组许可开放，即使 Grip 松开，夹爪也可运动 |
| 左 X / Y | X 触发采集状态流转，Y 放弃当前 episode | 复用同一采集控制。左 X+Y 无单独动作 |

Nero 的“回位”发生在设备收到 Disabled 后。Nero 的 `runtime/arm.py` 定义了自己的 `DISABLED_HOLD_Q`，`runtime/gripper.py` 定义了入模式时张爪的动作。PiPER 区分主动回 Home 和普通撤权保持。逻辑模式 0 也不能说明六个关节电机的使能状态。A+B 是软件模式请求，现场急停使用物理急停。

### 数据流及文件分工

```mermaid
flowchart TD
    XR["xrobot 右手柄"] -->|pose| R["相对位姿路由"]
    XR -->|input| G["控制组协调器"]
    G -->|Grip 门控| R
    G -->|Trigger 开度和许可| W["夹爪路由"]
    G -->|两路模式请求| D["PiPER 设备进程"]
    R -->|end_pose| D
    W -->|parallel_position| D
    D -->|TCP 实测关节 FK| R
    D -->|开度反馈| W
    D -->|两路模式回复| G
```

1. **手柄坐标。** `robots/xrobot/src/bin/device.rs` 从 SDK 接收帧。`transform.rs` 用与 Nero 相同的基变换把原始 XR 平移变为 `(-z, -x, y)`，旋转用 `B R Bᵀ`。同一帧的 pose 和 input 共用主机时间戳。坐标轴相对操作者和实际底座的朝向仍需现场核对。
2. **锚点。** `teleop-router/src/lib.rs` 的 `RelativeMapper` 在 Grip 首次有效时保存手柄位姿和 PiPER 的新鲜 TCP 反馈，第一条目标就是当时的 TCP 位姿。本配置在基座坐标系中做相对映射，平移比例为 1。若手柄从锚点抬高 2 cm，目标是机械臂锚点高度加 2 cm。旋转满足 `R目标 = R手柄当前 × R手柄锚点ᵀ × R机械臂锚点`。松 Grip 触发保持；下次握紧从新的实测位姿开始。
3. **手臂输出。** 路由发 `piper/arm/commands/end_pose`，格式为米和 xyzw 四元数。`ipc/transport.py` 接收，`command_runtime.py` 检查时效，`targets.py` 用 IK 更新六轴目标缓存。统一 `ArmController` 下的 JS 控制器按名义 200 Hz 发送；每轴每周期最多改变 7°。这是相邻发送指令的增量上限。Nero 为七轴、250 Hz、5°。手柄根据新帧发布，收到手柄的频率可以与 200 Hz 不同。手臂相对路由直接转发目标。当前末端为 base_link → piper_gripper_tcp，逐关节 MIT 留在独立控制器中。
4. **夹爪输出。** 协调器计算 `开度 = (1 − Trigger) × 0.10 m`，夹爪路由在组许可有效时发 `piper/gripper/commands/parallel_position`。和 Nero 一样，现有通用夹爪路由启动时检查当前反馈与目标的间距；超过路由参数 20 mm 时走已有的首次对齐，随后直接转发。设备端 `backend.py` 使用同一 SDK 连接发 0x159 宽度帧。宽度分辨率 0.001 mm。配置中显式选择 `gripper_effort_nm = 1.0`，来自已安装 SDK 的宽度示例，单位 N·m；Nero 的力参数以 N 表示。首个有效宽度命令包含夹爪使能位。启动和进入模式本身不发宽度；退出后的失能帧不做清错或置零。
5. **进程分工。** `controller/src/runtime_plan.rs` 启动设备、一个组协调器和两个配对路由。`control-server/src/ipc.rs` 负责 UI 的 setup / episode 控制。手柄的逐帧运动目标由路由进程直接写共享内存。模式回复表示设备进程进入相应逻辑状态，固件 JS 标记无法由通用状态帧确认。

`rollio-types/src/config.rs` 把项目配对转换为运行时主题，并传递新组配置 `toggle_disabled_following = true`；默认值沿用 Nero 的 FreeDrive 切换。PiPER 的 `query.py` 按 controller 启动校验要求提供完整路由参数。关节速度和加速度取自本工作区设备报告，其余路由调参沿用 Nero；现场设备限位仍由运行时重新查询核对。启用夹爪写入会核对项目开度、已审核报告和现场 `max_range_config` 三者一致。当前保存报告与项目配置均为 100 mm。旧只读配置及未指定夹爪扭矩的手臂调试配置保留原用途。本配置没有使用 Nero 专属的七轴派生 IK 录制通道。

### 验证顺序

**1．离线。** 在完整可构建的源码中先运行 Rust 的项目配置和按钮测试。此处的 PiPER 虚拟环境已通过假设备的跨进程 iceoryx2 测试，覆盖关节、末端、切换前旧命令丢弃、夹爪三档开度及退出失能。真实 SDK 的编码器在模拟传输层上产生了 35 mm 对应的宽度帧。Rust 工作区测试当前受子模块及构建依赖缺失阻挡。运行下列 Rust 构建与测试时应使用完整子模块、Git LFS 对象、Rust 1.88+ 的开发副本，并停止现场采集进程（仓库已有部分 Rust 集成测试会发布全局 shutdown）。

```bash
cd /home/www/Rollio
./build.py test --lang rust --no-coracam
./build.py build --no-coracam
```

**2．现场启动。** 在已具备本次构建产物及 XRoboToolkit PC Service 的主机上，先确认头显已连接、手柄有有效追踪。关节 IPC 和 +Z 已有实测，本章不要求重做小位移验收。沿用此前的现场只读检查获取当前模式、使能、关节实测值和限位；只有当前状态需要时，才由操作者按既有准备流程处理。启动会主动回六轴全零 Home，退出也会回 Home；启动前确认该路径可通行。先空载测试夹爪，只运行一个 PiPER 驱动实例。项目设置 `allow_enable=true`，启动会自动使能六轴并回 Home；初始角度越界可直接进入回位，跟随阶段仍检查限位。以下从仓库根目录运行。

```bash
cd /home/www/Rollio
source config/local/rollio-runtime-env.sh
rollio collect --config config/xrobot-piper.toml
```

**3．看模式。** 在另一个终端、同一源码根目录运行只订阅模式的命令。启动会主动回 Home，手臂回位期间为 5，回位发送阶段结束后 arm、gripper 都是 0；B 单按保持 0。稳定 3 s 后单按 A 至少 150 ms 并松开，等待都到 3。此时保持 Grip 松开也可能出现夹爪动作，完全松开的 Trigger 会请求张开。按 A+B 观察两路回到 0。若接管期间报错，保留设备日志，检查最新反馈后再继续。

```bash
robots/piper/.venv/bin/python robots/piper/examples/subscribe_state.py --modes --channel both --count 60 --timeout 45
```

**4．区分关节、末端和夹爪。** 此手柄只提供位姿，无法单独指定 J6。独立关节目标消费已有真机记录及本章离线回归。现场联调重新进入 3 后，先松开再握住 Grip，手柄保持静止，观察首次锚定。只做一次容易辨认的平移，核对 TCP 的方向与六轴反馈；随后松开 Grip 并移动手柄，机械臂应保持，再握紧应从新锚点继续。单独转动手腕核对姿态方向。最后松开 Grip，在空载下逐渐半按、按到底和松开 Trigger，观察实际开度随 50、0、100 mm 目标变化。夹爪遇物时实际开度可与目标不同。下列订阅命令可以在动作期间分别使用；`--live` 只显示本次订阅开始后带新时间戳的样本。

```bash
robots/piper/.venv/bin/python robots/piper/examples/subscribe_state.py --live --channel arm --count 100
robots/piper/.venv/bin/python robots/piper/examples/subscribe_state.py --live --channel arm --pose --count 100
robots/piper/.venv/bin/python robots/piper/examples/subscribe_state.py --live --channel gripper --count 100
```

结束时记录两路返回 0 的回复、驱动的 following session 摘要及夹爪最终反馈。若到 3 之前就退回 0，先看协调器的成员回复、输入健康、路由健康及设备接管错误；若两路已到 3 而手臂不随动，先核对 Grip 释放再握紧、pose/gate 时间戳及 TCP 反馈。关节测试辅助发布器只用于独立关节会话，遥操期间由路由独占目标来源。

## 按 Nero 纠正额外停机门槛（2026-11-28）

最新用户选择：**去掉额外平滑器和小范围调试限制，正常 J/JS 位置流每轴每周期最多变化 7°**。
7° 是用户指定参数；Nero 原码仍为 5°。默认控制器 JS、主机周期 200 Hz 不变。

用户明确要求以 Nero 为参考。此前自行添加的漂移阈值既没有 Nero 对应实现，
也没有这台 PiPER 的实测依据，不能作为“移植 Nero”的一部分。
本次改动只在代码和假后端验证中完成，尚未运行真实机械臂。

| 文件 | 本次纠正 |
|---|---|
| `startup.py` | 删除启动漂移超过 0.5° 就停止的判断；前后角度和最大漂移保留作诊断。 |
| `controllers/js.py` | 删除规划起点/接管漂移 0.05° 门槛；保留 JS 请求及通用反馈检查。 |
| `controllers/position.py` | 删除规划起点/启动偏移 0.5° 门槛及反馈跟踪差 2° 停机；增加 Nero 的发送增量约束。 |
| `motion.py` / `controllers/move_j.py` | 删除进入限位的 ±0.25° 反馈走廊、反向偏移停机和 0.1° 起点门槛。 |
| `targets.py` / `controllers/position.py` | 删除二阶平滑器及其额外低速上限，持续跟踪直接取缓存目标，再限制发送增量。 |
| `motion.py` / `cartesian_control.py` / `examples/send_arm_command.py` | 删除 5°、5 mm、2° 范围限制及额外的 0.1 rad/s、0.2 rad/s² 上限；有限轨迹仍检查设备报告的速度/加速度。 |
| `tracking_ik.py::track_pose` | 持续跟踪只求解和验证 IK 目标，不再为了收目标而构造固定 3 秒轨迹或套用有限轨迹速度检查。 |

发送约束对应 `robots/nero/src/rollio_device_nero/runtime/arm.py` 的
`MAX_COMMAND_JOINT_DELTA_RAD=pi/36`、`_clamp_p_des_to_max_joint_delta` 及其调用处：
沿用这套增量算法，但 PiPER 的参数已按用户要求改成 **7°**；第一次参考当前实测角，
之后参考上一条成功发送调用的目标。目标从 0° 改为 20° 时，参考可依次发送 7°、14°、20°。
缓存保留原始目标，后续周期继续朝它推进。PiPER 适配为六轴并按 SDK 的 0.001° 单位取整；
这不是反馈容差、实际速度保证或固件接收确认。离线测试直接提取 Nero 的纯函数，
确认其原参数是 5°，再仅在测试命名空间设为 7°，对照两边算法；没有修改 Nero 源文件。

仍然存在的差异必须明确区分：

| 内容 | 依据/当前边界 |
|---|---|
| 设备报告的关节目标限位、六轴和 SDK 单位、故障/使能/模式、反馈时效和发送错误检查 | PiPER 硬件与协议适配；没有改成允许向设备发送越界或无效目标。 |
| JS / 200 Hz；共同 `ArmController`、独立 J/JS 与未来逐关节 MIT | 用户选定方向；Nero 目前是七轴 MIT / 250 Hz，不能复制它的增益和模式字节。 |
| 目标缓存、IK 热启动、有限部分解、每周期命令增量约束 | 参考 Nero 对应流程；实际几何、编码和 IK 残差仍分别验证。 |
| 连续目标的二阶平滑器与额外低速上限；5° 新目标范围、5 mm / 2° 末端调试范围 | **已按用户要求移除**；持续流不再对稀疏关节目标额外滤波；连续 TCP 求解的步长和领先量见上方“连续 TCP 跟随”。 |
| 有限运动的五次轨迹、到达误差阈值/观察时间、执行超时、循环卡顿检查、专用 1% `enter-limits` | 既有 PiPER 调试/验收流程，**不是 Nero 的同名功能**，也不保证真机精度或速度。 |

持续跟踪路径现在是：有效目标/IK → 最后有效目标缓存 → 7° 命令增量裁剪 → SDK。
没有二阶滤波，不再额外施加 0.1 rad/s、0.2 rad/s²。它也不是完整的速度/加速度规划器。
`move-joints` / `move-pose` 显式指定的 `--duration` 仍生成单次五次轨迹，按设备报告验算速度/加速度；
保留现有 0.5～30 秒时长和到达/超时规则。专用 `enter-limits` 仍是固件规划的固定目标普通 J，
保持 1% 和原轮询周期，已删除其 5° 总位移限制；不将它说成连续 JS 跟踪。

因此本次修正不等于整套控制已经与 Nero 完全一致，也没有证明此前 J5 偏移的物理原因。
最新现场操作已经请求停止，先读取当前状态；不要从旧预览角度直接重发运动或自动复位。
最新修改后 PiPER venv 276 项测试通过，项目 Python 检查（系统环境跳过的 40 项由 venv 覆盖）
和显式文件 Ruff 检查通过；没有操作 CAN、发布现场控制命令或自动复位。

这一章回答：**已知六个实测关节角，机械臂末端现在在哪里、朝向哪里？**
FK 的输入是六个关节角，输出是末端位姿。下面的 IK 章节反过来，根据期望末端位姿求关节角，
再通过统一 `ArmController` 交给所选控制器执行，目前默认 `JSController`。MIT 控制器留待后续优化。

## 参考 Nero 的地方

| 分工 | Nero | PiPER 本章 |
| --- | --- | --- |
| 几何模型 | `assets/nero_description.urdf` | `assets/piper_no_gripper_description.urdf` |
| 计算 FK | `gravity.py` 中的 `NeroModel`，使用 Pinocchio | `kinematics.py` 中的 `PiperModel`，使用 Pinocchio |
| 用实测角度计算 | `runtime/arm.py::_publish_states` | `runtime.py::StatePump.step` |
| 发布位姿 | `Pose7`，位置 + 四元数 | 相同的 Rust/Nero Pose7 布局和 topic 规则 |

Nero 模型还服务于其重力补偿；本章只实现 PiPER FK。Nero 的七轴参数、夹爪长度、
AIRBOT 坐标校准和控制参数不适用于这台 PiPER。

```mermaid
flowchart TD
    A[PiPER 上报六轴角度] --> B[kinematics_feedback.py：三对关节帧时效检查]
    B --> C[runtime.py：同一组实测角度 rad]
    C --> D[joint_position：JointVector15]
    C --> E[kinematics.py：PiperModel / Pinocchio]
    U[官方六轴 URDF] --> E
    E --> F[end_effector_pose：Pose7]
    D --> G[ipc/transport.py：Rollio 状态总线]
    F --> G
```

## 位姿的具体含义

输出顺序为 `[x, y, z, qx, qy, qz, qw]`。前三项单位是米，后四项是单位四元数，表示朝向。
当前运行时坐标关系为 `base_link → piper_gripper_tcp`。下述旧验证记录使用 link6，见本章开头。
关节输入始终是六个实测弧度值；URDF 已包含零位偏移，不重复叠加，也不把测量值裁剪到命令范围。

采用官方 ROS 仓库的新版无夹爪模型，适用 S-V1.6-3 及以后固件，与你此前确认的 S-V1.9-0 对应。
本章不自动查询或识别固件，不支持旧版几何。模型来源、固定 revision、SHA256 和 MIT 许可见
`src/rollio_device_piper/assets/NOTICE`、`PIPER_ROS_LICENSE`。
URDF 的限位、速度、质量和惯量没有被当成已验证的硬件控制参数；运动仍使用设备实际上报的限制。

## 每个文件的作用

- `kinematics.py`：独立计算模型，提供 `forward_kinematics(q)` 和 `end_effector_pose7(q)`。
- `kinematics_feedback.py`：只收 CAN 反馈，逐帧检查时效并转换单位；不发控制或查询帧。
- `fk_check.py`：把本地 FK 与固件直接上报的末端位姿对照。固件反馈来自 `0x2A2..0x2A4`，
  不是调用 SDK 的主机 FK 后再与自己比较。
- `runtime.py`：使用同一组关节测量和原始接收时间发布关节状态、FK 位姿。
- `config.py`、`query.py`：允许并说明 `end_effector_pose` 状态；仍不声明 IK 或 IPC 运动命令。
- `ipc/types.py`、`ipc/transport.py`：定义并发布 64 字节 Pose7，兼容 Rust 与 Nero。
- `cli.py`：提供离线 `fk` 和只读 `check-fk` 入口。
- `examples/fk-read-only-device.toml`：本章只读配置；`examples/subscribe_state.py --pose` 接收位姿。
- `pyproject.toml`、`uv.lock`：记录 numpy、Pinocchio 依赖及模型打包资源。
- 新增/扩展测试：模型对照、单位与朝向、缺帧/过期/时间偏差、只读连接清理、配置和跨进程 Pose7。

## 现在怎样现场验证

先在本目录更新依赖（开发过程中已在本机完成）：

```bash
cd /home/www/Rollio/robots/piper
uv sync --locked
```

纯离线例子（这里的六个零只是数学输入，不是让机械臂回零）：

```bash
.venv/bin/rollio-device-piper fk --joints-rad 0 0 0 0 0 0
```

CAN 已正常接收反馈时，让机械臂保持静止，读取当前姿态进行对照：

```bash
.venv/bin/rollio-device-piper check-fk can0 --timeout-ms 5000
```

命令不使能、不切模式、不回零、不发位置或停止指令。它不要求 STANDBY，
用当前测量值比较三组不同的反馈，各组约间隔 0.1 秒。看 `comparison_passed`、
`stationary`、各组 `position_error_m` 和 `rotation_error_deg`。
差异超过 2 mm / 0.5°，或观察到任一关节变化超过 0.1°，返回非零退出码并列出原因。
这些阈值用于发现模型/单位/坐标问题，不是独立测量的物理精度保证。

每一帧必须不超过 0.2 秒，组内最大时间差不超过 0.03 秒；CAN 没有共同采样编号，
所以这仍不是严格同步测量。只在一个静止姿态通过，也不能代替多姿态/实际 TCP 标定。
超时说明没有收到足够完整、新鲜的帧，不能据此认定必须回零或先使能。

对照通过后，可用两个终端看 Rollio 状态链路：

```bash
# 终端 1：持续只读发布，Ctrl+C 退出
.venv/bin/rollio-device-piper run --config examples/fk-read-only-device.toml
```

```bash
# 终端 2：接收十条末端位姿；不连接 CAN
.venv/bin/python examples/subscribe_state.py --channel arm --pose --count 10
```

对应 topic 为 `piper/arm/states/end_effector_pose`。本章改动集中在 `robots/piper`。
现有 MOVE J 参数 `move_mode=1 / is_mit_mode=0` 保留；用户已选择普通控制默认 **200 Hz**。
50 Hz 保留为显式对照选项；200 Hz 已有一次小幅普通 MOVE J 的现场主机调度及运动记录，详见文末。
配置中的 250 Hz 是只读状态轮询频率，不代表更换运动模式。

## 验证范围与后续

离线测试比较官方 URDF/Pinocchio 与已安装 SDK 的现代 DH 模型，并测试 Pose7 的跨进程接收。
测试只用假 CAN 或 SDK 内存解析，不访问真实 CAN。

2026-11-28，用户已在 can0 上完成首次静止姿态对照：三组 `comparison_passed=true`，
`stationary=true`，观察到的关节变化为 0°；本地模型与固件的位姿差均约为 **0.07525 mm / 0.00259°**，
最大反馈帧时间差约 **0.599 ms**。该记录证明这一个姿态下的模型一致性，尚未完成多姿态验证、
夹爪 TCP 标定或独立物理精度测量；真实硬件的 IPC 发布结果也尚未反馈。

IK 的执行链路见下节：期望位姿 → 求六轴关节目标 → 轨迹/限位检查 → 统一控制接口。

参考：[PiPER 官方模型版本说明](https://github.com/agilexrobotics/piper_ros/blob/noetic/README%28EN%29.md)、
[固定版本的官方 URDF](https://github.com/agilexrobotics/piper_ros/blob/ac41fcbcdda598f01b51cf6175ed9a24d0dacadc/src/piper_description/urdf/piper_no_gripper_description.urdf)、
[SDK FK 算法](https://github.com/agilexrobotics/piper_sdk/blob/master/piper_sdk/kinematics/piper_fk.py)。

## IK 章节：用末端目标控制六轴关节

这一章回答：**希望末端沿基座 +Z 方向移动 1 mm、朝向不变，六个关节各应到什么角度？**
现在可以通过独立 CLI 计算、预览，并显式执行一次小幅末端目标运动。持续接收 Rollio IPC
末端命令的遥操作循环留在下一阶段；`run` 仍是只读状态发布进程。

### 怎样参考 Nero

主要参考 `robots/nero/src/rollio_device_nero/ik.py::solve`，以及
`runtime/arm.py::_desired_command_following` 中求解器和关节控制器的分工。

1. 从一组关节角开始，用 FK 计算当前位置和朝向。
2. 用 `pin.log6(FK(q).actInv(target))` 在末端 LOCAL 坐标中表示位姿误差。
3. 用同一末端帧（当前为 `piper_gripper_tcp`）的 LOCAL 雅可比求关节修正方向；阻尼最小二乘使近奇异情况的计算更稳定。
4. 更新关节角并继续计算，直到位置误差和朝向误差分别满足阈值。

PiPER 实现还采用 Pinocchio 官方 CLIK 示例的 `Jlog6` 误差导数修正，并限制数值迭代步长、
回溯检查误差是否下降。迭代点受设备报告的限位约束；这是数学搜索，不是发送给电机的路径。

| 具体环节 | Nero 当前代码 | PiPER 本章 |
| --- | --- | --- |
| 求解起点 | 连续循环优先用上一解，首次用实测角度 | 每次有限运动从本次实测角度开始；离线命令明确传 seed |
| 冗余处理 | 七轴使用零空间 anchor | 六轴使用局部阻尼求解，不复制七轴 anchor |
| 限位来源 | 模块内的参考限位 | 保存的设备报告；现场执行前重新查询并核对 |
| 未收敛结果 | 连续遥操作中可继续处理部分解 | 当前有限运动拒绝未收敛结果 |
| 位姿坐标 | Nero 的 AIRBOT 对齐坐标和 TCP 转换 | PiPER 原生基座，当前为 `base_link → piper_gripper_tcp` |
| 执行方式 | 连续命令跟随 | 已有的五次关节轨迹和统一 `ArmController` |

### 数据怎样走

```mermaid
flowchart TD
    A[末端目标：xyz 米 + 四元数 xyzw] --> D[ik.py：LOCAL 阻尼最小二乘]
    B[本次读取的六轴实测角度] --> D
    C[设备实际报告的关节限位] --> D
    D --> E{收敛且 FK 回算通过?}
    E -->|失败| F[返回原因，不接受运动目标]
    E -->|通过| G[cartesian_control.py：关节轨迹规划]
    G --> H[SDK 单位取整后再次 FK 检查]
    H --> I[默认输出预览 JSON]
    I -->|显式 --execute| J[execute_trajectory → ArmController.run]
    J --> K[MoveJController → 共用 CAN 后端 → PiPER]
    K --> L[实测关节角 → FK → 检查末端到达误差]
```

MOVE J 执行关节空间轨迹，末端的中间路径不保证是笛卡尔直线。本章没有新增碰撞检测。

### 本章改了哪些文件

| 文件 | 用途 |
| --- | --- |
| `src/rollio_device_piper/kinematics.py` | 增加 `frame_jacobian()`，与 FK 共用所选末端帧（历史验证为 link6，当前默认为夹爪 TCP）；增加 Pose7 校验/四元数归一化 |
| `src/rollio_device_piper/ik.py` | 独立求解器和 `IKResult`，报告关节解、收敛状态、迭代次数、位置和朝向残差 |
| `src/rollio_device_piper/cartesian_control.py` | 离线求解、现场目标生成、取整后 FK 检查、轨迹预览、统一控制器调用和实测到达检查 |
| `src/rollio_device_piper/cli.py` | 新增离线 `ik` 和现场 `move-pose` 命令 |
| `src/rollio_device_piper/query.py` | 说明独立 IK 命令；保留 `supports_ik=false`、`supported_commands=[]`，因为 `run` 尚无 IPC 末端命令订阅路径 |
| `tests/test_ik.py` | FK→IK→FK、雅可比数值对照、限位/奇异姿态/未收敛/取消检查 |
| `tests/test_cartesian_control.py` | 预览无电机动作、失败解拒绝、取整后回算、共用控制器执行和真实末端到达状态检查 |

求解器接受位置误差 ≤0.1 mm、朝向误差 ≤0.0001 rad（约 0.00573°）的数学解。
即使求解器报告收敛，规划器也会对实际 SDK 取整后的关节目标重新做 FK 检查。
现场执行结束后，从实测角度计算的末端误差要求 ≤0.5 mm / 0.1°；这些是软件检查阈值，
实际 TCP 和物理精度仍以独立标定/测量为准。

### 先做预览

本章沿用上章已安装的 numpy/Pinocchio，无需新增依赖。CAN 正常接收时运行：

```bash
cd /home/www/Rollio/robots/piper
.venv/bin/rollio-device-piper move-pose can0 \
  --limits-report device-info.json \
  --offset-m 0 0 0.001 \
  --duration 3
```

含义：从**这次读取的实测姿态**生成基座 +Z 方向 1 mm 的末端目标，保持朝向，规划 3 秒关节轨迹。
不使用前次现场记录作为当前起点。预览会查询固件和关节限位，不发送使能、模式或运动目标。
看 `executed=false`、`ik.converged=true`、`delta_deg`、`command_position_error_m` 和
`command_rotation_error_deg`。原来的 5 mm、2°、单关节 5° 调试范围已移除，
保留设备限位及有限轨迹的设备速度/加速度检查。新版允许有警告的有限部分解，
始终保留原始请求与剩余误差。

不要求先到零位或 STANDBY。普通关节轨迹仍要求实测起点在设备命令范围内；
已有 `enter-limits` 是独立操作，不会在 IK 失败时自动执行。

预览和现场空间确认后，显式执行的命令为：

```bash
.venv/bin/rollio-device-piper move-pose can0 \
  --limits-report device-info.json \
  --offset-m 0 0 0.001 \
  --duration 3 \
  --execute
```

如需由本次执行完成软件使能，可额外加 `--enable`，仍走现有 Nero 风格的使能 → 模式选择流程。
执行时重新读取当前状态并重新规划，因此每次相对命令都以该次读取为准；重复执行会再次移动。
完整绝对目标使用 `--target-pose7 x y z qx qy qz qw`，与 `--offset-m` 二选一。

`executed=true` 表示执行链路已运行，最终是否满足末端到达条件看 `target_reached`。
若返回 `target_reached=false`，CLI 退出码为 1，并保留实测末端误差和 `arrival_issues`，
避免仅凭关节到达位判断末端成功。

### 纯离线求解

以下 seed 只是数学例子，不是当前机械臂姿态，不连接 CAN，也不执行轨迹：

```bash
.venv/bin/rollio-device-piper ik \
  --limits-report device-info.json \
  --seed-rad 0.1 0.7 -1.0 0.1 0.4 0.2 \
  --offset-m 0 0 0.001
```

`converged=false` 表示这次局部搜索未获得满足要求的解，不能据此断言所有 IK 分支都不可达。
离线 IK 只输出数学解；`move-pose` 才会加入小幅调试约束、SDK 取整和轨迹检查。

### 当前验证进度

已完成：60 组姿态的 FK→IK→FK、LOCAL 雅可比的有限差分对照、奇异姿态、限位、
非收敛与异常输入，以及假后端的预览/统一控制器执行/末端到达检查。
本章完成时 PiPER 的 205 项测试全部通过，项目 Python 测试流程通过；测试没有操作真实 CAN。
用户已完成首次现场 IK 预览：基座 +Z 1 mm、保持朝向，`executed=false`、一次迭代收敛，
六轴变化约为 `[-0.001, +0.112, -0.215, -0.003, +0.103, +0.003]°`。
SDK 取整后 FK 位置差约 0.00340 mm、朝向差约 0.000398°。
随后用户执行了该命令：`executed=true`、`target_reached=true`，通过现有 0.5 mm / 0.1° 的到达检查。
退出时实测关节角回算的 Z 从 0.175222431 m 增加到 0.175782548 m，即增加约 **0.560 mm**；
目标为增加 1 mm，最终位置残差约 **0.443 mm**，朝向残差约 **0.01617°**。
这验证了一次 IK 到 MOVE J 的执行链路；实际 TCP 位移未独立测量，精确 1 mm 跟踪和连续控制仍未验证。
用户随后只读复查：三组新鲜反馈的六轴角度与退出时完全一致，模型 Z 仍为 0.175782548 m。
复查时本地 FK 与固件位姿差约 0.0706 mm / 0.00244°，模型对照正常；相对旧运动目标的
0.443 mm 残差仍存在。`check-fk` 的通过标志仅表示模型对照通过，不表示旧运动目标已精确到达。
旧指令与复查角度主要相差 J2 约 0.076°、J3 约 0.085°。现有 MOVE J 关节到达阈值为 0.5°，
高于本次最大规划角度变化 0.215°；后续应核对目标发送/跟踪，并完善到达诊断。
目前不能据此确定残差的固件或机械原因；收紧报告阈值本身也不会消除跟踪误差。
MOVE J 参数保留；用户现已选择默认 200 Hz，MIT 后续实现。

算法参考：[Pinocchio 官方 CLIK 示例](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/master/doxygen-html/md_doc_b_examples_d_inverse_kinematics.html)。

## Nero 移植章节：持续目标、调度与跟踪记录

这一章把“算出一次目标并执行”扩展为可供持续目标源调用的控制器接口，并记录实际主机
发送节奏和关节反馈。目的是为连续控制与误差定位建立基础；没有实现自动消除末端误差的积分控制。
原有 `move-joints` / `move-pose` 仍是单次五次多项式轨迹；`run` 仍只读，尚未接入运动命令 IPC。

```mermaid
flowchart TD
    A[单次 move-pose] --> B[IK 与目标检查]
    B --> C[ArmController.run：五次关节轨迹]
    D[Python 持续目标源] --> E[ArmController.follow_targets]
    E --> F[最新有效目标缓存 / IK 热启动]
    F --> G[按上一条发送目标限制每轴增量 7°]
    C --> H[MoveJController：固定截止时间调度]
    G --> H
    H --> I[共享 backend / CAN / PiPER]
    I --> J[新鲜反馈、模式和跟踪检查]
    J --> H
    H --> K[实际主机频率、指令与反馈记录]
```

| 文件 | 内容及用途 |
|---|---|
| `src/rollio_device_piper/arm.py` | 统一接口增加 `follow_targets()`；未来 MIT 仍通过同一接口接入。 |
| `src/rollio_device_piper/targets.py` | 保存最后一个合法关节目标；没有更新时继续跟踪；Pose7 用上一有效解热启动 IK。 |
| `src/rollio_device_piper/controllers/move_j.py` | 普通 MOVE J；与 JS 共享持续缓存/发送增量检查，持续接口已移除额外平滑器。 |
| `src/rollio_device_piper/timing.py` | 绝对截止时间调度、超期跳过、频率统计和有界记录。 |
| `src/rollio_device_piper/cartesian_control.py` / `ik.py` | 部分解接受策略、最终解误差回算、原目标和实际到达的区分。 |
| `src/rollio_device_piper/joint_control.py` / `cli.py` | 显式频率选项、执行结果中的统计、可选 JSON 跟踪文件。 |
| `scripts/benchmark_following.py` | 不加载硬件 SDK、不打开 CAN 的 Nero/PiPER 模型及主机调度对照。 |

Nero 参考位置是 `robots/nero/src/rollio_device_nero/runtime/arm.py` 的目标缓存、固定周期循环、
有限部分解处理，以及 `runtime/rate_monitor.py` 的实际速率监测。
PiPER 没有照搬 Nero 的七轴增益、重力补偿或退出回位；增量算法参考 Nero，阈值按用户指定为 7°。

持续接口约定：`source(feedback)` 每次返回 `JointTarget`、`PoseTarget` 或 `None`。
`None` 保留缓存；坏更新告警并保留旧目标；反馈失效、模式改变或超时会中止。
反馈跟踪差只作诊断，已删除额外的 2° 停机判断。
每次进入接口都从当前反馈重新建立缓存，不继承上次会话目标。`stop` 由调用方控制，退出不自动断电或回零。
调用方必须提供已核对的设备限位、共享后端连接和停止信号；本章没有新增真实设备的持续运动 CLI。
可运行的假后端调用例子在离线对照脚本中，运动命令 IPC 留给后续接线章节。

持续目标通过设备限位、IK/编码检查后直接存入缓存，由控制器对相邻发送值施加 7° 增量限制。
二阶平滑器、5° / 5 mm / 2° 调试范围和额外低速上限均已移除。
SDK 最终以 0.001° 取整；发送参考的变化不能视为真机速度/加速度测量。

### IK 未收敛时怎样处理

按用户本章选择，参考 Nero 改为：

1. 收敛：检查六轴限位、取整后的 FK 与原目标，照常执行。
2. 未收敛但解有限、合法、没有加大组合位姿误差：允许接受部分关节解；仍经过轨迹约束。
3. NaN、错误维度、越界、数值故障、过大跳变或误差变坏：拒绝；持续接口保留原缓存，单次命令报错。

JSON 的 `ik.converged=false`、`partial_solution=true` 和 `planning_warnings` 会明确指出部分解。
`requested_pose7` 始终是原目标；`command_pose7` 是实际接受的取整关节目标回算位姿；
`command_position_error_m` / `command_rotation_error_deg` 始终相对原目标计算。
部分解的取整检查则比较取整前后 FK，避免把它错误地要求为已经达到原目标。
`executed=true` 仍仅表示执行；`target_reached` 由最终实测关节的 FK 与原请求比较，
沿用现有 0.5 mm / 0.1° 阈值。部分解接受、数学收敛、实际到达是三个独立判断。
离线 `ik` 仍在未收敛时返回退出码 1，输出数学诊断；单次预览接受部分解时退出码可为 0，须看警告。

### 50、200、250 Hz 与 JS 是什么关系

原来的“工作完成后再等 20 ms”会把计算耗时加进周期；新版按截止时间等待：
200 Hz 计划时刻为 0、5、10、15 ms。超期跳过已经过期的时隙，不密集补发旧点。
`achieved_host_hz` 统计实际循环发送调用，`missed_deadline_slots` 记录跳过的时隙；
连续 5 秒窗口低于目标的 95% 时提示检查计算、调度与 CAN 负载。

单次命令提供 `--frequency-hz 50|100|200|250`，按用户最新选择默认 **200**。
统一常量为包入口的 `DEFAULT_ARM_COMMAND_FREQUENCY_HZ=200`，工厂、控制器、CLI 和诊断共同使用。
它改变主机采样与发送周期，不改变轨迹时长、速度百分比、`move_mode=1` 或 `is_mit_mode=0`。
`enter-limits` 的普通 MOVE J、1% 速度和调度保持独立，不随这个实验选项改变。
只读 `run` 配置中的 `control_frequency_hz` 仍是状态轮询频率。

AgileX 官方于 2026-10-27 的[答复](https://github.com/agilexrobotics/piper_sdk/issues/130)
指出 PiPER 反馈固定为 **200 Hz**，后续固件未改变，建议外部控制器使用 **200 Hz**。
因此 250 Hz 可以作为主机软件实验，不能承诺获得 250 Hz 的新反馈或更好的实际跟踪；
该答复也没有给出每种命令的最高处理速率。用户已选择今后默认 200 Hz，并报告了一次普通 J 小运动。
50 Hz 与 200 Hz 均有有限运动记录；连续跟踪、JS 和 MIT 仍未现场验证。

官方 [PiPER API](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/piper/piper_api.md#joint-motion-follower-mode--move_js)
说明普通 J 在底层平滑目标，而 JS 是不平滑、不规划的关节跟随接口。
它值得为连续目标单独评估，但必须由上层负责目标连续性与约束；**JS 与发送频率是不同选择**。
JS 的关节角接口也不同于未来自行指定每关节 kp/kd/速度/前馈力矩的 MITController。
本章没有启用 JS，没有改变 SDK 依赖或实现 MIT，也没有重新定义此前未确定的“高跟随”。

### 如何看跟踪记录

`move-joints` / `move-pose` 执行时可加 `--trace 新文件.json`，只在显式 `--execute` 时使用。
文件独占创建，不覆盖旧日志。主机统计随执行 JSON 的 `control_loop` 返回；发生执行故障也尽量保存记录。
记录包含缓存关节终点、本周期发送值、发送前反馈、上一周期发送值及其跟踪误差。
最多保留最近 5000 个样本，并报告丢弃数量；全程发送数、平均频率、最大间隔仍保留。
文件在退出循环后写入，避免每周期磁盘写入干扰调度。
`outcome=completed` 是关节控制器结束，末端是否达到原请求仍看调用方的 `target_reached`。
这里记录的是主机发送调用，**不是 CAN 应答，也不是同一指令的同步响应采样**；接管和退出保持不计入稳态统计。

### Nero 仿真与本章离线对照

官方 [agx_arm_sim](https://github.com/agilexrobotics/agx_arm_sim) 已提供 Nero 和 PiPER 的
MuJoCo、Isaac Sim、MoveIt2、Gazebo 支持；核对版本为 `f8cd8b147c75d59e14f90fb0646770eefa268ed0`。
仿真可以比较模型、IK、工作空间、碰撞和指定仿真控制器的表现。
它不能代替真机 CAN、固件规划、摩擦/间隙和实际误差测量。
官方 XML 本身还采用不同的 PD 增益，例如 [Nero](https://github.com/agilexrobotics/agx_arm_sim/blob/f8cd8b147c75d59e14f90fb0646770eefa268ed0/mujoco/agilex_arm/agilex_nero/nero_arm.xml)
与 [PiPER](https://github.com/agilexrobotics/agx_arm_sim/blob/f8cd8b147c75d59e14f90fb0646770eefa268ed0/mujoco/agilex_arm/agilex_piper/piper_body.xml)
的第 1 轴位置增益分别为 80、60；直接跑 XML 比较的是这套仿真假设，不能当成 Rollio 的 Nero MIT 与 PiPER MOVE J 真机排名。

本章先运行轻量的**理想运动学与主机调度对照**，没有安装或运行 MuJoCo：两套实际模型/IK
求解同样的基座 Z 方向 ±1 mm 正弦目标，保持各自初始朝向；各自使用明确的非奇异数学初始姿态。
反馈假设瞬时等于返回的关节解，不包含动力学与固件。Nero 裸法兰、PiPER link6 不代表相同物理 TCP。
另用真实 MoveJController + 理想后端分别运行 50/200/250 Hz，检查主机调度能力。
两套 IK 使用各自原生停止规则：PiPER 达到 0.1 mm 的位置容差便可停止；Nero 在启用
anchor 时继续迭代。因此理想残差差别也包含算法停止策略的影响，不是硬件精度比较。
每组仅运行 2 秒，结果用于展示软件能力，不是长期实时性保证。

重跑命令（输出选择新文件，不需要机械臂上电）：

```bash
cd /home/www/Rollio/robots/piper
.venv/bin/python scripts/benchmark_following.py \
  --seconds 2 --output benchmarks/following-new.json
```

本次数据保存在 `benchmarks/following-20261128.json`。它是软件实验，不能用于断言 Nero
实际精度高于 PiPER，也不能解释此前 0.443 mm 真机残差的原因。下一现场步骤按用户选择在
200 Hz 采集新日志，核对目标与反馈；不应反复执行相对 +Z 命令去追赶同一个历史目标。

### 本次 200 Hz 现场验证

目的：先用已有的关节运动路径测试 5 ms 主机发送周期及实际跟踪，再测试 IK。
不是把同一个动作做快四倍；轨迹仍为 3 秒，模式仍是普通 MOVE J。
真实运动由用户执行，自动测试不连接 CAN。

先退出其他运动控制进程，在确认 J6 周围允许转动 1° 后，从当前状态检查：

```bash
cd /home/www/Rollio/robots/piper
.venv/bin/python scripts/check_motion_state.py --limits-report device-info.json
.venv/bin/rollio-device-piper check-enable can0 --execute
```

若 CAN 未启用，先用已验证的 `piper-can activate can0 1000000` 启动。
若当前反馈越界、处于示教或报告故障，先处理当前输出，不直接继续移动。
无需手动回零或先进入 STANDBY；`enter-limits` 仍是独立操作。

预览（不运动）：

```bash
.venv/bin/rollio-device-piper move-joints can0 \
  --limits-report device-info.json \
  --offset-deg 0 0 0 0 0 1 \
  --duration 3 --frequency-hz 200
```

确认 `target_host_hz=200`，仅 J6 增加 1°，并查看这次实际起点/终点。
在预览后机械臂未被其他程序或手动移动的前提下，执行一次：

```bash
.venv/bin/rollio-device-piper move-joints can0 \
  --limits-report device-info.json \
  --offset-deg 0 0 0 0 0 1 \
  --duration 3 --frequency-hz 200 \
  --execute --trace move-j6-200-01.json
```

观察 `control_loop.achieved_host_hz` 是否接近 200、`max_send_interval_s` 是否在约 0.005 秒附近、
`missed_deadline_slots` 和 `max_tracking_error_rad`，并保留最终实测关节角及完整 JSON。
每次执行相对命令都会新增 1° 目标，不能为了重看日志而重复执行。
文件名必须是新的；保留本次输出后再决定下一项测试。用户已报告以下首次结果。

### 首次 200 Hz 记录，以及 J / JS / MIT 的分工

用户执行上述 J6 +1° / 3 秒普通 MOVE J：主机实际 199.974 Hz，661 次发送调用覆盖 3.3004 秒，
最大调用间隔 5.914 ms，跳过时隙 0。约多出的 0.3 秒用于现有到达稳定检查。
J6 从 0.963° 到 1.909°，目标 1.963°：实际反馈变化 +0.946°，退出残差 0.054°。
反馈相对上一条发送值的最大差为 0.136°；J1..J5 最终读数未变。
这证明一次小运动中主机调度接近 200 Hz 并完成了现有检查，不能证明固件处理了每条指令、
相对 50 Hz 精度提高、真实 TCP 精度或退出后的持续收敛。这些角度是历史记录，不是当前状态。

200 Hz 应是统一上层循环的节奏，各控制策略按此接收参考；不是 JS 专属参数。
当前单次命令由上层生成五次关节轨迹，每 5 ms 采样，再交普通 J 做底层平滑。
未来若要让上层负责轨迹、底层直接跟随，JS 是值得单独验证的候选，不能仅靠改频率就视为选好了模式。

| 路径 | 上层提供什么 | 轨迹连续性由谁负责 |
|---|---|---|
| 普通 J | 六轴目标角 | 固件做平滑；现有主机轨迹还会再经过它，因此不能假设直接复现上层时间曲线。 |
| JS | 连续关节角目标 | 官方说明不做底层平滑/规划，上层负责连续且受约束的参考。 |
| 每关节 MIT | 位置、速度、kp/kd、前馈力矩 | MIT 控制律不生成运动轨迹，上层也需管理参考与参数变化。 |

这里的“连续插值”是把稀疏/突变目标变为平滑参考，例如五次轨迹、滤波或受约束的轨迹生成。
若上游已经输出合适的连续参考，可以直接检查后采样，不一定重复套一个插值器。
MIT 的概念力矩为 `kp*(q_des-q) + kd*(v_des-v) + tau_ff`：目标突然变化会造成期望力矩突变，
所以采用 MIT 并不会自动省掉轨迹生成。纯力矩模式不必插值位置，但仍需管理力矩变化。
Nero 的 MIT 路径也保存目标缓存并限制相邻发送值的变化；不等于所有路径都有完整速度/加速度规划。
此处仅解释与记录，不切换 JS、不实现未来 MIT。

## JS 位置跟随章节：相同轨迹，比较底层执行策略

用户随后授权开始本章，并在首次非零 JS 接管被拦截后明确选择默认 JS、跳过本轮排查。
现在普通关节/末端运动默认 `JSController`，普通 J 可用 `--controller move_j` 显式选择；
共同使用 200 Hz 周期，不启用未来逐关节 MIT。非零 JS 运动尚未验证。
默认选择的常量为 `DEFAULT_ARM_CONTROLLER="js"`；仅改变策略选择，不绕过现有接管检查。
当时的 0.05° 检查曾拦截运动；最新纠偏已删除该检查，先前漂移的原因仍未确定。
这一章要回答：同一条上层关节轨迹，交给 J 或 JS 后，实际跟踪与稳定性有何差别？

```mermaid
flowchart TD
    A[目标关节角 / IK 结果] --> B[有限五次轨迹 / 持续目标缓存]
    B --> C[ArmController 统一接口]
    C --> D[PositionController：共享 200 Hz 循环、反馈检查、日志]
    D --> E[MoveJController：显式选择普通 J]
    D --> F[JSController：默认 JS]
    E --> G[共享 backend / JointCtrl / CAN]
    F --> G
    C -.后续独立实现.-> H[MITController：目前保留占位]
```

`PositionController` 是存放共同代码的类，不是一种新硬件模式。
J 和 JS 都实现 `ArmController` 的 `run()` / `follow_targets()`；FK/IK 不需要知道其协议细节。
这一章没有接入 Rollio 的运动 IPC，`run` 子命令仍只读。

| 文件 | 本章用途 |
|---|---|
| `controllers/position.py` | 从原 J 控制器提取共同循环、缓存、轨迹采样、200 Hz 调度、跟踪与到达检查。 |
| `controllers/move_j.py` | 普通 J 策略，保留仅属于它的 1% `enter-limits`。 |
| `controllers/js.py` | 独立 JS 策略：接管、JS 请求、通用反馈检查和异常停止。 |
| `backend.py` / `arm.py` | 共享 `JointCtrl` 发送；增加明确的 `select_js_mode()` 和逐状态帧计数。 |
| `controllers/__init__.py` | 控制器工厂及统一的预览/日志模式说明；MIT 仍拒绝选择。 |
| `joint_control.py` / `cartesian_control.py` / `cli.py` | 单次关节和末端运动使用 `--controller move_j|js`，默认 `js`。 |
| `comparison.py` / `scripts/plan_j_js_comparison.py` | 纯离线读取基线日志，生成使用相同绝对目标的对照命令，不执行命令。 |
| `tests/test_js_controller.py` 等 | 假后端流程、异常、SDK 编码、同一参考轨迹及对照工具验证。 |

### 官方参数与验证边界

核对官方 [Piper 协议适配](https://github.com/agilexrobotics/pyAgxArm/blob/master/pyAgxArm/protocols/can_protocol/drivers/piper/default/parser.py)
与 [move_js 实现](https://github.com/agilexrobotics/pyAgxArm/blob/master/pyAgxArm/protocols/can_protocol/drivers/piper/default/driver.py)：
JS 的模式是 `ctrl_mode=1、move_mode=1、is_mit_mode=0xAD`，发送角度仍使用与 J 相同的关节帧。
本项目通过现有 `piper-sdk==0.7.0a1` 的 `MotionCtrl_2` / `JointCtrl` 实现，没有更换 SDK。
普通 J 对应 `is_mit_mode=0`；两者模式选择都只在接管阶段发送，避免每周期重复设置。
SDK 的百分比字段保留 10，但**不能将它当成 JS 的实际速度限制**，上层参考轨迹约束继续生效。

离线测试检查到 JS 模式帧 `0x151` 数据为 `01 01 0A AD 00 00 00 00`，
后续角度帧为 `0x155 / 0x156 / 0x157`，没有调用每关节 MIT 的 `0x15A..0x15F`。
共享后端会把 SDK 返回的本地发送失败转为异常，避免模式帧发送失败后仍继续运动；
本地发送成功也不能当成固件已采用该指令。
标准状态帧 `0x2A1` 只回报 CAN/MOVE J 等状态，**不独立回报 `is_mit_mode`**。
预览、结果和日志因此包含 `controller`、`requested_mode_parameters`、
`mode_flag_feedback_verified=false`；最后一项不是执行报错，也不是 JS 模式得到确认。

### JS 接管为什么有单独步骤

JS 没有底层轨迹平滑，因此先避免在切换时使用旧的远处目标：

1. 重新检查 V3 固件限位和整个轨迹；没有额外的 0.05° 漂移门槛。
2. 按现有启动流程使能（需要显式 `--enable`）并选择普通 J，发送本次起点保持。
3. 请求 JS，继续发送保持目标至少 0.1 秒，检查六轴使能、通用模式和反馈。
4. 要求收到更新的通用状态帧，再开始同一套轨迹。等待上限 0.5 秒；新帧仅证明反馈仍在更新。

不要求手动回零或 STANDBY。初始普通 J 阶段是明确的接管准备，不是出错后的模式回退。
JS 请求发出后的反馈故障、模式变化、取消或循环卡顿会请求停止 `0x01`；
失败不会自动清故障/复位 `0x02`、断电、回位或偷偷切回 J。停止可能保持锁存，需先查看状态。
正常完成保留末次目标、当前模式和电机支撑。

### 第一项现场验证：当前位置保持

先退出其他运动控制程序，确认当前反馈正常且在限位内，准备好现场停止手段。
如果机械臂尚未使能，先运行已验证的 `check-enable can0 --execute`；
下面的零偏移指令只要求保持本次测得的位置，仍需观察模式切换时是否漂移。

预览不会发送模式、使能或运动命令：

```bash
cd /home/www/Rollio/robots/piper
.venv/bin/rollio-device-piper move-joints can0 \
  --limits-report device-info.json \
  --offset-deg 0 0 0 0 0 0 \
  --duration 1 --frequency-hz 200 --controller js
```

确认 `executed=false`、`controller=js`、`target_host_hz=200`，六轴变化为零或仅 SDK 取整量。
确认当前空间与状态适合后，显式执行一次：

```bash
.venv/bin/rollio-device-piper move-joints can0 \
  --limits-report device-info.json \
  --offset-deg 0 0 0 0 0 0 \
  --duration 1 --frequency-hz 200 --controller js \
  --execute --trace js-hold-200-01.json
```

查看是否有肉眼可见漂移/抖动，并保存完整 JSON。`mode_flag_feedback_verified=false` 按上述限制解释。
任何异常先读取状态，不反复重试或自动复位。原有的额外漂移停机已按最新用户要求删除。

2026-11-28 用户反馈的 `js-hold-200-01.json`：六轴起点、目标和最终反馈相同，
主机循环约 199.956 Hz，最大发送间隔约 5.614 ms，错过周期数 0。
这条指令的偏移全为零，目的就是保持位置，看不到转动符合预期。
该结果记录了一次保持与主机时序，尚不能验证非零轨迹跟踪或 JS 模式标志。
下一项可见运动验证采用 J6 相对 +3°、3 秒、200 Hz；先预览，确认限位及腕部空间后执行一次，
使用新日志名。J6 主要转动腕部/夹爪，不会让整条机械臂明显平移；重复执行相对指令会继续累加角度。

### 第二项：生成同一绝对目标的 J/JS 对照

首次保持正常后，可以用已有普通 J 日志生成对照清单。该工具完全离线，不需要机械臂上电：

```bash
.venv/bin/python scripts/plan_j_js_comparison.py \
  --reference-trace move-j6-200-01.json \
  --limits-report device-info.json
```

它只打印 8 条命令：J 对照前的起点恢复预览/执行、J 目标预览/执行，以及 JS 对照前的
起点恢复预览/执行、JS 目标预览/执行。起点恢复用普通 J，不是回零或设置零位。
每一步仍需检查其当前预览与现场空间；真实起点由 CLI 重新测量，不假定机械臂还在旧角度。
CLI 已移除 ≤5° 等调试范围检查；仍检查设备限位，离线工具不能替代碰撞空间确认。

两组都从日志提取**同一个绝对起点和终点**，使用原时长和 200 Hz，分别写入新日志，
不再使用连续累加的相对 `+1°` 命令。若旧日志未记录控制器类型，输出会标明该信息缺失，
并将它作为待人工核对的普通 J 基线。已有文件不会被运动 CLI 覆盖，应换新日志名。

比较实际起点是否接近、实际发送频率、最大间隔、跟踪差、最终关节残差及漂移/抖动。
两种策略共用现有 0.5° 关节到达阈值和约 0.3 秒稳定观察；不能仅凭 `executed=true` 排名，
也不能因为 JS 名称就先断言它更准确。后续末端对照使用相同 IK 和绝对 Pose7，再单独比较。

本章 242 项 PiPER 测试在 venv 中通过，包括原 J 回归、共享参考轨迹、JS 故障停止、
IK→JS 调用、真实 SDK 编码与不连接 CAN 的离线清单生成；项目 Python 测试和 Ruff 通过。
测试没有操作真实机械臂；用户已报告一次 JS 零偏移保持，非零运动与性能对比仍待现场结果。

### 当时拟定的下一章：把 Rollio 运动命令接入设备运行进程

目前 CLI 的有限运动与 IK 已实现，`run` 仍只有状态发布，尚未订阅关节角或末端目标。
下一章参考 Nero 的 `runtime/arm.py`、`runtime/iox_ipc.py` 和 `runtime/device.py`：
先接 `joint_position` 与模式切换，再接 `end_pose` → IK → 持续目标缓存 → 默认 JS 的 200 Hz 循环。
PiPER 的 `ipc/transport.py`、`runtime.py`、`config.py` 和 `query.py` 是主要接线位置。
实际实现并通过离线订阅/模式/故障测试前，仍保持 query 的命令能力为空、run 只读。
JS 接管漂移的物理原因尚未确定；接入 IPC 不说明原因已解决，也不应复制 Nero 的七轴回位或逐关节 MIT 参数。

## 运动 IPC 章节：让 Rollio 持续目标进入 PiPER 控制器

本章完成的是设备进程的运动入口：`run` 可以在明确启用运动的配置下接收 Rollio 命令。
CLI 单次运动继续存在；这一条新路径使用已有 `follow_targets()`，不为每个输入重新启动一次运动。

```mermaid
flowchart TD
    A[Rollio / 测试发布器] --> B[arm/control/mode：0 或 3]
    A --> C[arm/commands/joint_position：6 个弧度]
    A --> D[arm/commands/end_pose：Pose7]
    B --> E[command_runtime.py：模式、命令时效与会话管理]
    C --> E
    D --> E
    E --> F[JointTarget / PoseTarget]
    F --> G[targets.py：IK、最新有效目标缓存]
    G --> H[ArmController.follow_targets：默认 JS，200 Hz]
    H --> I[backend.py：同一条 CAN 连接]
    I --> J[PiPER]
    J --> I
    I --> K[StatePump：实测关节角与同组角度的 FK]
    K --> L[arm/states/joint_position、end_effector_pose]
    L --> A
```

### 与 Nero 对照

参考 Nero 的 `runtime/arm.py`、`runtime/iox_ipc.py` 和 `runtime/device.py`：
进入跟随时丢弃旧队列、从实测角度初始化目标；每周期取队列最新值；没有新命令时保留已接受目标；
末端目标经过 IK，后续 IK 以已接受关节目标为种子。PiPER 沿用已有的有限部分 IK 解检查与警告。

PiPER 本章只实现 `Disabled=0` 和 `CommandFollowing=3`。`Disabled` 表示退出目标跟随，
正常退出时发送一次实测位置保持，然后继续发布状态；不会像 Nero 的 Disabled 路径自动运行其停放轨迹，
也不会关闭电机。暂不支持 FreeDrive、Identifying 或逐关节 MIT。
进入跟随后默认发送 JS JointCtrl；显式配置 `controller="move_j"` 可使用普通 J。
当前 PiPER 接管检查完整保留，不要求手动回零或 STANDBY，也不自动复位。

### 每个文件在本章的用途

| 文件 | 用途 |
|---|---|
| `src/rollio_device_piper/command_runtime.py` | 新运行协调器：模式进入/退出、丢弃历史目标、命令时间戳检查、调用同一套持续控制器；会话结束输出主机循环统计。 |
| `src/rollio_device_piper/ipc/transport.py` | 新增 `MotionIpc`；订阅模式、关节角和末端目标，复制收到的消息并有限次清队列；保留旧 `ReadOnlyIpc`。 |
| `src/rollio_device_piper/ipc/services.py` | 命令 topic 与 Rollio/Nero 命名一致，复用同样的共享内存服务容量。 |
| `src/rollio_device_piper/backend.py` | 同一条带逐帧检查的连接向状态发布器提供关节角与原始接收时间；不额外开第二条 CAN 连接。 |
| `src/rollio_device_piper/runtime.py` | 按配置分派旧只读路径或新运动路径；保留 `StatePump` 的关节/夹爪/FK 发布。 |
| `src/rollio_device_piper/config.py` | 增加 `[motion]` 配置；支持机械臂 `command-following`；运动默认 200 Hz、JS，使能许可默认 false。 |
| `src/rollio_device_piper/query.py` | 如实声明 `joint_position`、`end_pose`、`supports_ik=true` 和两种模式；夹爪仍只读。 |
| `examples/command-following-device.toml` | 完整设备配置示例，初始模式 disabled，不自动进入跟随。 |
| `examples/send_arm_command.py` | 不连接 CAN 的 IPC 测试发布器；默认预览，显式 `--execute` 才发布模式或目标。 |

### 配置与数据约定

`[motion]` 位于单设备配置的根表。Rollio 项目配置中对应设备的 `[devices.motion]`；
Rust `BinaryDeviceConfig.extra` 已支持额外设备配置的透传，本章不需要修改其他目录的 Rust 文件。
`limits_report` 必须是绝对路径，避免 Rollio 子进程工作目录不同。配置如下：

```toml
[motion]
enabled = true
limits_report = "/home/www/Rollio/robots/piper/device-info.json"
controller = "js"
allow_enable = false
```

启动先读取已保存报告，再从当前机械臂重新查询并核对固件和六轴限制；不匹配就拒绝运行。
`allow_enable=false` 要求进入跟随前六轴已使能；设为 true 仅许可在收到跟随模式请求后补使能，
不是程序启动即使能。旧配置没有此表时仍走原只读路径，模式请求也不会触发运动。

| Topic（默认 bus_root=piper） | 消息 / 语义 |
|---|---|
| `piper/arm/control/mode` | DeviceChannelMode：0 退出跟随，3 请求进入跟随。 |
| `piper/arm/info/mode` | 通用接管检查成功且旧目标已丢弃后才上报 3；其余时刻上报 0。这不是固件 JS 标志确认。 |
| `piper/arm/commands/joint_position` | JointVector15，`len` 必须为 6，值为弧度。 |
| `piper/arm/commands/end_pose` | Pose7，base_link→piper_gripper_tcp，xyz 米 + 四元数 xyzw。 |
| `piper/arm/states/joint_position` | 实测关节角，沿用 SDK 接收时间。 |
| `piper/arm/states/end_effector_pose` | 同组实测角度的 FK；不把目标当作反馈发布。 |

接管前及接管完成时都清空目标队列。新命令时间戳采用同主机 Unix 微秒，必须不早于本次接管完成，
不超过 200 ms 年龄、不超前超过 50 ms，且同种命令时间戳严格递增。
每次取两种队列的最新值；两者同周期都有合格消息时，按 Nero 优先使用末端目标并丢弃该周期关节消息。
不合法目标保留上一个已接受目标并警告；没有新目标也继续使用缓存，不等同于通信丢失时自动停止。
反馈过期、模式变化、跟踪超差或循环卡顿则走控制器故障路径；JS 会请求停止且不自动复位。
原有 5° / 5 mm / 2° 调试范围和额外参考低速上限已移除，正常位置流采用 7° 增量限制。

### 怎样验证这一章

首先只验证配置，不加载 SDK、不连接 CAN、不打开 IPC，也不读取报告内容：

```bash
cd /home/www/Rollio/robots/piper
.venv/bin/rollio-device-piper run \
  --config examples/command-following-device.toml --dry-run
```

后续现场验证先退出其他运动控制程序，确认报告是当前这台设备的、CAN 正常且六轴已使能。
终端 1 运行设备进程；示例的初始模式是 disabled，此时只查询参数和发布状态：

```bash
.venv/bin/rollio-device-piper run --config examples/command-following-device.toml
```

终端 2 可先运行原来的 `subscribe_state.py` 确认状态发布。
随后发布跟随请求；它会触发接管检查与当前位置保持，即使尚未发送非零目标：

```bash
.venv/bin/python examples/send_arm_command.py --mode command-following --execute
```

发布器会保持存活并等待 `info/mode=3`，成功输出 `mode_observed=true`、`observed_mode=3`。
`subscriber_count` 只是本地订阅队列数量，不是固件确认；模式观察也不是 JS 标志确认。
没有订阅者或超时未观察到所需模式时返回错误，不自动重发请求。

此前发生过 JS 0.05° 接管超差；最新纠偏已删除该额外门槛，仍不自动复位或重复请求。
只有设备正常保持、现场空间确认合适后，先预览，再显式发布一个 J6 +1° 目标：

```bash
.venv/bin/python examples/send_arm_command.py --offset-deg 0 0 0 0 0 1
.venv/bin/python examples/send_arm_command.py --offset-deg 0 0 0 0 0 1 --execute
```

预览与发布各自读取新状态；重复发布会继续相对增加 1°。发布器输出 `published=true` 仅表示 IPC 已发送，
不是机械臂执行成功或到达确认。运行时使用目标缓存和 7° 发送增量裁剪，不接受此示例工具的运动时长参数。
目标发布后保持发布器存活 100 ms，给接收进程读取队列的机会；这仍是尽力交付，
输出 `target_acceptance_verified=false`，不能当作目标已被接纳或执行的确认。
末端路径的对应测试入口为 `--offset-m 0 0 0.001`，同样默认预览，基座 +Z、姿态不变。
两条路径分别验证，不要连续累加来判断某个旧目标的误差。

正常退出跟随并查看终端 1 的主机循环统计：

```bash
.venv/bin/python examples/send_arm_command.py --mode disabled --execute
```

之后 Ctrl+C 退出设备进程。这里的 disabled 保持电机支撑，不是硬件断电操作。
主机统计只度量发送调用，不代表每个命令均被固件处理，也不确认 JS 模式标志。

本章离线测试使用假后端，包含真实 IPC 跨进程、Nero 独立消息布局、真实 IK、最新目标与历史清理、
模式重新进入、200 Hz 调度、时效/格式检查、接管取消、反馈故障、发布卡顿及退出保持失败。
跨进程机械臂进程阻断 SDK 导入；自动化测试不连接物理 CAN。
本章后 PiPER venv 全部 265 项测试通过，项目 Python 测试和显式路径 Ruff 通过。
完整 xrobot/VR 映射、TCP 校准、夹爪写入和逐关节 MIT 留待后续；运动 IPC 的硬件验证尚未完成。

### 现场超时后的发布器修复

用户先验证了五条持续更新的状态消息，但一次性模式发布之后零偏移工具仍超时。
离线复现发现：旧测试的模式发布器长期存活，CLI 示例却发送后立刻退出，设备可能尚未来得及读取请求。
现已让模式发布器等待模式反馈，目标发布器保留 100 ms，并记录模式请求/上报日志；
回归测试改为实际调用短进程 CLI 请求进入和退出跟随，而不是长期存在的测试发布器。
此修复不改变接管阈值、JS 参数、目标、限位、使能策略或 200 Hz 循环。

同时修正跨进程测试隔离：`control/events` 是全局服务，不随 bus_root 隔离，
自动测试禁止向它发布 Shutdown；只能向本次创建、阻断 SDK 的假设备子进程发送 SIGTERM。
此前测试的全局 Shutdown 可能导致用户现场设备进程退出，需重新启动现场进程。

修复后用户已报告现场模式日志 `0 → 请求 3 → 上报 3`，以及零偏移关节目标
`published=true`、`subscriber_count=1`、起点与目标相同。
这确认运行时接管和本地队列发布已走通；`target_acceptance_verified=false` 仍成立，
尚未收到本次 IPC 会话的非零运动、保持漂移观察或实际发送频率统计。
下一项现场验证是通过同一 IPC 发布器预览并发送一次 J6 +1°，再检查实测反馈。

用户随后报告一轮非零关节 IPC 会话：模式 0→3→0，约 132.216 秒、26442 次发送，
平均主机 199.9837 Hz，最大发送间隔 17.205 ms，错过 2 个周期，最大跟踪差约 0.741°。
`retained_samples=5000`、`dropped_samples=21442` 是有限日志缓冲的保留/淘汰计数，不是 CAN 丢包数。
五条后续反馈一致，J6 从此前 1.909° 变为 2.777°，变化 +0.868°，其他轴不变。
若从该起点仅发布了一次 +1°，对应残差约 0.132°；本次未贴非零目标 JSON，故该残差是条件推算。
这支持一次 IPC 关节跟随与正常退出，尚不证明末端 IPC 跟随、严格实时、JS 固件标志确认或定位精度改善。

### 末端 IPC 无变化：补充接收、IK 和实际发送诊断

随后用户发送相对 +Z 1 mm，执行起点 Z=0.173428643367562 m，目标
Z=0.174428643367562 m；五条后续 FK 位姿都与起点完全相同，位置残差仍为 1 mm。
设备正常经历 0→3→0，无 IK/目标拒绝警告；23.240 秒、4646 次发送，平均 199.8718 Hz，
最大发送间隔 17.357 ms，错过 3 个周期，最大跟踪差 0.215°。
这次末端运动尚未通过。旧日志缺少缓存与末次发送内容，不能据此确定未接收、IK 拒绝或执行端跟踪的原因。

现在 `targets.py` 保存主机缓存的接纳数、原始目标、IK 种子与解；
`command_runtime.py` 在退出跟随后输出新增诊断。统计发生在正常退出后，
保留退出保持之前的跟随命令与反馈，避免“保持当前位置”覆盖要检查的最后一个运动目标。

| 新字段 | 如何判断 |
|---|---|
| `ipc_inputs.polled_latest_messages.end_pose` | 跟随期间是否从 IPC 队列取到末端消息。 |
| `ipc_inputs.timestamp_rejections` | 是否因过期、未来时间戳或重复而忽略消息。 |
| `target_cache.accepted_updates` / `rejected_updates` | 主机缓存接纳或拒绝目标的次数；不等于固件确认。 |
| `target_cache.last_ik` | 是否收敛、迭代次数及模型残差。 |
| `target_cache.goal_rad` | 最后接纳并经过 SDK 单位取整的六轴目标。 |
| `last_following_command_rad` | 退出跟随前最后一次成功发送调用使用的参考角，不是退出后的保持角。 |
| `final_feedback_rad` / `final_pose7` | 退出跟随时、发送退出保持之前读取的角度及其 FK。 |
| `goal_fk_pose7` | 缓存关节目标对应的 FK，用来区分 IK 模型目标与实测结果。 |
| `final_requested_position_error_m` | 最终反馈 FK 与最后接纳末端目标的位置残差。 |

用户明确选择继续用相对位移，不需要为本轮测试新增绝对终点入口。
仍使用原 `--offset-m 0 0 0.001`，每轮独立保存它自己报告的 measured_start 和 target，
不把不同会话的相对目标当作同一个终点。当时 JS / 200 Hz、接管阈值和算法保持原样；
后续已按最新用户要求删除漂移停机、平滑器和小范围限制，发送增量改为 7°。

重测时先在旧进程已退出跟随的情况下 Ctrl+C，重新运行设备进程，以加载新增诊断。
进入模式 3 后先预览、再发布一次相对 +Z 1 mm；等待约 5 秒，读取五条 `--pose` 反馈，
最后请求 disabled。保存完整的新 `PiPER following session:` JSON 和这次的目标发布输出。

离线测试包括实际使用 IK/控制循环、但冻结假机械臂反馈的情况：即使主机接纳并发送了非零目标，
统计仍如实保留未变化的反馈与 1 mm 残差。这只是诊断覆盖，不是硬件原因的判定。
新增诊断后 PiPER venv 的 268 项测试通过；测试不发布全局 Shutdown、不操作物理 CAN。

重测又遇到启动阶段最大漂移 0.575°，触发 `startup.py` 的 0.5° 检查并请求停止。
随后 `run` 和 `check-enable` 都报告 EMERGENCY_STOP。这一处发生在本次 JS 请求及初始位置保持之前，
不同于 JS 自己的 0.05° 接管检查，也尚未执行本轮末端目标。
停止状态需要现场在机械臂可靠支撑后显式恢复；SDK 对同一 `0x02` 复位命令有失电下落警告。
不通过反复使能、模式请求、自动复位或放宽阈值绕过，恢复后先检查状态并定位启动漂移。

用户随后手动恢复，反馈从 EMERGENCY_STOP 变为 NORMAL，err_code=0；
`motion_status` 仍为 REACH_TARGET_POS_FAILED。这不是新运动失败的证据，
也不是当前启动要求先清除的条件。GetArmStatus 不包含六轴使能反馈，
下一步先运行 `scripts/check_motion_state.py --limits-report device-info.json`，
通过三组只读反馈检查角度、使能和位置是否稳定，再安排下一次控制验证。

当时曾给启动漂移错误增加轴号和前后角度诊断。随后用户指出该 0.5° 停机并非 Nero 做法，
最新纠偏已撤回整条漂移停机判断，保留使能检查结果中的 before/after 和 max_drift_deg。
新增启动诊断后，离线完整复测 270 项通过，项目 Python 检查和 Ruff 通过；
首轮假设备 IPC 子进程退出曾超时，单独 IPC 检查和随后完整复测通过。
