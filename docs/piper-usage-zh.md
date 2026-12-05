# Rollio PiPER 双臂与三相机采集使用指南

更新日期：2026-12-05。

适用组合：XRoboToolkit 头显及手柄、两台 PiPER、两台腕部 RealSense D405、第三视角 LRCP IMX586 USB 摄像头。采用 LeRobot v2.1、30 Hz 机器人数据和三路 640×480@30 RGB 视频，不录深度。

本文按当前 `main` 源码编写，推荐 Ubuntu 24.04 x86_64。其他 Linux 发行版需要调整依赖，ARM64 还需要相应架构的 XR SDK。新主机完整构建及硬件验收仍需现场完成。

## 1. 获取代码

仓库地址：<https://github.com/yutingyeti-hub/rollio>。

使用以下命令获取完整项目：

```bash
mkdir -p ~/project
cd ~/project
git clone --branch main https://github.com/yutingyeti-hub/rollio.git
cd rollio
```

已有 Git 克隆请先检查 `git status`，保留本机修改后再更新代码；不要直接覆盖正在使用的硬件配置。

以下命令除特别说明外，均在仓库根目录执行。已有项目可以继续使用原目录，例如 `/home/yeti/project/Rollio_VR-main`；不要把示例用户名或路径照搬到新主机。

本次快照已将第三方源码作为普通文件纳入 Git，无需访问旧私有 GitLab 子模块。构建仍需联网下载 Cargo、npm、Python 依赖。仓库不包含旧主机的虚拟环境、编译产物、采集数据和运行日志。

## 2. 新主机首次安装和构建

### 2.1 准备开发工具

先按各工具官方方式安装 Rust stable（rustup）、Node.js 22.12+ 与 npm、uv。Python 使用 3.11 或更新版本；下面固定采用 Python 3.11。Rust 至少满足项目和 Cargo.lock 的要求，建议当前 stable。

确认工具可用：

```bash
rustc --version
cargo --version
node --version
npm --version
uv --version
python3 --version
```

安装系统依赖和 PiPER Python 环境：

```bash
python3 build.py deps --no-coracam
sudo apt-get install -y python3-venv ffmpeg v4l-utils can-utils usbutils
uv sync --project robots/piper --python 3.11 --locked
```

`build.py deps` 需要 sudo，但不会安装 rustup、Node.js 或 uv。`uv sync` 会生成本机的 `robots/piper/.venv`，不要复制其他机器的虚拟环境。

### 2.2 安装 XRoboToolkit

在目标主机另外安装 XRoboToolkit PC Service 与原生 SDK，并完成头显连接。仓库中的绑定源码不代替完整 PC Service。

默认 SDK 路径：

```text
/opt/apps/roboticsservice/SDK/x64/libPXREARobotSDK.so
```

如果安装位置不同，稍后在本机 TOML 的 xrobot 设备块中配置 `sdk_library = "/实际路径/libPXREARobotSDK.so"`。

### 2.3 编译完整采集链路

```bash
python3 build.py build --no-coracam --jobs 4
```

本文采用 debug 构建。它包含主控制器、设备驱动、路由、编码器、LeRobot 组装与存储、相机和 UI。代码更新后应统一重建，避免混用旧版 IPC 程序。

需要 release 时，使用 `python3 build.py build --release --no-coracam --jobs 4`；后续配置生成改为 `--profile release`，环境命令使用 `python3 build.py env --release`，启动路径改为 `target/release/rollio`。

`piper-teleop-package` 是旧单臂遥操打包入口，当前双臂三相机采集应使用上述完整源码构建。构建缓存可占数十 GB，不代表采集数据有这么大。

## 3. 生成并核对本机配置

### 3.1 生成配置

```bash
python3 scripts/configure_piper_host.py --mode dual --profile debug
```

生成文件：`config/local/xrobot-piper-dual.toml`。

脚本只生成路径，不打开相机或 CAN，也不会启动机械臂。已有文件会拒绝覆盖；日常使用直接编辑已有文件。重新生成时可通过 `--output` 指定另一个文件。不要只修改模板而忘记修改实际启动时引用的本机配置。

### 3.2 核对机械臂

编辑本机配置，逐项检查：

| 配置位置 | 需要确认 |
| --- | --- |
| `piper_left` 的 `id`、`interface` | 实际左臂 CAN 接口 |
| `piper_right` 的 `id`、`interface` | 实际右臂 CAN 接口 |
| 每侧 `motion.limits_report` | 对应这台实体机械臂的审核报告 |
| 每侧 `kinematics.tcp_pose` | 法兰到实际工具 TCP 的变换，平移单位为米 |
| 每侧夹爪参数 | 实际开度、设备报告与控制器设置一致 |

模板当前写左 `can0`、右 `can1`，这是预设，不能据此认定物理左右；部分旧说明曾使用相反对应关系。必须以现场辨认为准。当前工具参数是 TCP 沿法兰 +Z 133 mm、夹爪最大开度 100 mm，换工具后需重新核对。

先查看 CAN 状态：

```bash
ip -details link show type can
```

接口激活沿用已确认的现场配置方式，PiPER 此项目使用 1 Mbps。不要仅为消除报错而更改设备限位或伪造设备报告。

若现场已确认左臂为 can0、右臂为 can1，可查询各自设备报告：

```bash
source robots/piper/.venv/bin/activate
rollio-device-piper inspect can0 --output robots/piper/device-info-left.json
rollio-device-piper inspect can1 --output robots/piper/device-info-right.json
```

`inspect` 查询固件和设备限位，不发送运动目标；需要对应 CAN 已在线。若实际映射相反，应同时调整命令和配置。不要把一台机械臂的报告当成另一台的实测结果。

### 3.3 核对两台 D405

```bash
cameras/build-amd64-debug/realsense/rollio-device-realsense probe --json
lsusb -t
```

把实际序列号分别填入 `wrist_left`、`wrist_right` 的 `id`。配置通过序列号绑定相机，左右安装位置也需核对。两台都只启用 `color`，保持 640×480、30 fps。

### 3.4 核对第三视角 IMX586

```bash
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id/
v4l2-ctl -d /dev/video14 --list-formats-ext
```

当前模板保留本机配置的 `/dev/v4l/by-id/usb-HHWei_Technology_Co.__Ltd._USB_48W_Camera_HHW001-video-index0`；其他主机必须按实际设备核对。`/dev/video14` 只是原测试机的捕获节点，插拔或换机可能变化。找到 IMX586 的实际视频捕获节点后，优先把 `third_person.id` 改为对应的 `/dev/v4l/by-id/...` 稳定路径，并对该路径运行格式查询。

当前配置使用 `pixel_format = "yuyv"`、640×480@30，符合已提供的相机能力。该相机 YUYV 1280×720 只有 8 fps、1920×1080 只有 3 fps；不能直接将 YUYV 分辨率改成高清还要求 30 fps。MJPG 是另一种输入格式，切换前需确认当前驱动支持并重新测试。

### 3.5 输出与暂存路径

双臂默认正式输出：

```toml
[storage]
backend = "local"
output_path = "./output/book_v1_ab_continue"
```

默认暂存：

```toml
[assembler]
staging_dir = "/dev/shm/rollio-xrobot-piper-dual"
```

相对输出路径按仓库根目录启动来使用。`/dev/shm` 是内存盘，重启会丢失。若希望跨重启保留暂存，可把 `staging_dir` 改为本机磁盘上的绝对路径，并预留足够空间。

旧 MCAP 目录 `output/xrobot-piper-dual`、早期 v2.1 目录和当前对齐导出的 schema 不同，不要把这些数据手工混放。当前模板启用对齐导出，双臂 observation.state/action 为 float32 14 维，单臂为 7 维；原始 Parquet、源视频和对齐清单另外保留。新机器应指定新的数据目录，不能把新 schema 追加到旧数据集。

### 3.6 启动前检查

```bash
python3 scripts/configure_piper_host.py --mode dual --profile debug --check
./target/debug/rollio-config validate --config config/local/xrobot-piper-dual.toml
df -h . /dev/shm
```

文件检查和结构校验不会验证物理左右映射、真实相机能力、SDK 连接或动态库加载。已有环境若出现 `Missing runtime files`，按列表补齐构建、Python 环境或 SDK。

## 4. 日常启动：同时开启相机诊断日志

先启动 PC Service 并连接头显，确认手柄追踪正常。下面的采集命令会启动真实设备；当前配置会自动使能机械臂，并在启动、正常退出时回 Home。由现场操作者确认运动空间后执行，每次只运行一个采集实例。

```bash
source robots/piper/.venv/bin/activate
eval "$(python3 build.py env)"
camera_test_dir="$PWD/rollio-logs/camera-timing-$(date +%Y%m%d-%H%M%S)-$$"
mkdir -p "$camera_test_dir"
printf '本次日志目录：%s\n' "$camera_test_dir"
ROLLIO_CAMERA_TIMING_LOG_DIR="$camera_test_dir/timing" \
ROLLIO_LOG_DIR="$camera_test_dir/runtime" \
./target/debug/rollio collect --config config/local/xrobot-piper-dual.toml
```

两个环境变量只对本次运行及其子进程生效。`timing/` 记录相机逐帧时间诊断，`runtime/` 保存各子进程日志。CSV 是时间和帧号信息，不包含图像。

## 5. 手柄操作和保存顺序

### 5.1 进入双臂跟随

D405 新版映射启动时先校准至少 1 秒、8 个有效样本，期间不发布帧。看到 `clock mapping ready` 后还需留意 `clock mapping still settling`；残差仍超过 20 ms 时先等待收敛，再开始录制。初始校准完成不代表硬件同步已验收。

等待启动 Home 流程结束、四个 arm/gripper 通道处于 Disabled 并稳定约 3 秒。右 A 按住至少 150 ms 后松开，等待双臂进入 CommandFollowing。

| 操作 | 功能 |
| --- | --- |
| 右 A | 双臂一起进入或退出跟随 |
| 左 Grip | 达到阈值 0.7 后捕获左侧锚点，保持握住控制左臂相对位姿 |
| 右 Grip | 同样控制右臂；两侧 Grip 独立 |
| 松开 Grip | 对应机械臂保持目标；不会停止录制 |
| 左／右 Trigger | 独立控制对应夹爪，松开约 100 mm、按到底约 0 mm |
| 右 B 单按 | 无独立功能 |
| 健康跟随时右 A+B | 退出跟随并请求双臂回 Home |

重新进入跟随后，先松开 Grip，再握住以捕获新锚点。Trigger 独立于 Grip，进入跟随后夹爪可能运动。退出跟随可能使夹爪失能，收尾前放下物体。A+B 是软件模式操作，现场紧急情况使用物理急停；两臂没有自动避碰规划。

### 5.2 录制一条数据

X/Y 按住至少 150 ms，每次松开后再按下一次，不要与另一个键同时按。

| 当前状态与操作 | 终端提示 | 含义 |
| --- | --- | --- |
| 健康跟随时第一次左 X | `[RECORDING]` | 开始共同 episode |
| 录制时第二次左 X | `[PENDING]` | 停止采样，等待保留或丢弃 |
| Pending 时第三次左 X | `[SAVING]` | 已请求保存，仍在处理 |
| 存储返回成功 | `[SAVED] ... output=...` | 已收到真实存储成功回执 |
| 录制中或 Pending 时左 Y | 丢弃提示 | 放弃当前 episode |

正常流程：**进入健康跟随 → X 开始 → 操作 → X 停止 → X 确认 → 等待 `[SAVED]` 和路径 → 再回零或退出。**

A 单键退出跟随、组故障或 permit 心跳丢失会将录制转为 Pending；健康的 A+B 回零保留已有录制，直到再次按 X 停止，Home 实际发送的动作也写入 episode。Pending 时下一次 X 确认保存，应以终端状态为准。Disabled/Park 期间不能新建录制；健康 A+B 后已有录制可继续。夹爪失能后的最后发送目标只表示历史意图，不表示仍在夹持物体。

**第三次 X、程序退出、视频编码器打印帧数，都不能单独证明正式数据已保存。** 保存还要等待视频结束、解码统计、校验和存储。超过 10 秒会提示尚未收到回执，不等于已经失败；先查看日志并等待。

首次验收录制 30～60 秒即可。确认 `[SAVED]` 后再正常 Ctrl+C 退出，并等待正常退出流程结束。

## 6. 确认数据完整

默认正式数据结构示意：

```text
output/book_v1_ab_continue/
├── meta/
│   ├── info.json
│   ├── episodes.jsonl
│   └── ...
├── data/chunk-000/episode_000000.parquet
├── videos/chunk-000/
│   ├── observation.images.wrist_left__color/episode_000000.mp4
│   ├── observation.images.wrist_right__color/episode_000000.mp4
│   └── observation.images.third_person__color/episode_000000.mp4
└── raw/chunk-000/episode_000000/
```

上面以第 0 条为例，后续 episode 编号递增；请以实际元数据路径模板为准。

安装离线检查环境并检查：

```bash
uv venv .venv-audit --python 3.11
uv pip install --python .venv-audit/bin/python pyarrow
.venv-audit/bin/python scripts/check_episode_alignment.py \
  output/book_v1_ab_continue --episode 0
```

检查器需要系统 `ffprobe`，前面的 ffmpeg 包已包含它。检查输出的 `passed`、各流年龄、左右反馈时差及视频覆盖；非零退出码表示检查未通过。默认关节流年龄阈值 15 ms、双臂反馈时差阈值 10 ms、其他流年龄和视频覆盖容差 100 ms；这些是验收阈值，不能通过放宽阈值来代替修复。

检查器核对软件时间戳、落盘值与原始采样，不代表硬件同步曝光，也不验证物理 TCP 标定。三路视频与 Parquet 不应按帧号强行一一对应，应按时间戳读取。

备份或迁移数据时复制整个数据集目录，保留 meta、data、videos、raw；不要只复制一个 Parquet。

## 7. 常见问题

### 7.1 按了三次 X，但 output 没有数据

先确认实际 `[storage].output_path`，以及是否看到 `[SAVED]`。然后检查本次日志，而不是旧测试目录：

```bash
cat "$camera_test_dir/runtime/controller-episodes.log"
tail -n 80 "$camera_test_dir/runtime/assembler.log"
tail -n 80 "$camera_test_dir/runtime/storage.log"
ls -lah /dev/shm/rollio-xrobot-piper-dual/
```

这些命令沿用启动终端的 `camera_test_dir`；换终端后需将其设为实际日志目录。若改过暂存路径，最后一条也应相应修改。

可能停在待确认、视频收尾、统计或校验阶段，也可能存储报错。`[NOT SAVED]` 应结合 assembler 日志查看原因。未收到成功回执前，不要反复重采覆盖线索，也不要重启或清空暂存。

若程序已经退出且暂存仍在，可先复制到磁盘：

```bash
recovery_backup="$PWD/recovery-backups/staging-$(date +%Y%m%d-%H%M%S)-$$"
mkdir -p "$recovery_backup"
cp -a /dev/shm/rollio-xrobot-piper-dual "$recovery_backup/"
```

此命令只是备份，**不会自动生成正式 LeRobot 数据集**。`episodes/` 或 `recovery/` 下的数据可能不完整，需先校验。内存盘重启后通常无法恢复。

### 7.2 为什么终端没有录制提示

新版 controller 会打印 `[RECORDING]`、`[PENDING]`、`[SAVING]`、`[SAVED]`，并写入 `runtime/controller-episodes.log`。

源码有更新而终端仍无提示时，先检查是否运行旧二进制、旧目录或旧版本 controller。停止现场运行后，在实际使用的源码目录统一重建，再用本文明确的 `./target/debug/rollio` 启动。还需检查启动是否失败、控制组是否健康、按键是否达到持续时间。不能把终端安静解释为已保存。

### 7.3 如何排查相机时间戳

确认日志开启：

```bash
rg 'timing CSV enabled|timing CSV write failed' "$camera_test_dir/runtime" -g 'device-*.log'
ls -lh "$camera_test_dir/timing/"
```

预期三路各有诊断 CSV。保存本次配置、完整日志目录、正式数据或暂存副本，并记录是否更换 USB 接口、分辨率或预览设置。

| 现象 | 排查方向 |
| --- | --- |
| 设备时间约每 33.3 ms 连续，发布 PTS 却出现约 1 µs 间隔 | 旧版硬刷新与 +1 µs 补偿曾产生此现象；新版已移除该补偿，先确认没有运行旧驱动，再检查 CSV |
| 新版提示映射仍在收敛 | 检查 `mapping_ready`、`mapping_residual_us`、`delivery_excess_us` 与 `clock_sample_rejected`，等待残差稳定 |
| 新版报 wall/steady offset 改变超过 10 ms 或映射时间倒退 | 保留本次日志，检查主机时钟或设备复位原因；处理后重新启动校准 |
| 帧号跳号且设备时间跨多个周期 | 检查驱动、USB 传输、队列及处理负载，尚不能直接判定硬件故障 |
| 设备时间连续，SDK 交付间隔忽长忽短 | 检查排队、线程调度与负载 |
| V4L2 出现 fallback、格式拒绝或节点变化 | 检查设备节点、实际 profile、时间戳标志及 USB 连接 |

历史现场日志中，新 IMX586 未发现小于等于 1 ms 的发布间隔；旧版两台 D405 出现偏移硬刷新及 +1 µs 补偿。本版已改为设备时钟到单调时钟的滑动窗口估计、限速平滑修正及固定 UNIX 时间桥，并取消 +1 µs 掩盖回退；软件离线验证不能代替新一轮现场相机验收，也不能证明曝光同步。首次测试不需要五分钟；先预览约 30 秒，再录制 30～60 秒，未复现时再延长。比较 USB 接口、预览或帧率时，每次只改变一个条件。

### 7.4 为什么项目占很多空间

主要来源包括第三方源码、Git 历史、Rust/C++ 编译缓存、Python/Node 环境及采集数据。可查看：

```bash
du -sh .git third_party target cameras/build-* robots/piper/.venv ui/terminal/node_modules ui/web/node_modules output rollio-logs 2>/dev/null
```

源码和第三方许可证应保留。缓存可以在停止运行、确认可重建后另行清理；本机虚拟环境不能直接跨机器搬运。暂存、正式数据和现场日志是否保留应分别决定，不能因为目录大就一并删除。

## 8. 单臂入口与进一步说明

单臂生成：`python3 scripts/configure_piper_host.py --mode single --profile debug`，使用 `config/local/xrobot-piper.toml` 启动。默认输出 `output/xrobot-piper-v21-aligned_ab_continue`；原单臂配置不强制包含相机，需要按实际采集需求添加。

更多实现和现场细节见仓库 `docs/piper-linux-deployment.md`、`robots/piper/README.md`、`cameras/README.md`。旧说明中的 CAN 左右预设、旧输出目录及历史测试结果可能与当前配置不同，优先核对本机 TOML、当前源码和本次日志。
