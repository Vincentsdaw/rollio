# PiPER 单臂／双臂采集：迁移到 Linux 主机

此部署入口面向 **Ubuntu 24.04 x86_64**：XRoboToolkit 手柄、PiPER 单臂或双臂、双腕 RealSense D405、第三视角 V4L2 摄像头、LeRobot v2.1 采集。其他发行版需要匹配系统依赖；ARM64 还需要对应架构的 XR SDK，不能直接运行 x86_64 二进制。

仓库提供源码、第三方源码、依赖锁文件、构建工具、配置、模型和诊断代码。`target/`、`cameras/build-*`、虚拟环境、`node_modules/`、采集数据和运行日志不进入 Git。新主机从源码构建；GitHub 仓库本身不是预装好的可执行程序包。

本快照的 `third_party/` 已作为普通文件纳入 Git，没有 gitlink 子模块，不需要访问旧私有 GitLab 子模块地址。保留第三方 LICENSE/NOTICE。Cargo/PyPI/npm 的依赖仍需联网下载。XRoboToolkit **PC Service 和原生 SDK 需要在新主机另外安装**，默认 SDK 为 `/opt/apps/roboticsservice/SDK/x64/libPXREARobotSDK.so`；仓库内的绑定源码不代替完整 PC Service。

本机项目根目录为 `/home/www/Rollio`，双臂采集使用 `config/local/xrobot-piper-dual.toml`。本机配置的 XR SDK 位于 `/home/www/Rollio/.sysroot/xrobot-pc-service/opt/apps/roboticsservice/SDK/x64/libPXREARobotSDK.so`。

## 1. 安装开发环境与依赖

克隆仓库，进入根目录。安装 Rust stable（rustup）、Node.js 22.12+ 与 npm、uv；Python 使用 3.11 或更新版本。Rust 最低版本及依赖应满足当前 Cargo.lock，建议使用当前 stable。以下命令在新主机执行：

```bash
python3 build.py deps --no-coracam
sudo apt-get install -y python3-venv ffmpeg v4l-utils can-utils usbutils
uv sync --project robots/piper --python 3.11 --locked
```

`build.py deps` 安装 C/C++、FFmpeg、USB 等开发依赖，需要 sudo；不会安装 rustup、Node 或 uv，也不会启动机械臂。`uv sync` 创建新主机自己的 `robots/piper/.venv`，不要复制旧机器的虚拟环境。

## 2. 构建完整采集链路

```bash
python3 build.py build --no-coracam --jobs 4
```

这是 debug 构建，包含 controller、xrobot、teleop-router、encoder、LeRobot assembler/storage、V4L2、RealSense、Web UI 等程序。必须使用同一版本构建整个 IPC 链路，不能混用旧协议程序。默认保留 debug 与增量缓存，构建后磁盘占用可达数十 GB；这些文件不上传 Git。

需要优化构建时，改为：

```bash
python3 build.py build --release --no-coracam --jobs 4
```

以下示例采用 debug。若使用 release，生成配置时传 `--profile release`，`build.py env` 加 `--release`，启动路径改为 `target/release/rollio`。不要手工把 debug 和 release 文件混在一起。

历史 `piper-teleop-package/build.py` 只覆盖旧单臂遥操，**不能用于当前三相机 LeRobot 采集部署**。本次采用完整源码构建，不承诺旧压缩包已更新。

## 3. 生成并检查本机配置

```bash
python3 scripts/configure_piper_host.py --mode dual --profile debug
```

生成 `config/local/xrobot-piper-dual.toml`，将驱动、相机构建产物和设备报告转成当前仓库的绝对路径。该目录已被 Git 忽略。脚本不打开 CAN、相机或 SDK，不启动采集；已有配置拒绝覆盖。单臂使用 `--mode single`。

编辑生成的配置：

- 核对 `piper_left`/`piper_right` 对应的物理 CAN 接口，不能仅凭 can0/can1 名字判断左右。
- 核对两个 D405 的序列号。第三视角模板现用原测试机的 `/dev/v4l/by-id/` 稳定捕获路径；换主机或相机后必须核对实际路径。当前第三视角使用 YUYV 640×480@30，先用 `v4l2-ctl --list-formats-ext` 核实设备支持。
- `limits_report` 是原设备的历史审核报告。换机器人或调整 CAN 名称后，按 `robots/piper/README.md` 重新检查设备报告、固件、工具偏移和夹爪宽度；不要改数字来跳过校验。
- XR SDK 安装位置不同时，在 xrobot 设备下添加 `sdk_library = "/实际路径/libPXREARobotSDK.so"`。
- `storage.output_path` 指向新数据目录。模板暂存目录位于 `/dev/shm`，重启会丢失；需要跨重启保留暂存时，将 `assembler.staging_dir` 改为本机磁盘绝对路径，并检查磁盘空间。

生成路径后的文件检查与结构校验：

```bash
cd /home/www/Rollio
python3 scripts/configure_piper_host.py --mode dual --profile debug --check
./target/debug/rollio-config validate --config config/local/xrobot-piper-dual.toml
```

前者只检查文件存在，后者只校验配置结构；均不代表驱动共享库、头显连接和机械臂已通过现场验收。相机/SDK 权限与动态库需要在目标主机确认。启动前参照 PiPER README 配置 CAN，先确认物理左右映射。

## 4. 现场启动与保存

本项目配置会使能机械臂，并在启动及正常退出时回 Home。现场确认路径可通行后，由操作者启动 PC Service、连接头显，再从仓库根目录运行：

```bash
bash /home/www/Rollio/.sysroot/xrobot-pc-service/opt/apps/roboticsservice/runService.sh
```

在采集终端运行：

```bash
cd /home/www/Rollio
source config/local/rollio-runtime-env.sh
camera_test_dir="$PWD/rollio-logs/camera-timing-$(date +%Y%m%d-%H%M%S)-$$"
ROLLIO_CAMERA_TIMING_LOG_DIR="$camera_test_dir/timing" \
ROLLIO_LOG_DIR="$camera_test_dir/runtime" \
rollio collect --config config/local/xrobot-piper-dual.toml
```

双臂进入健康跟随后，左 X 第一次开始 `[RECORDING]`，第二次停止 `[PENDING]`，第三次确认保存 `[SAVING]`。A 单键退出、故障或心跳丢失会停止录制；健康 A+B 回零时已有录制继续，直到 X 停止，回零动作也会记录。因此按终端当前状态操作。**只有 `[SAVED]` 和输出路径出现，才表示收到真实存储成功回执。** 第三次 X 发出请求和 Ctrl+C 退出本身都不等于保存完成。保存超过 10 秒会提示尚未确认，仍需等待或查看日志。

- `runtime/controller-episodes.log`：开始、停止、保存请求、真实成功、失败或退出前未确认。
- `runtime/assembler.log`：相机 EOS、暂存阶段、统计计算进度与耗时。
- `runtime/storage.log`：接收待存 episode、正式写入结果。
- `timing/*.csv`：三路相机逐帧时间诊断，需开启上述环境变量。

若退出后 output 未出现数据，保留暂存目录和本次日志，先复制到磁盘再排查，不要反复重采覆盖同一 episode。尤其不要重启后再尝试读取 `/dev/shm`。

## 5. 数据验收与当前限制

离线检查依赖 pyarrow，可使用单独环境：

```bash
uv venv .venv-audit --python 3.11
uv pip install --python .venv-audit/bin/python pyarrow
.venv-audit/bin/python scripts/check_episode_alignment.py output/xrobot-piper-dual-v21-home-aligned
```

检查会报告动作/反馈陈旧程度、左右反馈偏差和视频时间覆盖；非零退出码需要查看报告。它不验证硬件同步曝光或物理 TCP 标定。

2026-12-02 现场样本有 5186 行、三路各 5184 帧；未发现旧 action 长时间沿用，左右反馈有 4 帧超过 10 ms（最大 12.718 ms）。视频完整，但两台 D405 在旧版运行日志中出现偏移重算及时间戳补偿。新版已改为滑动窗口估计、限速平滑修正和固定 UNIX 时间桥，移除 +1 µs 补偿；至少 1 秒及 8 个有效样本校准后才开始发布帧。观察 `clock mapping still settling` 和 CSV 残差，等待收敛后录制；仍需新的现场验收，不能据此宣称硬件同步。这次暂存缺少统计文件、没有完成正式转存；退出与慢速统计的关系仍需新日志确认。终端生命周期日志与统计优化已通过离线测试和编译，尚待目标主机短录制验收。

首轮测试录制约 30～60 秒即可，重点确认 `[SAVED]`、正式目录完整性、三路视频和对应日志。无需为了确认终端提示再次录制五分钟。
