# 双臂 PiPER 书本杯子归位 · π0.5 在线推理操作文档

本文档说明如何使用 `gpu2`（`192.168.96.202`）上的双臂 PiPER **π0.5（OpenPI JAX, `pi05_rollio_piper_book_cup_v2_full_delta`）** 服务开展 Rollio 实机闭环推理。在线服务默认加载 `24999` 步权重并使用 5 步去噪，同一服务支持 Guided RTC v3、纯异步余弦融合和同步停稳重拍。

## 系统架构

```mermaid
flowchart LR
    HW["双臂 PiPER (can0/can1) + 3 路相机 (640x480@30Hz)"] -->|"CAN / V4L2"| Rollio["rollio collect (ws://127.0.0.1:9100)"]
    Rollio -->|"ObservationSnapshot (30 Hz)"| Client["run_piper_pi05_rtc_client.py (--dry-run / --execute)"]
    Client -->|"目标关节与夹爪位置 (14 维绝对空间)"| Rollio
    Client <-->|"OpenPI msgpack_numpy WebSocket (ws://192.168.96.202:18012)"| Server["serve_piper_pi05_book_cup.py (gpu2 GPU 1, Guided RTC v3)"]
```

## 核心模型与 RTC 契约

| 项目 | 规格与约定 |
| --- | --- |
| 模型与精度 | `pi05=True`，`--model-dtype float32`，`ema_decay=0`（无 EMA），在线服务默认 `--num-steps 5` |
| 训练配置来源 | `exp_name=full_delta_allfp32_1gpu_25k_seed42`，`action_space=delta` |
| 观测图像输入（3 路 RGB） | `observation.images.third_person__color`、`observation.images.wrist_left__color`、`observation.images.wrist_right__color`（`640×480` HWC `uint8`） |
| 14 维状态/动作顺序 | `[L6 (0..5), Lg (6), R6 (7..12), Rg (13)]`：左臂 6 关节（`rad`）、左夹爪（`m`，裁剪范围 `[0.0, 0.10]`）、右臂 6 关节（`rad`）、右夹爪（`m`） |
| 动作时空范围 | `action_horizon = 30`（对应 `30 Hz` 下 `1.0 s` 轨迹块），`action_dim = 14` |
| 坐标空间约定 | 模型训练预测 12 维臂关节相对增量 + 2 维夹爪绝对开度；服务端在 `AbsoluteActions` 输出变换后**直接返回世界绝对关节位置与夹爪开度**，`obs["rtc"]["previous_actions"]` 也必须使用相同的世界绝对空间 |
| Guided RTC v3 协议 | `protocol_version=3`，`attention_schedule="exp"`，`guidance_residual="full_overlap"`，`guidance_extent="all_remaining"`，`max_guidance_weight=5.0`（范围 `(0, 100]`），`adapter_revision="piper-jax-guided-v3-20261208"` |
| 默认语言指令（Prompt） | `"Put the book on the bookshelf and the cup on the coaster."` |

## 文件与路径总览

### 工作站本地（`/home/www/Rollio`）

| 用途 | 路径 |
| --- | --- |
| 服务端/评估脚本（本地源） | `/home/www/Rollio/scripts/serve_piper_pi05_book_cup.py` |
| 本地在线推理客户端与探测脚本 | `/home/www/Rollio/scripts/run_piper_pi05_rtc_client.py` |
| Rollio 双臂推理配置文件 | `/home/www/Rollio/config/local/piper-pi05-book-cup-infer.toml` |
| Rollio 主控程序与配置校验工具 | `/home/www/Rollio/target/debug/rollio`、`/home/www/Rollio/target/debug/rollio-config` |
| Policy Client Python 包目录 | `/home/www/Rollio/robots/policy-client` |
| 本地样本视频目录（供 `--probe-server` 读取） | `/home/www/Rollio/output/书本杯子归位/videos/chunk-000/` |

### 推理服务器 `gpu2`（`wjw@192.168.96.202`）

| 用途 | 路径 / 会话名 |
| --- | --- |
| 推理 Python 环境 | `/home/wjw/.venvs/arx-jax312/bin/python` |
| 服务端脚本 | `/home/wjw/Rollio/scripts/serve_piper_pi05_book_cup.py` |
| OpenPI 与 Vendor 路径 | `/home/wjw/arx-televr/openpi`、`/home/wjw/arx-televr/server_training/vendor` |
| 检查点目录 | `/data1/wjw/checkpoints/pi05_rollio_piper_book_cup_v2_full_delta/full_delta_allfp32_1gpu_25k_seed42/<step>` |
| 推理专用 JAX 编译缓存 | `/data1/wjw/cache/jax_infer_rtc` |
| 推理启动脚本与日志 | `/data1/wjw/logs/serve_pi05_book_cup_rtc.sh`、`/data1/wjw/logs/serve_pi05_book_cup_<step>_rtc.log`（软链 `/data1/wjw/logs/serve_pi05_book_cup_rtc_latest.log`） |
| 推理后台 `tmux` 会话 | `pi05_book_cup_rtc_serve`（使用 GPU 1，端口 `18012`） |
| 正式训练 `tmux` 会话（只读禁动） | `pi05_book_cup`（占用 GPU 0） |

> [!IMPORTANT]
> 1. **严禁操作 GPU 0 与 `tmux` 会话 `pi05_book_cup`**：正式 25,000 步训练仍在 GPU 0 上运行，任何评估或在线服务启动时都必须显式设置空闲卡 `CUDA_VISIBLE_DEVICES=1`（或其它确认空闲的 GPU）。
> 2. **服务器磁盘空间红线**：`gpu2` 根分区（含 `/home`）空间紧张，所有缓存、日志、临时目录必须保持指向 `/data1/wjw/`。

---

## 步骤 1：同步服务端脚本与检查 GPU 资源

从工作站同步最新服务端脚本，并确认 `gpu2` 上除 GPU 0 训练外存在空闲 GPU（如 GPU 1）且端口 `18012` 未被占用：

```bash
scp /home/www/Rollio/scripts/serve_piper_pi05_book_cup.py \
  wjw@192.168.96.202:/home/wjw/Rollio/scripts/

ssh wjw@192.168.96.202 'nvidia-smi --query-gpu=index,memory.used,memory.free,utilization.gpu --format=csv,noheader && tmux ls && (ss -tlnp 2>/dev/null | grep 18012 || true)'
```

---

## 步骤 2：离线数据集回放 + Guided RTC v3 评估（`--mode eval`）

在开服或更换权重（例如切换对比 `20000` 与默认 `24999`）前，可先在空闲 GPU（如 GPU 1）运行离线回放对比评估：

```bash
ssh wjw@192.168.96.202 'bash -lc "
  export CUDA_VISIBLE_DEVICES=1
  export XLA_PYTHON_CLIENT_PREALLOCATE=false
  export XLA_PYTHON_CLIENT_MEM_FRACTION=0.4
  export HF_HUB_OFFLINE=1
  export HF_DATASETS_OFFLINE=1
  export HF_LEROBOT_HOME=/data1/wjw/datasets
  export HF_HOME=/data1/wjw/cache/huggingface
  export HF_DATASETS_CACHE=/data1/wjw/cache/huggingface/datasets
  export OPENPI_DATA_HOME=/data1/wjw/cache/openpi
  export XDG_CACHE_HOME=/data1/wjw/cache/xdg
  export TORCH_HOME=/data1/wjw/cache/torch
  export JAX_COMPILATION_CACHE_DIR=/data1/wjw/cache/jax_infer_rtc
  export TMPDIR=/data1/wjw/tmp
  /home/wjw/.venvs/arx-jax312/bin/python -u /home/wjw/Rollio/scripts/serve_piper_pi05_book_cup.py \
    --mode eval \
    --exp-name full_delta_allfp32_1gpu_25k_seed42 \
    --action-space delta \
    --model-dtype float32 \
    --checkpoint-step 24999 \
    --rtc \
    --num-steps 10 \
    --eval-samples 8
"'
```

### Checkpoint `24999`（当前默认）与 `20000` 实测离线基准对比（8 样本，`gpu2` GPU 1）

| 检查点 | 模式 | `arm_mae_deg` | `gripper_mae_mm` | `infer_ms_steady` | `max_prefix_lock_err` | `max_boundary_step_deg` |
| --- | --- | --- | --- | --- | --- | --- |
| **`24999`（默认）** | Cold-start（无 RTC） | `0.817°` | `0.660 mm` | `220.47 ms` | — | — |
| **`24999`（默认）** | Guided RTC v3（`s=12, d=4`） | **`0.744°`** | **`0.130 mm`** | `384.94 ms` | `5.960e-08` | **`3.229°`** |
| `20000` | Cold-start（无 RTC） | `1.013°` | `0.973 mm` | `220.23 ms` | — | — |
| `20000` | Guided RTC v3（`s=12, d=4`） | `0.923°` | `0.233 mm` | `384.31 ms` | `2.986e-08` | `4.841°` |

---

## 步骤 3：启动、检查与关闭 `gpu2` 在线推理服务

### 启动脚本模板（`/data1/wjw/logs/serve_pi05_book_cup_rtc.sh`）

启动脚本接受 `[step] [num_steps]`，分别指定检查点与去噪步数，当前默认组合为 `24999 5`。三种客户端方案共用该在线服务，日志软链 `/data1/wjw/logs/serve_pi05_book_cup_rtc_latest.log` 指向本次启动的日志。

```bash
#!/usr/bin/env bash
set -euo pipefail
ulimit -c 0

STEP="${1:-24999}"
NUM_STEPS="${2:-5}"
if [[ ! "$STEP" =~ ^[0-9]+$ || ! "$NUM_STEPS" =~ ^[1-9][0-9]*$ || $# -gt 2 ]]; then
  echo "Usage: $0 [step] [num_steps]" >&2
  exit 2
fi

LOG_FILE="/data1/wjw/logs/serve_pi05_book_cup_${STEP}_rtc.log"
ln -sfn "$LOG_FILE" /data1/wjw/logs/serve_pi05_book_cup_rtc_latest.log

export CUDA_VISIBLE_DEVICES=1
export XLA_PYTHON_CLIENT_PREALLOCATE=false
export XLA_PYTHON_CLIENT_MEM_FRACTION=0.4
export NUMPY_MADVISE_HUGEPAGE=0
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1
export TOKENIZERS_PARALLELISM=false
export HF_HUB_OFFLINE=1
export HF_DATASETS_OFFLINE=1
export HF_HUB_DISABLE_TELEMETRY=1
export HF_LEROBOT_HOME=/data1/wjw/datasets
export HF_HOME=/data1/wjw/cache/huggingface
export HF_DATASETS_CACHE=/data1/wjw/cache/huggingface/datasets
export OPENPI_DATA_HOME=/data1/wjw/cache/openpi
export XDG_CACHE_HOME=/data1/wjw/cache/xdg
export TORCH_HOME=/data1/wjw/cache/torch
export JAX_COMPILATION_CACHE_DIR=/data1/wjw/cache/jax_infer_rtc
export TMPDIR=/data1/wjw/tmp

exec /home/wjw/.venvs/arx-jax312/bin/python -u /home/wjw/Rollio/scripts/serve_piper_pi05_book_cup.py \
  --mode serve \
  --exp-name full_delta_allfp32_1gpu_25k_seed42 \
  --action-space delta \
  --model-dtype float32 \
  --checkpoint-step "$STEP" \
  --rtc \
  --host 0.0.0.0 \
  --port 18012 \
  --num-steps "$NUM_STEPS" \
  > "$LOG_FILE" 2>&1
```

### 启动与状态检查

```bash
# 1. 默认启动 / 重启 24999 步权重 + 5 步去噪
ssh wjw@192.168.96.202 'chmod +x /data1/wjw/logs/serve_pi05_book_cup_rtc.sh && tmux kill-session -t pi05_book_cup_rtc_serve 2>/dev/null || true; tmux new-session -d -s pi05_book_cup_rtc_serve "bash /data1/wjw/logs/serve_pi05_book_cup_rtc.sh"'

# 2. 同时指定检查点和去噪步数，例如 20000 + 10
ssh wjw@192.168.96.202 'tmux kill-session -t pi05_book_cup_rtc_serve 2>/dev/null || true; tmux new-session -d -s pi05_book_cup_rtc_serve "bash /data1/wjw/logs/serve_pi05_book_cup_rtc.sh 20000 10"'

# 3. 等待约 30-90 秒加载权重并完成 RTC_WARMUP 后，查看当前日志与健康接口
ssh wjw@192.168.96.202 'readlink -f /data1/wjw/logs/serve_pi05_book_cup_rtc_latest.log && tail -n 30 /data1/wjw/logs/serve_pi05_book_cup_rtc_latest.log && curl -s -w "\nHTTP %{http_code}\n" http://127.0.0.1:18012/healthz'
```

预期看到：
- `RTC_WARMUP {..., "roundtrip_passed": true, ...}`
- `PIPER_RTC_POLICY_READY 0.0.0.0:18012 (checkpoint=24999, rtc=True)`
- `http://127.0.0.1:18012/healthz` 返回 `OK` 与 `HTTP 200`。

### 停止服务（仅停止推理会话，不动 `pi05_book_cup`）

```bash
ssh wjw@192.168.96.202 'tmux kill-session -t pi05_book_cup_rtc_serve'
```

---

## 步骤 4：工作站端到端 WebSocket + RTC 探测（不连接真机）

先在工作站直接对远端 `ws://192.168.96.202:18012` 做 1 次 Cold-Start + 2 次连续 Guided RTC v3（`s=10, d=13`）链路探测（自动读取 `/home/www/Rollio/output/书本杯子归位/videos/chunk-000/*/episode_000000.mp4` 真实相机帧；若无视频则回退到合成图像）：

```bash
# 先检查服务器 HTTP 健康端口
curl -s -w "\nHTTP %{http_code}\n" http://192.168.96.202:18012/healthz

# 运行端到端 WebSocket + Guided RTC v3 链路探测
python3 /home/www/Rollio/scripts/run_piper_pi05_rtc_client.py \
  --probe-server \
  --policy-url ws://192.168.96.202:18012
```

### 已实测通过的 `PROBE_SUMMARY` 结果（`checkpoint_step = 24999`，默认 `jpeg224` 压缩传输）

| 调用 | 模式 | 图像编码 / 体积 | `execution_horizon` / `inference_delay` | 端到端 `rtt_ms` | 服务端 `server_infer_ms` | `prefix_lock_err` | `boundary_step_deg` | `roundtrip_passed` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Step 0 | `cold_start` | `jpeg224` (`52.29 KB`) | — | `334.25 ms` | `309.83 ms` | — | — | — |
| Step 1 | `rtc_v3` | `jpeg224` (`54.00 KB`) | `10` / `13` | `407.95 ms` | `359.81 ms` | `2.235e-08` | `0.951°` | `true` |
| Step 2 | `rtc_v3` | `jpeg224` (`53.90 KB`) | `10` / `13` | `386.07 ms` | `359.39 ms` | `2.980e-08` | `4.526°` | `true` |

在探测命令后加 `--async-blend` 或 `--no-rtc`，会发送 3 次无 `rtc` 字段的请求，检查链路和返回动作形状。默认模式的探针沿用固定 `d` 检查服务端前缀锁，实时客户端在闭环运行时才会根据回包更新延迟估计并融合动作。

> [!TIP]
> **图像压缩大幅降低无线网络开销**：客户端默认启用 `--image-encoding jpeg224`（客户端按 OpenPI 一致的 `resize_with_pad(224, 224)` 缩放并做 `quality=92` JPEG 压缩），单次请求载荷从原始未压缩 RGB 的 **`2.76 MB` 降至 `~54 KB`（缩小约 50 倍）**，无线局域网下的端到端 `rtt_ms` 由 `3.0–7.0 s` 降至 **`386–408 ms`**（小于单个 `horizon=30 @ 30 Hz` 块 `667 ms` 剩余缓冲）。离线 `--eval-jpeg224` 验证确认 `24999` 步精度几乎无损（RTC v3 `arm_mae_deg`: `0.744° → 0.760°`，`gripper_mae_mm`: `0.130 mm → 0.128 mm`）。若传 `--image-encoding raw` 则回退为原始未压缩 RGB（需千兆/万兆有线网）。

---

## 步骤 5：真机安全上机与闭环推理流程

### 5.1 上机前准备与配置静态校验

1. 确认双侧夹爪初始均处于张开状态，急停按钮在手边，机械臂工作空间（书本、书架、杯子、杯垫）无碰撞风险，电源与 CAN（`can0` / `can1`）及 3 路 V4L2 相机连接正常。
2. 静态校验 Rollio 推理配置：

```bash
/home/www/Rollio/target/debug/rollio-config validate \
  --config /home/www/Rollio/config/local/piper-pi05-book-cup-infer.toml
```

预期输出：`config is valid: /home/www/Rollio/config/local/piper-pi05-book-cup-infer.toml`。

### 5.2 终端 1：启动 Rollio 控制与采集服务

上机前重启正在运行的 `rollio collect`，让 PiPER 设备进程加载 `query.py` 中更新的 Ruckig 包络。启动前先加载运行环境脚本，隔离系统 ROS Humble 的 Python/Pinocchio 环境变量。

```bash
source /home/www/Rollio/config/local/rollio-runtime-env.sh
/home/www/Rollio/target/debug/rollio collect \
  --config /home/www/Rollio/config/local/piper-pi05-book-cup-infer.toml
```

服务将在本地监听 WebSocket 控制口 `ws://127.0.0.1:9100`，暴露 `left_arm`、`left_gripper`、`right_arm`、`right_gripper` 四个动作通道以及 `third_person`、`wrist_left`、`wrist_right` 三路视频流。

主配置 `piper-pi05-book-cup-infer.toml` 为双臂开启 `ruckig_smoothing_enabled = true`，将客户端的 30 Hz 关节目标插值到 200 Hz。PiPER 的 `query.py` 为每个臂关节发布速度 `1.5 rad/s`、加速度 `3.0 rad/s²`、加加速度 `30.0 rad/s³` 和跟踪误差 `0.25 rad` 的限幅。速度上限覆盖训练集 30 Hz 的 P99（`1.24 rad/s`）。固件 `raw=500` 对应 `5.0 rad/s²`，采用其 60% 作为加速度上限以减小跟踪滞后。较低的加加速度上限用于减缓换块时的突变。

### 5.3 终端 2 · 阶段 A：Dry-Run 验证（只取流推理，不下发电机指令）

首次连接真实相机和机械臂状态时，先运行默认的 `--dry-run` 模式观察日志（客户端每 `15` 个 tick 打印一次 `max_arm_delta_vs_state` 与预测夹爪开度）：

```bash
uv run --project /home/www/Rollio/robots/policy-client --with msgpack --with pillow \
  python /home/www/Rollio/scripts/run_piper_pi05_rtc_client.py \
  --dry-run \
  --policy-url ws://192.168.96.202:18012 \
  --rollio-url ws://127.0.0.1:9100 \
  --max-guidance-weight 2.0
```

> [!NOTE]
> 启动日志会显示图像后端。`--with pillow` 使用离线评估同款 JPEG 色度采样，`rollio-policy-client` 环境提供 H.264 解码所需的 `av`。

确认输出正常后再按 `Ctrl+C` 停止 Dry-Run。
- 每个 `[chunk k]` 的 `rtt` 稳定且小于 `800 ms`（尽量低于 `550 ms`）；
- Guided RTC 块的 `prefix_err` 为 `1e-7` 或更低量级，`roundtrip=True`；
- `max_arm_delta_vs_state` 合理、无突变异常，换块时的 `boundary_step` 平稳。

### 5.4 三种在线推理方案对比与启动命令

三种方案均连接步骤 3 的 `gpu2` 服务（默认 `24999` 权重、5 步去噪）和步骤 5.2 的 `rollio collect`。首次试用每种方案时，先将对应命令的 `--execute` 改成 `--dry-run`，按步骤 5.3 检查观测与延迟后再执行。终端会打印日志路径，默认自动写入 `/home/www/Rollio/output/infer_logs/`。

| 方案 | 调度方式 | 适用场景 |
| --- | --- | --- |
| **1. Guided RTC v3 优化版（首选）** | 异步请求携带上一块后缀，服务端用 VJP 引导新块。客户端按滑窗 P90 加裕度估算硬锁长度，默认用 6 步余弦过渡双臂关节 | 连续执行，优先保持前后块的轨迹一致性 |
| **2. 纯异步余弦融合** | 异步请求省去 VJP，服务端推理参考耗时约 `195 ms`（5 步去噪，实际以 `infer_ms` 为准）。收割时按 `actual_r` 对齐，用客户端余弦融合衔接双臂，无硬锁退出点 | 优先降低推理延迟并保持连续执行，可接受缺少服务端前缀引导 |
| **3. 同步停稳重拍** | 每块执行 `s` 步后先持位，再用最新观测同步取块，并以拍照时的臂关节实测值作为新命令基准 | 极端 Wi-Fi 抖动或间歇执行。停稳后等待回包，代价是每次换块停顿 |

#### 方案 1 · Guided RTC v3 优化版

首个 Guided RTC 请求仍使用 `d=13`。之后取最近 12 次 Guided RTC 图像编码加往返耗时的 P90，换算为控制步向上取整并加 1 tick，最终限制在旧块剩余长度内。回包赶在硬锁退出前时从第 `d` 行融合，回包较晚时从实际切入行融合。旧块剩余少于 4 行时使用无引导恢复请求，从末次目标逐步接入恢复块。

```bash
uv run --project /home/www/Rollio/robots/policy-client --with msgpack --with pillow \
  python /home/www/Rollio/scripts/run_piper_pi05_rtc_client.py \
  --execute \
  --policy-url ws://192.168.96.202:18012 \
  --rollio-url ws://127.0.0.1:9100 \
  --execute-steps 10 \
  --initial-delay 13 \
  --delay-window 12 \
  --delay-margin-ticks 1 \
  --chunk-blend-steps 6 \
  --infer-timeout 8 \
  --max-guidance-weight 2.0 \
  --action-hz 30.0 \
  --max-joint-step-rad 0.06 \
  --ramp-steps 15
```

#### 方案 2 · 纯异步余弦融合（`--async-blend`）

发出请求后继续走旧轨迹，旧块用尽时保持最后一行。若经过的 tick 已达到整个新块的长度，新块从第 0 行开始并从末次目标过渡。余弦权重只作用于臂关节，夹爪使用新块对应行的目标。

```bash
uv run --project /home/www/Rollio/robots/policy-client --with msgpack --with pillow \
  python /home/www/Rollio/scripts/run_piper_pi05_rtc_client.py \
  --execute --async-blend \
  --policy-url ws://192.168.96.202:18012 \
  --rollio-url ws://127.0.0.1:9100 \
  --execute-steps 10 \
  --chunk-blend-steps 6 \
  --infer-timeout 8 \
  --action-hz 30.0 \
  --max-joint-step-rad 0.06 \
  --ramp-steps 15
```

#### 方案 3 · 同步停稳重拍（`--no-rtc`）

默认持位 5 tick（30 Hz 下约 167 ms）。每帧使用当前实测臂位姿持位，夹爪保持上一条有效命令，以免握持物体时因反馈开度大于命令而松爪。持位结束后取下一份观测发起推理，回包后从第 0 行执行。

```bash
uv run --project /home/www/Rollio/robots/policy-client --with msgpack --with pillow \
  python /home/www/Rollio/scripts/run_piper_pi05_rtc_client.py \
  --execute --no-rtc \
  --policy-url ws://192.168.96.202:18012 \
  --rollio-url ws://127.0.0.1:9100 \
  --execute-steps 10 \
  --sync-settle-ticks 5 \
  --infer-timeout 8 \
  --action-hz 30.0 \
  --max-joint-step-rad 0.06 \
  --ramp-steps 15
```

### 5.5 三种方案共用的客户端保护

客户端内置保护机制：
- **冷启动等待**：第 0 块未返回前不发送运动指令，并从当前读取到的机械臂关节位置开始平滑启动；
- **启动线性过渡**：前 `--ramp-steps 15` 步（`0.5 s`）将首块预测动作与初始状态线性插值；
- **单步角位移限幅**：30 Hz 下每个臂关节相对上一条命令的变化钳位在 `--max-joint-step-rad 0.06`（约 `3.44°/tick`）内。训练集全库的 P99 为 `2.37°/tick`，最大为 `4.0°/tick`；
- **夹爪物理行程保护**：夹爪目标强制裁剪到 `[0.0, 0.10] m`（匹配大夹爪 `100 mm` 物理行程，可通过 `--gripper-max-m` 调整）；
- **随时中断**：在终端 2 按 `Ctrl+C` 即可立即停止下发新目标，紧急情况直接拍下物理急停。

---

## 步骤 6：常见参数调节与切换最终权重

### 客户端关键参数说明

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--execute-steps` | `10` | 两种异步模式的最小派发步数 `s`（`[1, 29]`）。同步模式每块执行 `s` 步（`[1, 30]`） |
| `--async-blend` | 关闭 | 异步请求无引导动作块，在客户端对齐和融合。与 `--no-rtc` 互斥 |
| `--no-rtc` | 关闭 | 每块执行后持位、重拍，并从同步返回的新块第 0 行开始 |
| `--initial-delay` | `13` | 首个 Guided RTC 请求使用的 `d`，按旧块剩余步数裁剪 |
| `--delay-window` | `12` | 估算 Guided RTC P90 的最近有效请求样本数（至少 1） |
| `--delay-margin-ticks` | `1` | 在 `ceil(P90(编码耗时 + RTT) × action_hz)` 上追加的 tick 数（至少 0） |
| `--chunk-blend-steps` | `6` | 两种异步模式的臂关节余弦过渡步数。设为 `0` 时 Guided RTC 和重新从第 0 行接入的恢复块直接切换，纯异步的对齐回包保留至少 1 步融合 |
| `--sync-settle-ticks` | `5` | 同步重拍前的持位步数。设为 `0` 可按旧方式直接发起同步推理 |
| `--infer-timeout` | `8.0` | 单次推理 WebSocket 发送与接收的超时秒数，超时退出 |
| `--max-guidance-weight` | `5.0` | Guided RTC v3 最大引导权重上限（范围 `(0, 100]`），建议先试 `2.0` |
| `--action-hz` | `30.0` | 与训练数据频率及相机采样一致的控制环频率 |
| `--max-joint-step-rad` | `0.06` | 单个控制步允许的最大关节变化弧度 |
| `--gripper-max-m` | `0.10` | 夹爪最大开合宽度裁剪上限（米，匹配大夹爪 `100 mm` 实测行程） |
| `--ramp-steps` | `15` | 上电后前 N 步从当前姿态线性渐变过渡 |
| `--max-ticks` | 不限 | 控制 tick 上限，包含同步持位 tick。30 Hz 下 `150` 步约 `5 s`，同步回包等待时间另计 |
| `--obs-ready-timeout` | `15.0` | 启动时等待 4 路机械臂状态与 3 路相机首个 H.264 关键帧解码完成的最长秒数 |
| `--image-encoding` | `jpeg224` | 传给推理服务端的图像编码：`jpeg224`（缩放到 `224×224` 后 JPEG 压缩，`~50 KB`/次）、`jpeg`（原分辨率 JPEG）、`raw`（原始 RGB `2.76 MB`/次） |
| `--jpeg-quality` | `92` | `jpeg224` / `jpeg` 模式下的 JPEG 压缩质量（`1–100`） |
| `--log-dir` | `/home/www/Rollio/output/infer_logs/` | Dry-Run 和 Execute 的日志目录 |
| `--no-log-file` | 关闭 | 仅保留终端输出。`--probe-server` 默认也仅输出到终端 |

### 运行日志

Dry-Run 和 Execute 启动时会打印两份日志的完整路径，默认写入 `/home/www/Rollio/output/infer_logs/`，文件名形如 `run_20261209_160000_dryrun_rtc.log` 和 `run_20261209_160000_dryrun_rtc.jsonl`。同一秒内启动相同模式时，后续日志对使用 `_2`、`_3` 等后缀，避免覆盖。

- `.log` 逐行写入终端输出。换块行包含 `s`、`d`、编码耗时 `enc`、往返耗时 `rtt`、服务端推理耗时 `infer` 和 `boundary_step`。异步回包还记录派发到收割经过的 `actual_r` 和未融合的臂关节最大跳差 `pre_blend_cliff_deg`。每 15 个 tick 显示命令与状态的最大臂关节角差、最老相机帧的 `cam_age`、相机与机器人状态之间最大的 `skew`。缺少可比较时间戳时显示 `n/a`。
- `.jsonl` 记录启动参数、策略元数据、块事件、每个 tick 的状态与命令、相机时序和退出结果。同步持位记为 `sync_hold`。`boundary_step_deg` 比较上一 tick 的原始目标和新块实际切入行（融合后、单步限幅前），取双臂关节最大角差。RTC 提前回包时，`pre_blend_cliff_deg` 衡量第 `d-1` 到第 `d` 行的原始跳差，融合后同位置的步差可从对应 `tick` 事件的 `raw_target` 计算。每个新块接入时、每 15 个 tick 和退出时刷新文件。

### 切换其他检查点权重（例如回退对比 `20000` 或切换新训权重）

默认部署 `24999` 步权重并使用 5 步去噪。切换同实验的权重或去噪步数时使用以下流程。

1. 查看实际保存的检查点目录：
   ```bash
   ssh wjw@192.168.96.202 'ls -la /data1/wjw/checkpoints/pi05_rollio_piper_book_cup_v2_full_delta/full_delta_allfp32_1gpu_25k_seed42/'
   ```
2. 建议先用步骤 2 的 `--mode eval --checkpoint-step <STEP>` 对比离线误差。
3. 按步骤 3 重启推理会话，传入 `[step] [num_steps]`。例如 `20000 10` 切换两项，`20000` 使用 5 步去噪，两项均省略时恢复默认组合。
   ```bash
   ssh wjw@192.168.96.202 '
     tmux kill-session -t pi05_book_cup_rtc_serve 2>/dev/null || true
     tmux new-session -d -s pi05_book_cup_rtc_serve "bash /data1/wjw/logs/serve_pi05_book_cup_rtc.sh 20000 10"
   '
   ```
4. 重新运行探针，确认 `checkpoint_step` 和 `piper_rtc.num_steps`。
   ```bash
   uv run --project /home/www/Rollio/robots/policy-client --with msgpack --with pillow \
     python /home/www/Rollio/scripts/run_piper_pi05_rtc_client.py --probe-server
   ```

---

## 步骤 7：常见故障排查

| 现象 | 排查要点与处理 |
| --- | --- |
| `--probe-server` 正常，但 `rtt_ms > 1000 ms` | 确认工作站与 `gpu2`（`192.168.96.202`）是否走千兆/万兆有线网而非 Wi-Fi / 代理隧道；检查 `server_infer_ms` 若本身稳定在 `~380 ms`，说明瓶颈全部在网络上行传输 3 路原始 RGB 图像 |
| `serve_piper_pi05_book_cup.py` 启动报显存不足 | 检查 `/data1/wjw/logs/serve_pi05_book_cup_rtc.sh` 中是否为 `CUDA_VISIBLE_DEVICES=1`（勿与 GPU 0 或其他已占用卡冲突），必要时改用 `nvidia-smi` 确认到的其他空闲卡（如 GPU 2） |
| `/home` 空间不足或缓存写入报错 | 核查 `TMPDIR`、`JAX_COMPILATION_CACHE_DIR`、`HF_HOME`、`OPENPI_DATA_HOME`、`XDG_CACHE_HOME` 是否均已导出至 `/data1/wjw/...` |
| 运行真机客户端提示缺少 `msgpack` 或 `av` | 仅做 `--probe-server` 时系统 `python3` 可通过内置 `pip._vendor.msgpack` 回退运行；接 Rollio 真机流时务必通过 `uv run --project /home/www/Rollio/robots/policy-client --with msgpack python ...` 启动 |
| `Expected unique match for side=...` 报错 | 确认终端 1 的 `rollio collect` 使用的是 `/home/www/Rollio/config/local/piper-pi05-book-cup-infer.toml`，且通道与设备名称保持 `piper_left` / `piper_right`、`third_person` / `wrist_left` / `wrist_right` |

---

## 步骤 8：切换或并行测试 `horizon = 50` 新实验（`--preset h50`）

`serve_piper_pi05_book_cup.py` 与 `run_piper_pi05_rtc_client.py` 已支持按实验预设或服务端握手自动协商 `action_horizon`：

- 服务端加 `--preset h50` 时，自动从 `/data1/wjw/checkpoints/pi05_rollio_piper_book_cup_v2_full_delta_h50/full_delta_h50_allfp32_1gpu_25k_seed42/<step>` 加载权重，并在握手 `metadata` 中声明 `action_horizon = 50`。
- 客户端 `run_piper_pi05_rtc_client.py` 会自动读取服务端握手里的 `action_horizon`，无需强制重传参数；若显式传入 `--action-horizon 50`，CLI 会先按 `50` 校验 `--execute-steps`（如 `[1, 49]`），并在握手时二次核对服务端确实为 `50`。

### 离线评估与并存启动示例（不覆盖 `30` 步服务）

```bash
# 1. 离线对照评估（需先完成 h50 训练）
/home/wjw/.venvs/arx-jax312/bin/python -u /home/wjw/Rollio/scripts/serve_piper_pi05_book_cup.py \
  --mode eval --preset h50 --checkpoint-step 24999 --rtc --num-steps 10 --eval-samples 8

# 2. 在另一端口（如 18013）并行启动 h50 推理服务
/home/wjw/.venvs/arx-jax312/bin/python -u /home/wjw/Rollio/scripts/serve_piper_pi05_book_cup.py \
  --mode serve --preset h50 --checkpoint-step 24999 --rtc --host 0.0.0.0 --port 18013 --num-steps 10

# 3. 本地探针 / 闭环测试连接 h50 服务
uv run --project /home/www/Rollio/robots/policy-client --with msgpack --with pillow \
  python /home/www/Rollio/scripts/run_piper_pi05_rtc_client.py \
  --probe-server --action-horizon 50 --policy-url ws://192.168.96.202:18013
```
