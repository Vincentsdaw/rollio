# 双臂 PiPER 书本杯子归位 · π0.5 全量微调指南（RTX A6000 版）

使用 [OpenPI JAX](https://github.com/Physical-Intelligence/openpi) 的 `pi05_base` 权重进行微调（沿用验证过的策略：**冻结语言侧 Gemma 2B 及文本词表 embedding（`bfloat16` 存储），全量训练 SigLIP 视觉编码器、Action Expert 300M 及投影层；默认 `--model-dtype float32` 使 SigLIP 与 Gemma/动作分支全程使用 FP32 计算，并设 `ema_decay=None`**），针对训练服务器的 **1 × RTX A6000（48 GB，无多卡通信开销，比双卡 `NCCL_P2P_DISABLE=1` FSDP 更快更稳）** 与实际环境路径配置好显存、动作空间与训练步数。脚本完整保留已采集的 **100 条 episode（153,136 帧，含回零段）**，不丢弃任何样本。

## 核心配置

| 参数 | 配置 |
| --- | --- |
| 模型与冻结策略 | π0.5（`pi05=True`, 默认 `--model-dtype float32`，SigLIP 与 Gemma/动作分支全量 FP32 计算）；冻结 `PaliGemma/llm/.*`（不含 `.*_1`），即冻结语言侧 Gemma 2B 与词表 embedding（bf16 存储），全量微调 SigLIP 视觉编码器 + Action Expert 300M + 动作/时间投影层（fp32），基础权重 `/data/rollio/models/pi05_base/params` |
| 并行与硬件 | GPU 0（单卡 RTX A6000 48 GB），`fsdp_devices=1`，`workers=4`；实测显存 **`33,173 MiB`**（~`32.4 GiB`） |
| 步数与批大小 | `batch_size=16`，`25,000` 步（约 **2.61 epochs**），`seed=42`；稳态速度约 **`5.4–5.5 s/it`**，总耗时预计约 **38 小时** |
| 学习率 | `1,000` 步 warmup，峰值 **`2e-5`**，余弦衰减至 **`2e-6`**（`decay_steps` 自动跟随 `--steps`） |
| 优化器与 EMA | AdamW（梯度范数裁剪 `1.0`），默认 `--ema-decay 0`（`ema_decay=None`，与此前 `book`/`round2` 在训练服务器上零 NaN 稳定配置一致；服务器端带 `jax.lax.cond` 数值守卫与 `donate_argnums=(1,)` 时，开启 EMA 会与 FP32 Gemma 冲突触发步级 NaN） |
| 动作表示（14 维对齐） | 从原始 16 维中裁去 2 维二值 `gripper_enable`（保留 `L6 + Lg + R6 + Rg` 与 `state` 一一对齐）；默认 `delta` 模式（12 维关节预测相对 `state` 的增量，2 维夹爪保持绝对开度） |
| 归一化 | 按真实 `horizon=30` 窗口（含 `DeltaActions` 变换后）在全量 153,136 帧上计算 `mean / std / q01 / q99` 写入 `norm_stats.json` |
| 检查点 | 每 `2,000` 步写入 1 个完整检查点（含 `params`、`train_state` 与 `assets`），`max_to_keep=1` 自动删除旧的非里程碑断点；在默认 `save_interval=2000`、`keep_period=5000` 下，最终永久保留 **`10000`、`20000` 与末步 `24999`**；若未来需要保留 `5000` / `15000`，传 `--save-interval 1000` 即可 |

> [!NOTE]
> `action` 中的第 7、15 维 `gripper_enable` 在原始数据中为二值 0/1（约 90% 为 1，仅回零收尾为 0），不适合用连续流匹配模型回归；裁剪为 14 维后，部署端直接控制夹爪使能，同时完整保留了 100 条轨迹中的回零关节运动。

> [!IMPORTANT]
> 服务器根分区 `/`（含 `/home`）剩余空间很紧张（约 99% 已用），因此**所有缓存、临时文件、JAX 编译缓存、归一化资产和检查点必须全部放在 `/data/rollio/`（可通过环境变量 `ROLLIO_TRAINING_STORAGE` 覆盖）**，并启用离线环境变量。

## 服务器路径

| 内容 | 位置 |
| --- | --- |
| 训练 Python 环境 | `/path/to/venv/bin/python`（JAX 0.5.3） |
| OpenPI 代码库 | `/path/to/openpi/`（`src/` 与脚本入口，可用 `OPENPI_ROOT` 覆盖） |
| 固定 LeRobot v2.1 读取器 | `/path/to/lerobot_vendor/`（可用 `ROLLIO_VENDOR_ROOT` 覆盖，脚本自动置顶到 `sys.path` 与 `PYTHONPATH`） |
| 训练入口脚本 | `/path/to/Rollio/scripts/train_piper_pi05_book_cup.py` |
| 数据集目录默认值 | `/data/rollio/datasets/piper/书本杯子归位`（可用 `--dataset-root` 指定） |
| 归一化资产 | `/data/rollio/assets/pi05_rollio_piper_book_cup_v2_full_<action_space>/rollio/piper_book_cup_v1/` |
| 实验检查点 | `/data/rollio/checkpoints/pi05_rollio_piper_book_cup_v2_full_<action_space>/<实验名>/` |
| 启动脚本与后台会话 | `/data/rollio/logs/run_pi05_book_cup.sh`、`tmux` 会话名 `pi05_book_cup` |
| 缓存、日志、临时文件 | `/data/rollio/cache/`、`/data/rollio/logs/`、`/data/rollio/tmp/` |

从本地同步最新脚本到服务器：

```bash
ssh <user>@<training-server> 'mkdir -p /path/to/Rollio/scripts'
scp /path/to/Rollio/scripts/train_piper_pi05_book_cup.py \
  <user>@<training-server>:/path/to/Rollio/scripts/
```

## 准备工作与 CPU 校验

登录服务器后（建议在 `tmux` 中执行），先检查磁盘空间，然后生成 `norm_stats.json` 并运行端到端输入/轮询校验：

```bash
set -euo pipefail
cd /path/to/openpi
entry=/path/to/Rollio/scripts/train_piper_pi05_book_cup.py
py=/path/to/venv/bin/python
dataset=/data/rollio/datasets/piper/书本杯子归位
test -f "$dataset/meta/info.json"
df -h /data

export ROLLIO_TRAINING_STORAGE=/data/rollio
export OPENPI_ROOT=/path/to/openpi
export ROLLIO_VENDOR_ROOT=/path/to/lerobot_vendor
export PYTHONPATH="$ROLLIO_VENDOR_ROOT:$OPENPI_ROOT/src:$OPENPI_ROOT"
export HF_LEROBOT_HOME=/data/rollio/datasets
export HF_HOME=/data/rollio/cache/huggingface
export HF_DATASETS_CACHE="$HF_HOME/datasets"
export OPENPI_DATA_HOME=/data/rollio/cache/openpi
export XDG_CACHE_HOME=/data/rollio/cache/xdg
export TORCH_HOME=/data/rollio/cache/torch
export TMPDIR=/data/rollio/tmp
export JAX_COMPILATION_CACHE_DIR=/data/rollio/cache/jax
export WANDB_DIR=/data/rollio/logs
export HF_HUB_OFFLINE=1
export HF_DATASETS_OFFLINE=1
export HF_HUB_DISABLE_TELEMETRY=1
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1
export TOKENIZERS_PARALLELISM=false
export NUMPY_MADVISE_HUGEPAGE=0
mkdir -p "$HF_DATASETS_CACHE" "$OPENPI_DATA_HOME" "$XDG_CACHE_HOME" "$TORCH_HOME" "$TMPDIR" "$JAX_COMPILATION_CACHE_DIR" /data/rollio/logs

JAX_PLATFORMS=cpu "$py" "$entry" norm --action-space delta --dataset-root "$dataset"
JAX_PLATFORMS=cpu "$py" "$entry" check --action-space delta --dataset-root "$dataset"
```

`check` 会同时校验：
1. 样本维度 `state (32,)`、`actions (30, 32)`、三路图像 `(224, 224, 3)` 及 `tokenized_prompt_mask`（离散化 state 在 `max_token_len=200` 内无截断）；
2. 实机推理输入兼容性（`uint8 HWC` 图像、14 维 `state`、无 `action` 键）及 `DeltaActions -> AbsoluteActions -> PiperOutputs` 往返误差 `< 1e-5`；
3. PyTorch `spawn` 多进程 `DataLoader` 真实解码 1 个 batch。

## 单卡 A6000 试跑与正式训练

查看当前空闲的 **1 张 48 GB A6000**（单卡无多卡通信开销，实测 `ALL_FP32 + bs=16` 为 `5.5 s/it`，显著快于双卡 FSDP 的 `8.3 s/it`）：

```bash
nvidia-smi
read -r -p '输入空闲 GPU 编号（例如 0）：' gpu_id
export CUDA_VISIBLE_DEVICES="$gpu_id"
export XLA_PYTHON_CLIENT_PREALLOCATE=false
export JAX_COMPILATION_CACHE_DIR=/data/rollio/cache/jax_allfp32_1gpu

"$py" "$entry" train --action-space delta --dataset-root "$dataset" \
  --exp-name full_delta_allfp32_1gpu_25k_seed42 --overwrite \
  2>&1 | tee /data/rollio/logs/pi05_book_cup_full_delta_allfp32_1gpu_25k_seed42.log
```

中断续训时去掉 `--overwrite`、改用 `--resume` 与 `tee -a`。训练完成后，真机测试建议按 **`10000` → `20000` → `24999`** 的顺序对比选优，不要默认只用最后一个检查点（若后续重训希望额外保留 `5000` / `15000`，启动时追加 `--save-interval 1000`）。

### 常用监控与排查命令

```bash
# 1) 实时查看训练日志
ssh <user>@<training-server> 'tail -f /data/rollio/logs/pi05_book_cup_full_delta_allfp32_1gpu_25k_seed42.log'

# 2) 进入后台 tmux 会话（退出按 Ctrl+b 再按 d，勿按 Ctrl+c）
ssh -t <user>@<training-server> 'tmux attach -t pi05_book_cup'

# 3) 查看显卡占用与已写入检查点
ssh <user>@<training-server> 'nvidia-smi --query-gpu=index,memory.used,utilization.gpu --format=csv,noheader; ls -lh /data/rollio/checkpoints/pi05_rollio_piper_book_cup_v2_full_delta/full_delta_allfp32_1gpu_25k_seed42'
```

### 48 GB A6000 显存与数值兜底阶梯

- **若单卡 `batch_size=16` 需要进一步降显存或改用双卡**：降到 `batch_size=8`、步数加倍到 `50,000`（同样约 2.61 epochs），保留 `10k / 20k / 30k / 40k / 50k`：
  ```bash
  "$py" "$entry" train --action-space delta --dataset-root "$dataset" \
    --batch-size 8 --steps 50000 --keep-period 10000 --exp-name full_delta_allfp32_bs8_50k_seed42
  ```
- **数值精度说明**：脚本已默认启用 `--model-dtype float32`（SigLIP 与 Gemma/动作分支全 FP32 计算，仅冻结的语言权重保持 `bfloat16` 存储）与 `--ema-decay 0`；此前在 SigLIP `bfloat16` 或全 `bfloat16` 下分别在第 300 步、第 180 步触发过数值异常。

## 真机推理加载示例

脚本中的 `PiperInputs`、`DeltaActions`、`AbsoluteActions` 和 `PiperOutputs` 已同时兼容训练与推理。真机部署时直接通过 `build_config` 构造配置并加载选优后的检查点（下例以 `20000` 为例），输出的 `actions` 即为 `(30, 14)` 的绝对关节目标与夹爪开度（单位：rad / m）：

```python
import sys
from pathlib import Path

sys.path.insert(0, "/path/to/lerobot_vendor")
sys.path.insert(0, "/path/to/openpi/src")
sys.path.insert(0, "/path/to/openpi")
sys.path.insert(0, "/path/to/Rollio/scripts")

from openpi.policies import policy_config
from train_piper_pi05_book_cup import build_config, parse_args

args = parse_args(["train", "--action-space", "delta", "--exp-name", "full_delta_allfp32_1gpu_25k_seed42"])
cfg = build_config(args)
policy = policy_config.create_trained_policy(
    cfg,
    Path("/data/rollio/checkpoints/pi05_rollio_piper_book_cup_v2_full_delta/full_delta_allfp32_1gpu_25k_seed42/20000"),
)

obs = {
    "observation.images.third_person__color": third_person_hwc_uint8,
    "observation.images.wrist_left__color": wrist_left_hwc_uint8,
    "observation.images.wrist_right__color": wrist_right_hwc_uint8,
    "state": current_14d_state,  # [left_j0..5, left_grip_m, right_j0..5, right_grip_m]
    "prompt": "Put the book on the bookshelf and the cup on the coaster.",
}
actions_14d = policy.infer(obs)["actions"]  # shape (30, 14), absolute targets
```

---

## 隔离新实验配置：`horizon = 50`（`--preset h50`）

为保留当前 `horizon=30` 实验的归一化统计与检查点不被覆盖，训练脚本提供独立预设 `--preset h50`（也可直接传 `--action-horizon 50`，脚本都会自动把 OpenPI 配置名隔离为 `*_h50`）：

| 项目 | 现有 `30` 步实验（默认 / `--preset h30`） | 新 `50` 步实验（`--preset h50`） |
| --- | --- | --- |
| OpenPI 配置名（`cfg.name`） | `pi05_rollio_piper_book_cup_v2_full_delta` | `pi05_rollio_piper_book_cup_v2_full_delta_h50` |
| 默认 `--exp-name` | `full_delta_allfp32_1gpu_25k_seed42` | `full_delta_h50_allfp32_1gpu_25k_seed42` |
| `action_horizon` | `30`（`30 Hz` 下 `1.0 s`） | `50`（`30 Hz` 下 `1.67 s`） |
| `--save-interval` / `--keep-period` | `2000` / `5000`（最终保留 `10000`、`20000`、`24999`） | `5000` / `5000`（每 5000 步保存并保留 `5000`、`10000`、`15000`、`20000`、`24999`） |
| 归一化资产路径 | `/data/rollio/assets/pi05_rollio_piper_book_cup_v2_full_delta/rollio/piper_book_cup_v1/` | `/data/rollio/assets/pi05_rollio_piper_book_cup_v2_full_delta_h50/rollio/piper_book_cup_v1/` |
| 检查点目录 | `/data/rollio/checkpoints/pi05_rollio_piper_book_cup_v2_full_delta/full_delta_allfp32_1gpu_25k_seed42/` | `/data/rollio/checkpoints/pi05_rollio_piper_book_cup_v2_full_delta_h50/full_delta_h50_allfp32_1gpu_25k_seed42/` |

### 2026-12-20 书杯 H50 训练记录

本轮使用 GPU 1，从 `/data/rollio/models/pi05_base/params` 微调，保留全部 100 条书杯示教（153,136 帧）。三路相机和控制频率仍为 30 Hz。沿用 H30 的 batch 16、25,000 步、seed 42、FP32、冻结语言侧、关闭 EMA，按 50 步窗口单独生成归一化统计。为减少意外中断时的进度损失，本轮覆盖预设保存间隔，每 1,000 步写一次断点，每 5,000 步长期保留，最后一步为 24999。

训练脚本快照、`run.sh`、`train.log` 和退出后的 `exit-status` 位于服务器 `/data/rollio/logs/pi05_book_cup_h50_seed42/`。原 H30 训练脚本和推理服务均未替换。查看本轮进度可用以下命令。

```bash
ssh <user>@<training-server> 'TMUX_TMPDIR=/data/rollio/tmp tmux has-session -t =pi05_book_cup_h50 && echo running; cd /data/rollio/logs/pi05_book_cup_h50_seed42 && tail -c 12000 train.log | tr "\r" "\n" | tail -12; if test -f exit-status; then cat exit-status; fi'
```

本轮训练结束后再独立评估各检查点。离线评估应包含抓取与松爪前后的窗口，记录双爪开合时机及双臂目标误差。同一批示教上的误差不能代表实机成功率。现有书杯对比启动脚本默认校验 30 步，评估 H50 时须使用匹配 50 步的服务、归一化统计和客户端参数。

### 1. 同步脚本与生成 `h50` 归一化统计 + CPU 校验（仅新建实验）

```bash
scp /path/to/Rollio/scripts/train_piper_pi05_book_cup.py \
  <user>@<training-server>:/path/to/Rollio/scripts/
```

在训练服务器上执行（确保上述离线环境变量已导出，不会改动 30 步目录）：

```bash
JAX_PLATFORMS=cpu "$py" "$entry" norm --preset h50 --dataset-root "$dataset"
JAX_PLATFORMS=cpu "$py" "$entry" check --preset h50 --dataset-root "$dataset"
```

### 2. 启动 `h50` 独立训练（建议单独 `tmux` 会话与日志名）

```bash
export CUDA_VISIBLE_DEVICES="$gpu_id"
export XLA_PYTHON_CLIENT_PREALLOCATE=false
export JAX_COMPILATION_CACHE_DIR=/data/rollio/cache/jax_h50_allfp32_1gpu

"$py" "$entry" train --preset h50 --dataset-root "$dataset" \
  2>&1 | tee -a /data/rollio/logs/pi05_book_cup_h50_full_delta_allfp32_1gpu_25k_seed42.log
```
