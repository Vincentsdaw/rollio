# 双臂 PiPER 书本与倒水模型的远程推理客户端

客户端使用 `book-water-015000` 部署和 `book-water-aligned-v3` 动作契约。它读取双臂关节、TCP 位姿和夹爪开度组成的 28 维状态，以及三张 `480×640×3` 的 RGB `uint8` 图像。LeRobot 以 30 Hz 的动作时基返回 50 步，每步 16 个分量。

## 连接部署

在机器人电脑上运行 SSH 隧道并保持终端开启。示例使用 `7448` 端口转发远程推理服务（若有多个实例，可分别映射例如 `7448`、`7447`）。

```bash
ssh -NT -o ExitOnForwardFailure=yes -L 7448:127.0.0.1:7448 <user>@<policy-server-host>
```

取该实例实际使用的配置。客户端连接时会比较输入、输出和分量顺序。

```bash
scp <user>@<policy-server-host>:/path/to/book_water_015000/server.yaml ./server.yaml
```

在机器人电脑上使用 Python 3.12 或以上版本，以及部署对应的 LeRobot 0.7.1。部署工作树以 `83a9ac3d88f7426c9b460449d4e04bc3233c3a15` 为基础。客户端环境使用 PyTorch 2.13.0 和 torchvision 0.28.0 的 CPU 版，并安装对应 LeRobot 源码的 `remote` extra、`pyyaml`、`av` 和 `websockets>=14,<15`。客户端使用 LeRobot 提供的 Zenoh 会话与推理 API。[LeRobot Remote Inference](https://huggingface.co/docs/lerobot/main/remote_inference)

如果需要建立客户端环境，可从 Rollio 根目录运行下面的命令，并把 `/path/to/lerobot` 换成机器人电脑上的 LeRobot 工作树。

```bash
uv venv --python 3.12 ~/.venvs/rollio-book-water
source ~/.venvs/rollio-book-water/bin/activate
uv pip install --index https://download.pytorch.org/whl/cpu torch==2.13.0 torchvision==0.28.0
uv pip install '/path/to/lerobot[remote]' pyyaml av 'websockets>=14,<15'
```

在 Rollio 根目录检查端口和模型契约。

```bash
python scripts/run_piper_book_water_client.py --server-yaml ./server.yaml --check
```

要连另一个端口（例如 `7447`）的进程，用 `-L 7447:127.0.0.1:7447` 建立隧道，取用对应实例的 `server.yaml`，并给客户端加 `--endpoint tcp/127.0.0.1:7447`。

## 用真机观测请求一个动作块

先启动双臂状态发布和三路 640×480 相机的预览编码。左右 PiPER 都应发布 `arm/joint_position`、`arm/end_effector_pose` 和 `gripper/parallel_position`。如果这些信号尚未通过 Rollio WebSocket 暴露，可以启动提供观测的 cmd 网关。

```bash
rollio-device-cmd run --config config/piper-book-water-observations.toml
```

在 Rollio 根目录运行客户端。默认任务文本取自 `book_water` 采集数据。可使用 `--task` 指定任务，或使用 `--rollio-url` 指定观测网关。

```bash
PYTHONPATH="$PWD/robots/policy-client/src${PYTHONPATH:+:$PYTHONPATH}" \
  python scripts/run_piper_book_water_client.py \
  --server-yaml ./server.yaml --output ./book-water-actions.json
```

输出的 `actions` 是 `50×16` 矩阵，列与 `action_names` 一一对应。左右夹爪的 `.0` 是目标开度，`.1` 是使能分量。该命令只采集观测并导出预测。

复测已有观测时可用 `--observation-npz`。文件包含 `observation.state`、与它对应的 28 个 Unicode 字符串 `state_names`，以及三张原始 RGB 数组，键名为 `observation.images.third_person__color`、`observation.images.wrist_left__color` 和 `observation.images.wrist_right__color`。客户端按 YAML 中的名字重排状态。

## 真机短段执行

`run_piper_book_water_motion.py` 默认请求一个动作块并执行前 8 步。同步多块执行时，每块使用新观测，等待推理结束后再运行指定步数。客户端将发送目标裁到实测设备报告的限位内，限制单步关节变化，并核对实时关节反馈和控制模式。结束时撤销命令跟随。输出包括双臂实测最大关节位移和 PiPER 驱动报告的最后一条夹爪动作。

`--chunks 0` 表示不设动作块数量上限。执行仍按同步模式逐块进行，按 Ctrl+C 可停止，保护检查失败时也会停止。

如果采样到下发期间的关节位移超过 0.05 rad，或实时反馈与裁剪后首步目标的差值超过 0.12 rad，整块会在下发前被丢弃。客户端重新采样并推理，最多重试两次。连续三次未通过检查时，日志会记录两项最大偏差及对应的关节，然后退出命令跟随。

执行中若反馈与上一条命令的关节差值超过 `--tracking-tolerance-rad`，客户端会停止下发并退出命令跟随。默认阈值为 0.15 rad。下方的 80 块试跑使用 0.18 rad。每个完成的块记录双臂各自的最大跟踪误差，触发保护时记录块号、步号、关节、实测值、目标参考值和阈值。

执行试验的 PiPER 配置使用独立的设备总线和本机观测网关。臂和夹爪均以 `disabled` 启动，`[motion]` 使用已核对的设备报告及夹爪扭矩，设置 `gripper_width_and_enable = true`，保持 `home_on_start = false` 和 `home_on_exit = false`。启用 `record_sent_actions` 和 `record_home_training_actions` 可以读取驱动侧夹爪动作反馈。运行环境还需要能够导入 `rollio_device_piper` 和 `iceoryx2`。

```bash
python scripts/run_piper_book_water_motion.py \
  --server-yaml ./server.yaml \
  --left-root piper_left --right-root piper_right \
  --left-report robots/piper/device-info-left.json \
  --right-report robots/piper/device-info-right.json \
  --steps 30 --chunks 80 --tracking-tolerance-rad 0.18
```
