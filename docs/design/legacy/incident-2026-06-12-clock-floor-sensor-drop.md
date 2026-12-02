# 故障复盘：系统时钟回退导致 CAN 链路传感器数据全丢（2026-06-12）

## 现象

- DDS 总线上有数据（`ros2 topic hz` 实测 imu ~95 Hz / gripper ~100 Hz / tactile ~83 Hz），但 rollio 不转发：visualizer 统计 `robot_msgs=0`，IMU/gripper/tactile 曲线全无。
- 相机六路完全正常（30 fps，`recv=pub`，零丢帧）。
- 录制时 episode 卡在 pending，无法保存，只能 abort。
- 配置与软件完全未改：刷机装包后正常，运行一段时间后坏掉；**重启不恢复**（清 `/dev/shm`、`/tmp/iceoryx2` 也无效）；**重新刷机恢复**。

## 根因

**系统墙钟跌回 2000 年 → `DeviceClockOffset` 拒绝锚定 → 传感器桥静默丢弃 100% 样本。**

机制链（每环都有实证）：

1. **板子 RTC 掉电后回到 ~2000-01-01 epoch**。故障时实测 `date` = `Sat Jan 1 00:41 UTC 2000`，`timedatectl` 显示 `System clock synchronized: no`。
2. **机器人网段没有可达的真 NTP 源**。chrony 回落到本地参考时钟（journal 实测 `refid: 7F7F0101` = 127.127.1.1 LOCAL），自我标记"已同步"。`rollio-collect.service` 的 `ExecStartPre`（`chronyc waitsync`）被这个假同步骗过，带着 2000 年的钟放行启动。
3. `rollio-bus/src/clock.rs` 中 `SANE_EPOCH_FLOOR_US = 1_735_689_600_000_000`（2025-01-01）。`DeviceClockOffset::observe()` 在 `SystemTime::now()` 低于该下限时拒绝锚定 device→wall 的时钟偏移（防止把差 26 年的 offset 烤进整个 episode——守卫意图本身正确）。
4. 走 CAN 的设备桥（gripper / tactile / imu）对 `observe() == false` 的处理是**静默 `return` 丢样本，不打任何日志**（`robots/gripper_cora/src/run.rs:431-435`）。钟永远低于 2025 → 永久全丢。
5. 相机桥不经过 `DeviceClockOffset` → 不受影响 → 造成"只有 CAN 链路收不到"的表象。
6. 传感器是录制必需通道，0 样本 → assembler 永远凑不齐 EOS → episode 卡 pending → 只能 abort。

## 为什么各种现象都对得上

| 现象 | 解释 |
|---|---|
| 刷机后正常 | 刷机/调试流程把系统时间设到了真实时间（≥2025） |
| "运行半天后坏" | 期间发生断电/重启，RTC 失忆回 2000 |
| 重启不恢复 | 钟还是 2000，floor 检查永远 false |
| 清 /dev/shm 无效 | 与共享内存无关 |
| 重新刷机恢复 | 时钟又被设对了 |
| ros2 能收、rollio 收不到 | 丢弃发生在 rollio 桥进程内部，DDS 层（发现/QoS/传输）完好 |
| 相机正常 | 相机路径无 DeviceClockOffset 门控 |
| 只能 abort 不能 save | 必录通道空，EOS 凑不齐 |

注意：gripper 的 `header.stamp` 本来就是设备本地单调小数值（非 epoch，如 `sec: 3481`），健康态也如此，**不是**故障线索。

## 双向因果验证（真机 192.168.50.1）

- 故障态：`date -s "2026-06-12 ..."` + `hwclock -w` + 重启 rollio → `robot_msgs` 0 → 792，传感器曲线恢复。
- 反向复现：`date -s "2000-01-01 01:00:00"` + 重启 rollio → `robot_msgs=0` 复现。
- 再恢复：时间设回 2026 → 数据恢复。

## 应急处置（现场可用）

```bash
date -s "<真实UTC时间>"        # 例: date -s "2026-06-12 08:40:00"
hwclock -w                     # 写回 RTC，防热重启复发
systemctl restart rollio-collect
```

## 长期修复建议（按优先级）

1. **代码——可观测性**：`observe()` 返回 false 时打 rate-limited `warn!`（"wall clock un-synced (<2025), dropping samples"），并把"时钟未同步"上报 control-server 健康状态/UI。本次静默丢弃是排障最大成本。
2. **启动门控**：`ExecStartPre` 在 `chronyc waitsync` 之后校验 `refid != 7F7F0101`（或直接校验 epoch ≥ floor），不满足则拒绝启动并给出明确报错，而不是带病放行。
3. **部署——时间源**：给 chrony 配真实时间源（如采集 host 作 NTP server：`server 192.168.50.x iburst` + `makestep 1.0 -1`），并移除/降级 local fallback，避免假同步。
4. **硬件**：检查 RTC 电池。装好电池 + `hwclock -w` 后，断电也不再回 2000。

## 时间线（UTC）

- 故障期多次会话：系统钟 = 2000-01-01，传感器通道全程 0 样本。
- 2026-06-12 08:20 设钟 2026 + 写 RTC + 重启 rollio → 08:25 `robot_msgs=792`，恢复。
- 08:39 反向实验设钟 2000 → 复现 `robot_msgs=0`。
- 08:40 恢复 2026 → 恢复正常。
