# Episode 各通道起止时间错位 — 根因报告

调查日期 2026-06-16。样本：`new_episode.mcap`（eager-IDR 修复后录制）。

> 历史报告：以下代码行号和“待实施”状态仅描述当时版本。2026-12-03
> 检查的合并版本已包含录制窗口过滤、停止后排空和新编码会话请求关键帧，
> 并带入 RealSense 新时钟映射。当前结论与剩余验收项见
> [时间轴复核与回归记录](timeline-alignment-audit-2026-12-03.md)。

## 结论（一句话）

相机起止错位的根因在 **encoder `recording_runtime.rs` 的录制窗口 + 缺新 IDR**，**不在 episode assembler**。传感器本来就对齐窗口；assembler 加 `[start,stop]` 裁剪救不了相机（裁前破解码、裁尾补不了欠采）。

## 权威基准

每个 episode 的 mcap metadata 写有 `start_time_us` / `stop_time_us`，即 controller 在 `RecordingStart`/`RecordingStop` 下发的 `controller_ts_us`。这是录制窗口的唯一权威定义。

`new_episode.mcap`：`start=1781606037461446` `stop=1781606042787964`，窗口 5326.5ms。

## 实测（各通道首/末样本相对窗口）

| 通道 | 首帧 − START | 末帧 − STOP |
|---|---|---|
| imu / gripper / tactile（全部）| **±13ms** | **−9 ~ −25ms** |
| head 相机 | **−301ms（早）** | −494ms（短）|
| hand 相机（left/right）| +66ms | −494 ~ −527ms（短）|

- **传感器贴合窗口**（亚采样级），无需处理。
- **head 相机首帧早 301ms** = 一帧捕获于 start 之前的陈 IDR 被吞进本集。
- **所有相机尾部短 ~494ms** = 接近 stop 的帧没进集（欠采，非越界）。

> 注意：早前"sensor 比相机晚 290ms"的结论是以**全局最早帧**（=head 那帧陈帧）为基准造成的错觉。换成权威窗口后，sensor 正常、相机才是异类。

## 代码层根因

### assembler（episode-mcap/src/runtime.rs）
- 样本准入两套门：
  - sensor/observation/action → 实时 `active_episode_index`（`RecordingStart` 置位、`RecordingStop` 清位）。准入即写，**不按 ts 裁**。
  - 相机 → `on_packet` 用 `header.episode_index`（encoder 打的）+ `seen_keyframe` 等首关键帧。
- `start_time_us`/`stop_time_us` 仅用于 ready 判定（L471）+ 写 metadata（L961-965），**从不裁样本**（`stage_episode_mcap` L817 的 k-way merge 全量写）。
- 但**即使加裁剪也治不了相机**：
  1. head 前 301ms 是 `IDR + P 帧`，且整集只有这一个 IDR（GOP 3-8s）。裁掉 IDR → 首保留帧是 P 帧 → 无法解码。
  2. 相机尾部是欠采（数据没到），裁剪只能删不能补。
  3. sensor 已在窗口内，裁了等于没裁。

### encoder（encoder/src/recording_runtime.rs）— 真病灶
- **前超界**：`recording_active` 翻 true（L145）后，主循环（L161-164）直接转发 `frame_subscriber` 里**积压的陈帧**（iceoryx 队列内早于 start 捕获的那帧），不按 `controller_ts_us` 裁 → head 吞进 start−301 的旧帧。
- **尾欠界**：收到 `RecordingStop` 立即 `recording_active=false`（L195），管线在途（capture→encode）最后 ~494ms 的帧被截，没排空到 `stop_time_us`。
- **head 缺新 IDR**：head 没在 start 时刻产新关键帧，只能靠 start 前的陈 IDR 开集；hand 拿到了新 IDR（+66ms）。说明 IDR 请求对 head 的覆盖/时序仍不稳（见 idr-on-record-start）。

## 建议修法（待批准，本次未实施）

均在 **encoder**，不在 assembler：

1. **前裁**：`recording_active` 翻 true 后，丢弃 `source_timestamp_us < controller_ts_us` 的帧。
   - 前提：必须保证**每相机**在 start 时刻都出新 IDR，否则裁掉 head 的陈 IDR 会破解码。
2. **尾排空**：收到 Stop 后不立即断，继续编码到 `source_timestamp_us <= stop_time_us` 再 `session.finish`。
3. **IDR 覆盖**：先查 head 为何 start 时没出新关键帧（IDR 请求时序/逐相机覆盖）。

可选 assembler 兜底：加 `[start,stop]` 裁剪（相机保留首 IDR 只裁尾、sensor 裁窗口外），防 sensor 越界，但**不是相机错位的解**。

## 验证脚本

`idr_perchan_delay.py`（每相机 IDR 延迟）等见仓库根，未提交。
