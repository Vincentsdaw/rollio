# 设计文档：Cora 接入重构二期 —— camera-cora 并入 bridge relay

- 日期：2026-06-12
- 分支：`feat/cora-bridge-redesign`（续一期）
- 状态：设计待评审 → 无人值守执行
- 一期参照：`design/2026-06-10-cora-bridge-redesign.md`（sensor/button/metadata 全完成，真机 e2e PASS）
- 部署参照：`design/2026-06-10-cora-deploy-reference.md`

---

## 1. 概述与动机

一期把 imu/tactile/gripper/button/metadata 从「各自建 DDS 参与者」收敛到「订唯一
`rollio-cora-bridge` 中继的原始 CDR 字节、本地解码」，参与者从 8 降到 3（剩 3 个 camera-cora）。

二期把 **camera-cora 也并入 bridge relay**，cora DDS 参与者归 **0**。camera 是重数据路径
（raw Image ~461KB/帧），是一期 §4.4 / §10 明确推迟的遗留门——relay 经 iceoryx2 搬大图像帧的
带宽/丢帧/CPU 可行性，**本期末尾真机验**。

### 决策记录（brainstorming 定稿）

| # | 决策 | 理由 |
|---|------|------|
| C1 | **raw + h264 都走 relay**，camera DDS 参与者归 0 | 完全对齐 sensor 风格；扛大帧风险，末尾真机验带宽 |
| C2 | camera-cora **Rust 重写**（镜像 metadata-cora） | 与 imu/tactile/gripper/metadata 同构，crate 统一 |
| C3 | **直接实现，末尾 e2e 验**，不单插 PoC 门 | 容量参数先拍保守值；带宽不行届时 fallback |
| C4 | setup 进 **CoraStep 加 camera 分区** | 与 sensor/button/metadata 同 tab，"同风格"=都 bridge 发现勾选 |
| C5 | 进程粒度 **一物理相机一进程**（聚合其 4 通道） | 同相机左右眼+raw/h264 关联（预览/录制配对），同现部署，比 Q6 一进程一topic 更合 camera |
| C6 | h264 annexb **端口为纯 Rust 模块** | 589 行纯 NAL 字节扫描无 DDS 依赖；保 crate 统一+可测，复用 C++ 测试向量 |
| C7 | relay 容量 **per-category profile** | camera 大帧不能用 sensor 小帧全局常量（64 history×461KB×6=175MB） |
| C8 | 分辨率/帧率 **动态读取**，不硬编码 | Image CDR 自带 width/height/encoding/step；fps 实测。删 640×480@25 默认 |
| C9 | setup 默认 **只勾 h264 录制路**，raw 手动勾 | 录制走 h264 小帧；raw 预览按需开 |

---

## 2. 架构总览

```
   Cora Fast-DDS        rollio-cora-bridge (一期已建，唯一 DDS 参与者)
   domain N ───────────▶  全量发现 + RPC + 按需 RawCdr relay
   (含 camera topic)        │
                            │ relay: cora/relay/<topic> (iceoryx2 原始 CDR 字节)
                            │   camera 类型用 camera 容量 profile (C7)
        ┌───────────────────┼────────────────────┐
        ▼                   ▼                     ▼
   imu/tactile/        metadata-cora       camera-cora (本期重写)
   gripper/button      (聚合多 topic)       一物理相机一进程, 聚合 4 通道
   (一期完成)                               relay_subscribe ×4
                                            ↓ decode CDR (C++ shim)
                                            ↓ raw: NV12→BGR8 / h264: annexb 校验
                                            ↓ 发 device/<bus_root>/<ch>/frames
                                                  (CameraFrameHeader, 下游不变)
                                            ▼
                                       encoder / 录制 / 预览 (照常)
```

camera DDS 参与者 3 → 0。bridge relay reader：12 个（3 相机 × 4 通道），按需开。

---

## 3. 组件设计（cameras/camera_cora Rust 重写）

现状：2829 行 C++/CMake crate（device_main.cpp 724 / channel_worker.cpp 1301 /
h264_annexb.cpp 589 / cora_types.cpp 215）。重写为 Rust crate（保留 cpp/ 仅 decode shim）。

### 3.1 C++ decode shim（standalone，无参与者）

镜像 metadata-cora 的 `cora_decode_camera_info`/`cora_decode_tf_message` 路线：

- `cora_decode_image(cdr, len, cb, user)`：复用生成 `sensor_msgs::msg::ImagePubSubType::deserialize`，
  回调出 `header(stamp,frame_id)` / `height` / `width` / `encoding` / `is_bigendian` / `step` /
  `data(ptr,len)`。
- `cora_decode_compressed_video(cdr, len, cb, user)`：复用
  `foxglove_msgs::msg::CompressedVideoPubSubType::deserialize`，回调出 `header` / `format` /
  `data(ptr,len)`（foxglove CompressedVideo 无 width/height，dims 由 h264 流内或 raw 边推）。
- `SerializedPayload_t` 别名输入字节；成功+异常路径都先 detach `data=null` 防 free 调用方 buffer。
- 字符串（frame_id/encoding/format）经 trampoline CStr→String 拷贝。
- salvage 现 cora_types.cpp 字段 marshalling 逻辑。**链 cora SDK**（同 tactile/gripper/metadata shim）。

### 3.2 h264 annexb（纯 Rust 模块，C6）

h264_annexb.cpp → `src/h264_annexb.rs`：start-code 扫描 + NAL 单元识别 + keyframe(IDR/SPS/PPS) 判定。
保留三档校验：`Scan`（每样本扫）/ `Metadata`（信上游 is_keyframe）/ `Auto`（前 N 样本扫，匹配后切
Metadata）。复用 tests/runtime.cpp 的 C++ 测试向量移植为 Rust 单测。

### 3.3 probe（RPC list，动态 profile，C8）

```
确保 bridge 在跑 → CoraBridgeClient::list_topics RPC
  → 筛 camera Image/CompressedVideo 有数据 topic（dds_leaf_type 匹配 Image/CompressedVideo）
  → 按 topic 前缀归并到 3 物理 mount（head/left_wrist/right_wrist 静态描述符）
  → 每 channel 短暂 relay_subscribe 采样 → decode 读真实 width/height/encoding + 实测 fps
  → 输出 [{id, name, driver=camera-cora, channels:[{cora_topic, kind, width, height, encoding, fps}]}]
```

不硬编码 640×480@25：分辨率从首帧 CDR 读，fps 在采样窗口实测。run 期 worker 用每帧 CDR 自带 dims。

### 3.4 run（per 物理相机，per-channel worker）

```
per 选中 channel:
  relay_subscribe(cora_topic) → RelaySubscriber(cora/relay/<topic>)
    → poll RelayFrame{ts_us, &[u8]} → cora_decode_image / cora_decode_compressed_video
    → raw: (可选) NV12→BGR8 转换;  h264: annexb 校验
    → publish frames 到 device/<bus_root>/<channel_type>/frames (CameraFrameHeader)
  退出: relay_unsubscribe
```

下游 frames 通道/CameraFrameHeader/encoder passthrough **完全不变**。ts 优先 msg header stamp，
否则 relay frame.ts_us（同其他设备）。

### 3.5 config

删 `cora_domain_id` / `cora_participant_name` / qos / dds_shm_segment_size。留：per-channel
`cora_topic`、`pixel_format`、`preview_enabled` / `record_enabled`、annexb 校验模式、`convert_to_bgr8`。
mapping 文件（per-device topic/type 覆盖）保留语义，去 DDS 字段。

### 3.6 selftest 子命令

per 相机：relay_subscribe 各 channel → decode N 秒 → 计数+末样本（width/height/encoding/keyframe）。
PASS = 每请求 channel decoded>0 && failed==0（同 metadata 防静默吞）。

---

## 4. 容量策略（camera 大帧，C7）

relay 常量现全局（rollio-bus）：`RELAY_QUEUE_CAP=1024`、`CORA_RELAY_BUFFER=64`(history)、
`INITIAL_MAX_SLICE_LEN=4096`。camera 大帧问题：

- 64 history × 461KB × 6 raw service = **~175MB**；4KB 初值首帧触发 ~7 次幂增 realloc 风暴。

**设计**：bridge 在 `relay_subscribe` 时按发现的 dds_type 选容量 profile：

| profile | history | initial_max_slice_len | 适用 |
|---------|---------|----------------------|------|
| sensor（现） | 64 | 4096 | imu/tactile/gripper/button/metadata |
| camera（新） | 4-8（最新帧导向） | ~512KB（省 realloc） | Image/CompressedVideo |

- 新增 rollio-bus 常量 `CORA_RELAY_CAMERA_BUFFER` / `CORA_RELAY_CAMERA_INITIAL_SLICE`。
- `RelayPublishers::ensure` 收 profile 参数；bridge relay_subscribe 按 `dds_leaf_type` 判 camera。
- crossbeam queue（1024）共享保留：主循环每几 ms 排空，深度不致命（满则丢最新帧，camera 可容忍）。
- 保守取值；末尾 e2e 实测带宽/丢帧后微调（C3）。

---

## 5. Setup UI（CoraStep 加 camera 分区，C4/C9）

- CoraStep 上半：sensor/button/metadata 单行 topic 表（不动）。
- CoraStep 下半 **新 camera 分区**：按物理相机（head/left_wrist/right_wrist）分组，每组列 4 通道
  （left/right × raw/h264），带 preview/record toggle、像素格式、driver=camera-cora。
- **默认勾选（C9）**：h264 录制通道默认勾；raw 预览通道默认不勾，手动开。
- 前端 `isRelayCoraDevice`（现 `ends_with('-cora') && != 'camera-cora'`）→ **去掉 camera-cora 排除**，
  加 camera 专属渲染分支（grouped 卡片，非单行）。protocol 类型加 camera channel 字段
  （cora_topic/kind/preview/record/pixel_format）。
- 后端：camera-cora 已在 `known_device_executables`；probe 返 relay 描述符；runtime config binding 从
  CoraStep 出。复用现 `setup_toggle_device`/`setup_set_device_name`，camera 通道勾选走 channel-level config。

---

## 6. Controller

- discovery：camera probe 现需 bridge ready（一期 `CoraBridgeHandle` 已统一确保，先于 discovery+collect）。
- runtime：camera 作 relay device spawn（无 DDS），**一物理相机一进程**（C5，聚合 4 通道，复用现多-channel
  device 框架）。
- 删 camera device-side DDS domain/participant 注入（P6a 当时 scope 只动 relay 驱动、留了 camera 的 DDS
  配置；现 camera 入 relay，其 domain/participant/qos 一并清）。

---

## 7. 测试策略

- **单元**：CDR decode（喂已知 Image/CompressedVideo CDR 字节 → 验结构体，无 DDS）；h264 annexb Rust
  端口（复用 tests/runtime.cpp C++ 测试向量）；config parse；topic→mount 归并。
- **selftest**：per 相机 relay decode N 帧（§3.6）。
- **e2e（大帧遗留门，本期末尾真机验）**：真机（.73 当前 domain 0）bridge → 3 camera relay → frames →
  encoder/录制 MCAP。**测带宽/丢帧/CPU/延迟**：raw ~69MB/s 经 2-memcpy relay 路径是否可接受；
  h264 录制路完整；MCAP camera 通道齐、无 gap。对比一期 §6h（camera 走自有 DDS 时 29.8fps）。
- **回归**：现有设备/控制器/encoder/录制/setup 测试套保持绿。

---

## 8. 风险与遗留门

| 风险 | 缓解 |
|------|------|
| **大帧带宽**（核心，末尾验）：69MB/s raw 经 2-memcpy relay | 末尾 e2e 实测；不可接受 fallback=降 raw relay / 推 cora SHM-only（一期 §6h 已识别唯一大杠杆） |
| relay history 内存（camera 大帧） | camera per-category 小 history（§4） |
| h264 annexb Rust 端口正确性 | 复用 C++ 测试向量 |
| encoder passthrough 回归 | frames 下游不变；e2e 验录制 h264 路径完整 |
| 首帧 realloc 风暴 | camera initial_max_slice_len ~512KB（§4） |

单点边界同一期：bridge 崩则 camera 数据断 → supervisor 重启 + relay topic `open_or_create` 自动重连。

---

## 9. 改动面

**改动：**
- `cameras/camera_cora/`：C++ → Rust 重写（cpp/ 仅留 decode shim：`cora_decode_image` /
  `cora_decode_compressed_video`）；h264 annexb 转 Rust；probe 查 bridge；run 订 relay；config 去 DDS。
- `rollio-bus`：新增 camera relay 容量常量 `CORA_RELAY_CAMERA_*`。
- `cora-bridge/src/relay.rs` + `main.rs`：`ensure`/`relay_subscribe` 按 dds_type 选容量 profile。
- `controller/src/discovery.rs` + `runtime_*`：camera relay spawn、去 camera DDS 配置注入。
- `controller/src/setup/` + `ui/web`：CoraStep camera 分区、`isRelayCoraDevice` 放开 camera、protocol 类型。
- `build.sh` / `Makefile` / `debian-cora`：camera-cora 打包路径（Rust binary，链 SDK 须 LD_LIBRARY_PATH
  wrapper，同其他 shim 设备）。

**删除：** camera-cora 自起 DDS 参与者路径（device_main.cpp DDS init、channel_worker ChannelReader）。

---

## 10. 实现计划

转 writing-plans skill 出详细实现计划，拆 task（subagent 驱动执行，同一期 P2–P6 模式）。
**禁 `--no-verify` / `core.hooksPath=/dev/null`**（一期 P5 踩过 subagent 绕 host pre-commit）；
hooks 在 host 跑 clippy/fmt/test。编译 `docker exec -it ybuild make TARGET_ARCH=arm64 BUILD_TYPE=release
build package`；真机 `ssh root@192.168.31.73`（当前 domain 0）。
