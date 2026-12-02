# 设计文档：Cora 接入重构 —— 单 bridge 全量发现 + relay + setup 勾选

- 日期：2026-06-10
- 分支：从 `dev/stars` 新开（不复用 `feat/cora-bridge-consolidation`）
- 状态：设计待评审
- 一期范围：sensor（imu / tactile / gripper）+ button + metadata；camera 暂不动

---

## 1. 概述与动机

当前每个 cora 设备进程各自创建一个 Fast-DDS 参与者：imu / tactile / gripper / camera /
metadata-writer / clapper（按钮）≈ 6–7 个。多参与者在 UDP 多播发现阶段产生 O(N²) 风暴，
实测占 rollio Fast-DDS CPU 的约 95%。此外，每个设备 `probe` 时还会**各自**再起一个临时
参与者扫 3 秒，发现期同样是 N 参与者并存。

本设计把所有 cora DDS 接入收敛到**唯一一个** `rollio-cora-bridge` 进程：

- bridge 是系统中唯一碰 DDS 的进程，负责**全量发现**与**按需中继**。
- 各 cora 设备不再连 DDS，改为订阅 bridge 中继到 iceoryx2 上的**原始 CDR 字节**并本地解码。
- setup 新增专门的 cora 标签页：列出 bridge 发现的、且有对应已实现 driver、且当前有数据的
  topic，由用户勾选，写入运行配置。
- 设备彻底不关心 `domain_id` / `qos` / 参与者名 —— 全部归 bridge。

参与者数从 N+ 降到 1（camera 一期保留自有参与者，后续并入）。

---

## 2. 架构总览

```
                    ┌─────────────────────────────────────┐
   Cora Fast-DDS    │       rollio-cora-bridge (新)        │
   domain N ───────▶│  唯一 DDS 参与者 · persistent-lazy   │
   (所有 topic)     │                                     │
                    │  ① 全量发现: Listener 持续收集       │
                    │     (topic,type,qos)，日志记全部     │
                    │  ② RPC 服务 (iceoryx2 req-resp):     │
                    │     list_topics()                   │
                    │     relay_subscribe(topic)   ┐引用   │
                    │     relay_unsubscribe(topic) ┘计数   │
                    │  ③ relay: 被订阅的 topic →          │
                    │     类型擦除 RawCdr reader →         │
                    │     原始 CDR 字节 publish 到         │
                    │     cora/relay/<topic>              │
                    └──────┬───────────────────┬──────────┘
                  RPC+relay│                   │RPC+relay
        ┌─────────────┬────┴──────┬────────────┴─────┐
        ▼             ▼           ▼                  ▼
   imu/tactile/    button-cora  metadata-cora     (camera: 一期不动)
   gripper         (删 clapper)  (聚合多 topic)
   一进程一 topic   一进程一 topic 一进程多 topic
        │             │           │
        ▼             ▼           ▼
   samples/<ch>/  control/      录制元数据 (latched MCAP)
   <kind>         episode-command
        └─────────────┴───────────┴──────▶ rollio iceoryx2 总线（下游照常）
```

四组件职责：

1. **rollio-cora-bridge（新进程）** —— 唯一碰 DDS。全量发现 + RPC + 按需 relay（类型擦除，
   只搬原始 CDR 字节）。controller 首次需要时拉起，之后常驻（persistent-but-lazy）。
2. **cora 设备（imu / tactile / gripper / button / metadata，各自独立二进制）** —— 自声明
   支持的 DDS 类型（静态）。`probe` 不起 DDS，改 RPC 查 bridge 清单，筛“本设备支持 + 有数据”
   的 topic 返回。`run` 时订 relay 字节、本地解码、（sensor）时钟锚定、产出各自下游消息。
   彻底不碰 `domain_id` / `qos`。
3. **controller** —— discovery 前确保 bridge 已起；复用现有“跑各设备 probe + 聚合”流程；
   runtime 照常 spawn 选中设备（现在它们只订 relay、不起 DDS）。
4. **setup UI** —— 新 cora 标签页，列聚合 probe 结果（支持且有数据的 topic），勾选 → 写入
   config 绑定。

---

## 3. 数据流与接口

### 3.0 关键实现约束：参与者必须由 cora SDK 创建（P2a 实测验证，遗留门已拆）

**结论（2026-06-10 真机 P2a PoC 验证，domain 31）：** bridge 的 DDS 参与者**必须**通过 cora
SDK 创建 —— `framework::dds::DDSParticipant::instance().initialize(DDSConfig{domain_id,
participant_name, use_shared_memory=true, use_udp=true})` —— **不能**用裸 Fast-DDS
`DomainParticipantFactory::create_participant`。

**实测证据：** 裸 Fast-DDS 参与者（即便 `use_builtin_transports=false` 显式加 SHM+UDP 传输）能
通过 UDP 发现与 cora Imu writer **matched**（`subscription_matched current_count=1`），但
**收到零数据**（`on_data_available` 从不触发）。改用 cora SDK 创建参与者后，**立即正常接收**：
`/robot/imu/head/data` 持续 ~98Hz、每帧 332B 的 `sensor_msgs::msg::dds_::Imu_` 原始 CDR
（封装头 `00 01 00 00` = CDR_LE）。根因：SDK 的 `createParticipant` 配了 cora writer 同主机投递
所需的 `Shared memory transport(segment 2MB) + UDP` 传输/QoS 组合；裸默认参与者缺这套配置 →
matched 但不投递。

**类型擦除照常可行：** 在 SDK 参与者上挂自定义 `RawCdrType : fastdds::dds::TopicDataType`
（`deserialize` 把 `SerializedPayload_t` 原样 memcpy 进 buffer），即可类型无关中继。验证过的配方：
- `register_type(participant)` 用发现到的 wire 类型名（如 `sensor_msgs::msg::dds_::Imu_`）；
- `sdk.getOrCreateTopic(dds_topic, type_name)` + `sdk.subscriber()->create_datareader(...)`；
- reader QoS：`RELIABLE`（匹配 writer，ros2 实测 writer = RELIABLE/VOLATILE）+
  `history_memory_policy = PREALLOCATED_WITH_REALLOC`（typeSize 提示设小值如 4，按帧增长 buffer，
  接受 332B+ 变长 CDR）；
- 发现：`participant()->set_listener(&DiscoveryListener, StatusMask::none())` 拿 `(topic→type)`，
  发现完置回 `nullptr`。

**影响：** bridge 链接 cora SDK（`find_package(cora)` / `cora::framework`），不再是“纯 Fast-DDS、
不碰 cora SDK”。仍是**单参与者**（SDK 的 `DDSParticipant` 单例），全量发现 + RawCdr 中继都在它上面。
§10 的“类型擦除 reader 实活 PoC”遗留门**已关闭**。

### 3.1 全量发现

bridge 在唯一参与者上安装 `DomainParticipantListener`，持续收集 `(topic, dds_type, qos)`
三元组，**日志记录全部**发现的 topic（含没有对应 driver 的）。沿用现有 `cora_discovery`
的清洗规则：`dds_leaf_type()` 取语义类型名、`is_external_topic()` 过滤 builtin 泄漏。

### 3.2 RPC 接口（iceoryx2 request-response，新服务 `cora/bridge/control`）

| 调用 | 请求 | 响应 | 用途 |
|------|------|------|------|
| `list_topics` | — | `[(topic, dds_type, qos)]` 当前发现快照 | 设备 probe |
| `relay_subscribe` | `topic` | `ok / err` | 引用计数 +1；首次为该 topic 开 RawCdr reader |
| `relay_unsubscribe` | `topic` | `ok` | 引用计数 -1；归零停 reader |

引用计数 + 存活兜底：bridge 不只信 RPC 计数。周期性检查 `cora/relay/<topic>` 是否仍有
iceoryx2 订阅者；若设备崩溃未发 `relay_unsubscribe` 导致计数泄漏，订阅者归零即停 reader
并清零计数。多个设备订同一 topic 时计数 > 1，共享同一 reader，最后一个退出才停。

### 3.3 relay 数据通道

对每个被订阅 topic，bridge 开类型擦除 `RawCdrType` reader，把**原始 CDR 字节** + 最小头
（topic 名、SDK 接收时间戳）publish 到 iceoryx2 `cora/relay/<ros_topic>`（service 名由
ros_topic 派生，helper 放 `rollio-bus`）。bridge 不解码、不懂消息语义。

### 3.4 设备 probe 流程（复用 `probe --json`，去 DDS）

```
确保 bridge 在跑 → RPC list_topics → 过滤(本设备支持类型 ∧ 该 topic 有数据)
  → 输出 [{id, name, driver, cora_topic, ...}]   ← 不再含 domain/qos
```

“本设备支持类型”由各 device 静态声明（见 §5）。“有数据”= 出现在 bridge 当前发现快照里。

### 3.5 设备 run 流程

sensor（imu 示例）：
```
relay_subscribe(topic) → 订 cora/relay/<topic> → 收 CDR 字节
  → 本地 PubSubType::deserialize（standalone，不连 DDS）
  → DeviceClockOffset 时钟锚定（沿用 dev/stars）
  → 发 samples/<ch>/<kind>
退出: relay_unsubscribe(topic)
```

关键变化：设备从“SDK reader 直接给结构体”改为“从 relay 字节本地解码 CDR”。解码用各 msg
的 generated `PubSubType`（C++ shim 暴露 standalone deserialize），设备不建 DDS 参与者。

button / metadata 的 run 产出不同（§4.2 / §4.3），但接入前半段（relay_subscribe → 订字节
→ 解码）完全一致。

### 3.6 bridge 生命周期（persistent-but-lazy）

controller 在以下时机确保 bridge 已 spawn：① setup discovery 之前；② runtime plan 含任一
cora 设备时。首次拉起后常驻；崩溃按现有 supervisor 策略重启。bridge 重启后，relay topic 以
`open_or_create` 复建，设备自动续上。无任何 cora 需求时不拉起（省掉空载参与者）。

---

## 4. 设备清单与一期范围

| driver | 支持类型 | 进程模型 | 下游输出 | 一期 |
|--------|----------|----------|----------|------|
| imu-cora | `sensor_msgs/Imu` | 一进程一 topic | `samples/<ch>/imu_accel_gyro` | ✅ |
| tactile-cora | `sensor_msgs/PointCloud2` | 一进程一 topic | `samples/<ch>/tactile_point_cloud2` | ✅ |
| gripper-cora | `sensor_msgs/JointState` | 一进程一 topic | `samples/<ch>/<gripper>` | ✅ |
| button-cora（新） | `std_msgs/Bool`（cora 按钮） | 一进程一 topic | `control/episode-command` | ✅ |
| metadata-cora（改名） | `sensor_msgs/CameraInfo` + `tf2_msgs/TFMessage` | 一进程聚合多 topic | latched MCAP 录制元数据 | ✅ |
| camera-cora | `sensor_msgs/Image` 等 | （不动） | （现有图像管线） | ❌ 后续 |

进程粒度按 driver 而定：sensor / button 一进程一 topic；metadata 聚合多 topic（现有 device
多-channel 框架天然支持）。

> 类型已由部署机实测确认（`design/2026-06-10-cora-deploy-reference.md`）：tactile 是标准
> `sensor_msgs/PointCloud2`（非自定义类型），gripper 是 `sensor_msgs/JointState`。
>
> **Q6 进程粒度（实测后确认）：** 现 dev/stars 部署用 `runtime_device_configs` 把 sensor
> 按 driver **分组**（imu 1 进程 3 channel 等）。本设计**坚持一进程一 topic** → P6 controller
> 须改 cora 设备的分组逻辑，让每个选中 topic spawn 一个独立设备进程（进程无 DDS 参与者，开销低）。

### 4.1 sensor（imu / tactile / gripper）

按 §3.4 / §3.5 改造。删除各 crate 内 `cora.rs` 的自起参与者路径（`Bridge::new` /
`subscribe_imu`）和 `probe.rs` 的本地 `discover_topics` DDS sweep；新增 RPC 客户端 +
standalone CDR 解码。config 删 `cora_domain_id` / `cora_participant_name` / qos 字段。

### 4.2 button-cora（新 crate，删 clapper）

clapper 当前是独立子项目（不依赖 rollio-bus），自起 DDS 订 Bool 按钮 topic，做双击检测发
`EpisodeCommand`。本设计将其重写为标准 cora device：

- 走标准 CLI：`probe`（声明支持 `std_msgs/Bool`，查 bridge 筛有数据）/ `run`。
- `run`：`relay_subscribe` → 订 relay 字节 → 解码 Bool → **双击/边沿 FSM** → 发 `EpisodeCommand`。
- 双击/边沿逻辑从 `clapper/src/{state.rs, run.rs}` 原样搬入（EdgeDetector + Armed/timeout，
  `double_click_window_ms` 默认 500，与现 clapper 部署一致）。
- 输出**复用** `control/episode-command` 服务 + `EpisodeCommand` 类型，caps 对齐
  `controller/src/collect.rs`（`EPISODE_COMMAND_MAX_{PUBLISHERS,SUBSCRIBERS,NODES}`）→
  **controller episode FSM 零改动**。
- 一进程一 topic：多按钮 = 多 button-cora 进程，各自独立 FSM。
- setup tab：按钮 topic 可勾选，标角色=episode 触发；config 记 `driver=button-cora` + 双击参数。
- **删除 `clapper/` 子项目。**

### 4.3 metadata-cora（`metadata-writer-cora` 改名 + 标准化）

现状是 controller-spawn 的 singleton、run-only、订固定 topic、不走发现。改造为与其他 cora
设备一致：

- **改名** `metadata-writer-cora` → `metadata-cora`（二进制 `rollio-device-metadata-cora`）。
- 走标准 `probe`：声明支持 `sensor_msgs/CameraInfo` + `tf2_msgs/TFMessage`，查 bridge 筛有数据。
- **走 setup 勾选**：用户在 tab 选 camera_info / tf_static topic。
- 从 `discovery.rs` 的 `non_probeable_device_executables()` 移除，加入
  `known_device_executables()`。
- 运行时**一进程聚合多 topic**：勾选的所有 metadata topic 绑到同一 metadata-cora 实例（多
  channel），一个进程 `relay_subscribe` 全部、本地解码、聚合成一份 latched 录制元数据。
- 去 DDS：删 `cora_domain_id` / `cora_participant_name` / qos + 自起 Bridge；改订 relay。
- 下游元数据注入路径（latched MCAP）保持不变。

### 4.4 camera（一期不动）

`camera-cora` 保留自有 DDS 参与者与现有 C++/encoder 图像管线（重数据路径，单参与者，影响小）。
bridge 的全量发现仍会**列出** camera topic（日志可见），但一期不为其开 relay。后续验证 relay
搬运大图像帧（zero-copy + 每帧一次 memcpy）可行后再并入。

---

## 5. type → driver 匹配（设备自声明）

去中心化：每个 cora device 在二进制内静态声明“我支持哪些 DDS 类型”。`probe` 用这张静态表过滤
bridge 清单。controller 现有“跑所有已知 cora device 的 probe + 聚合”流程即自动得到
type→driver 匹配，无需中心注册表。新增一个 device = 加进 `known_device_executables()` 即自动
出现在发现里。匹配语义用 `dds_leaf_type()`（`sensor_msgs::msg::dds_::Imu_` → `Imu`），避免子串
误判。

---

## 6. setup UI（cora 标签页）

新增专门的 cora 配置标签页：

- 数据源：controller 聚合各 cora device `probe` 的结果（支持且有数据的 topic）。
- 每行：topic 名、dds 类型、匹配到的 driver、可勾选。
- 不展示“无对应 driver / 灰显”项（按评审决定，只列支持且有数据的）。
- button topic 标注角色=episode 触发；metadata topic 勾选归并到同一 metadata-cora 实例。
- 勾选 → 生成 device binding 写入 config（bus_root / channel_type 从 topic 派生，可编辑名称）。

---

## 7. 错误处理与边界

| 场景 | 处理 |
|------|------|
| bridge 没起 / RPC 超时 | probe 返回空清单 + stderr 日志，不崩 setup；controller 拉起 bridge 失败 → 记录，cora 整体不可发现 |
| relay_subscribe 失败 | 设备 `run` 启动失败退出，交 supervisor（sensor/button 非 FATAL；metadata 视其在 collect 中的角色而定） |
| topic publisher 下线 | relay reader 收不到 → 设备 LatestSlot 不更新 → 下游沿用“无新样本”行为；mode info 仍 Enabled |
| CDR 解码失败 | 跳过该帧 + 计数日志，不退出（坏帧不致命） |
| 设备崩溃未 unsubscribe（计数泄漏） | bridge 订阅者存活兜底：周期检查 relay topic 订阅者，归零停 reader + 清计数（§3.2） |
| 多设备订同一 topic | 引用计数 > 1，共享一个 reader |

单点边界：bridge 崩则所有 cora 数据断 → 靠 supervisor 重启 + 设备 relay topic `open_or_create`
自动重连。

---

## 8. 测试策略

- **单元**：RPC 消息序列化往返；relay service 命名 helper；CDR decode（喂已知 CDR 字节 → 验
  结构体，无需 DDS）；type→driver 匹配；button 双击/边沿 FSM（沿用 clapper 现有测试）。
- **集成**：bridge + 本地 DDS publisher（cora SDK loopback）→ 验 `list_topics`、`relay_subscribe`
  后 relay 字节落到 `cora/relay/<topic>`、引用计数归零停转。
- **e2e（遗留门）**：真机 domain 31，imu 全链路 probe→run→samples；button 单击/双击 → episode；
  metadata 聚合注入。dev box 无 arm64 交叉链，须真机跑。
- **回归**：现有设备 / 控制器 / episode 测试套保持绿。

---

## 9. 改动面

**新增：**
- `cora-bridge/` crate（二进制 `rollio-cora-bridge`）：发现 + RPC + RawCdr relay；C++ shim 复用
  现有 `discover_topics` Listener，新增类型擦除 reader + standalone deserialize 导出。
- `sensors/button_cora/` crate（新，吸收 clapper 逻辑）。
- `rollio-bus`：RPC 消息类型（list / subscribe / unsubscribe）、relay service 命名 helper、
  `cora/relay/<topic>` 约定、RPC 客户端封装。

**改动：**
- `sensors/{imu,tactile}_cora`、`robots/gripper_cora`：`probe.rs` 查 bridge；`cora.rs`/`run.rs`
  改 relay 字节解码、删自起参与者；config 删 domain/qos。
- `sensors/metadata_writer_cora` → `sensors/metadata_cora`：改名 + 标准化 probe + 聚合 relay
  解码 + 去 DDS。
- `controller/src/discovery.rs`：discovery 前拉起 bridge；`metadata-cora` 从 non_probeable
  移到 known；（移除/替换 camera 之外的 cora DDS probe 假设）。
- `controller/src/setup/`：cora 标签页数据。
- `ui/web`：新 cora 标签页组件。

**删除：**
- `clapper/` 子项目。

---

## 10. 风险与遗留门

- ~~**类型擦除 reader 实活 PoC**~~：**已关闭（2026-06-10 真机验证通过）**。结论见 §3.0——
  参与者必须经 cora SDK 创建（裸 Fast-DDS matched 但零收）；RawCdrType reader 正常收到
  imu 332B CDR @98Hz。
- RPC + relay 增加 bridge↔设备 IPC 跳数；端到端延迟须真机测（尤其 button 触发实时性，叠加双击
  窗口最多 1s 延迟）。
- 解码迁移到设备侧：须保证 generated `PubSubType` 在“无 DDS 参与者”下可独立 deserialize。
- metadata 聚合改 relay 后，latched 元数据时序须验证（录制起始前元数据已就绪）。

---

## 11. 决策记录

| # | 决策 |
|---|------|
| Q1 | bridge relay 原始 CDR 字节（类型擦除），设备本地解码 |
| Q2 | type→driver 由设备自声明（去中心化） |
| Q3 | bridge persistent-but-lazy，controller 拉起 |
| Q4 | 发现走 iceoryx2 request-response RPC |
| Q5 | 一期 sensor + button + metadata；camera 后续 |
| Q6 | sensor/button 一进程一 topic；metadata 一进程聚合多 topic |
| Q7 | 从 dev/stars 新开分支，忽略 feat/cora-bridge-consolidation |
| Q8 | 懒转发：全量发现/列出，只中继被绑定 topic |
| Q9 | 设备启动时 RPC 申请中继（引用计数 + 订阅者存活兜底） |
| Q10 | 复用 probe，去 DDS，改查 bridge，返回“支持且有数据”topic |
| Q11 | setup 只显示支持且有数据的 topic（不灰显无 driver 项） |
| Q12 | button 重写为标准 button-cora device，删 clapper |
| Q13 | metadata 改名 metadata-cora，标准化 probe + setup 勾选 |
