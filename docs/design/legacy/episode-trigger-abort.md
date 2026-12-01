# Design Spec: Episode Control — Trigger/Abort 两键模型 + Clapper 硬件桥接

## 概述

将 episode 控制从 4 命令模型（Start/Stop/Keep/Discard）简化为 2 命令模型（Trigger/Abort），
并新增独立 `clapper` 子项目作为硬件按钮→IPC 总线的桥接器。

### 设计动机

- 物理按钮只有"单击"和"双击"两种语义，4 命令模型无法直接映射
- Controller 侧 FSM 成为唯一权威，所有输入源（硬件按钮、terminal UI、web UI）共享同一套两键协议
- 简化接入面，降低 UI 和硬件驱动的实现复杂度

---

## 1. 命令语义

| 命令 | 物理输入 | FSM 行为 |
|------|----------|----------|
| `Trigger` | 单击（一次完整 press→release，窗口内无第二次点击） | 状态机前进一步：Idle→Recording, Recording→Pending, Pending→Idle(keep) |
| `Abort` | 双击（1s 内两次完整 press→release） | 中止当前 episode：Idle→无操作, Recording→stop+discard, Pending→discard |

默认 `double_click_window_ms = 1000`。

### 1.1 Clapper 双击检测状态机

采用**延迟发送策略**，避免撤回已发命令：

```
                  ┌─────────────────────────────────────────┐
                  │              Per-Topic State             │
                  ├─────────────────────────────────────────┤
                  │  Idle ──(release)──► Armed(t_release)   │
                  │  Armed ──(timeout)──► emit Trigger      │
                  │  Armed ──(release within window)──►     │
                  │         emit Abort, cancel timer        │
                  └─────────────────────────────────────────┘
```

详细流程：

1. 按钮释放（falling edge，且有匹配的 rising edge）→ 进入 `Armed` 状态，记录 release 时间戳，启动 `double_click_window_ms` 定时器
2. 定时器到期前收到同一 topic 第二次释放 → 判定双击 → 发送 `Abort`，取消定时器，回到 Idle
3. 定时器到期无第二次释放 → 判定单击 → 发送 `Trigger`，回到 Idle

注意：Trigger 的发送有最多 `double_click_window_ms` 的延迟。对于 episode 录制场景这是可接受的（1s 延迟不影响数据完整性，录制起始帧由 controller 时间戳决定）。

### 1.2 EdgeDetector（不变）

每个 topic 独立的边沿检测器，过滤重复 Bool 样本：
- 首个样本不产生事件（避免启动时误触发）
- 仅在 0→1（rising）和 1→0（falling）时产生事件

---

## 2. 类型层变更 (`rollio-types`)

### 2.1 `src/messages.rs` — EpisodeCommand 枚举

```rust
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[type_name("EpisodeCommand")]
#[repr(C)]
pub enum EpisodeCommand {
    Trigger,
    Abort,
}
```

wire name 映射：
- `Trigger` → `"episode_trigger"`
- `Abort` → `"episode_abort"`

### 2.2 `src/config.rs` — UiRuntimeConfig

UI 按键配置从 4 个缩减为 2 个：

```rust
pub struct UiRuntimeConfig {
    // ...existing fields...
    pub trigger_key: String,  // default "s"
    pub abort_key: String,    // default "x"
}
```

移除：`start_key`, `stop_key`, `keep_key`, `discard_key`。

---

## 3. Controller FSM 重写 (`controller/src/episode.rs`)

### 3.1 `handle_command` 签名变更

```rust
// 旧：返回单个事件或错误
fn handle_command(&mut self, command: EpisodeCommand, now: Instant)
    -> Result<ControlEvent, String>

// 新：返回零或多个事件（Abort 可产生两个事件）
fn handle_command(&mut self, command: EpisodeCommand, now: Instant)
    -> Vec<ControlEvent>
```

### 3.2 FSM 转换表

| 当前状态 | 命令 | 产生事件 | 新状态 |
|----------|------|----------|--------|
| Idle | Trigger | `RecordingStart` | Recording |
| Recording | Trigger | `RecordingStop` | Pending |
| Pending | Trigger | `EpisodeKeep` | Idle |
| Idle | Abort | （空） | Idle |
| Recording | Abort | `RecordingStop` + `EpisodeDiscard` | Idle |
| Pending | Abort | `EpisodeDiscard` | Idle |

### 3.3 内部辅助方法

将每个转换提取为独立方法：
- `transition_idle_to_recording(now) -> ControlEvent`
- `transition_recording_to_pending(now) -> ControlEvent`
- `transition_pending_to_idle_keep() -> ControlEvent`
- `transition_pending_to_idle_discard() -> ControlEvent`

### 3.4 `controller/src/collect.rs` — 背压处理

仅当 `Trigger` + 当前状态为 `Idle` + `start_blocked=true` 时丢弃命令。
`Abort` 始终放行（释放背压）。`EpisodeDiscard` 事件清除 `start_blocked`。

---

## 4. 协议层变更

### 4.1 `control-server/src/protocol.rs`

WebSocket 命令解码：

```rust
fn decode_episode_command(action: &str) -> Option<EpisodeCommand> {
    match action {
        "episode_trigger" => Some(EpisodeCommand::Trigger),
        "episode_abort" => Some(EpisodeCommand::Abort),
        _ => None,
    }
}
```

### 4.2 `web-gateway/src/main.rs`

BrowserEpisodeKeyBindings 结构体：

```rust
struct BrowserEpisodeKeyBindings {
    trigger_key: String,
    abort_key: String,
}
```

---

## 5. UI 层变更

### 5.1 TypeScript 类型（terminal + web 共用模式）

```typescript
type CommandAction = "get_stream_info" | "set_preview_size"
  | "episode_trigger" | "episode_abort" | /* setup commands... */;

type EpisodeKeyBindings = {
  triggerKey: string;
  abortKey: string;
};
```

### 5.2 按键绑定解析

Terminal UI CLI 参数：`--trigger-key`, `--abort-key`
环境变量：`ROLLIO_UI_TRIGGER_KEY`, `ROLLIO_UI_ABORT_KEY`
默认值：trigger=`s`, abort=`x`

### 5.3 `actionForInput` 逻辑

```typescript
function actionForInput(key, episodeKeyBindings): UiInputAction | null {
  if (key === "d") return "cycle_debug";
  if (key === "r") return "cycle_renderer";
  if (key === episodeKeyBindings.triggerKey) return "episode_trigger";
  if (key === episodeKeyBindings.abortKey) return "episode_abort";
  return null;
}
```

### 5.4 Setup UI

Setup dispatch 命令从 4 个缩减为 2 个：
- `setup_set_ui_trigger_key`
- `setup_set_ui_abort_key`

---

## 6. Clapper 子项目（新增）

### 6.1 项目结构

```
clapper/
├── Cargo.toml          # 独立 workspace，不纳入 rollio 父 workspace
├── build.rs            # bindgen + cmake 构建 C++ FFI
├── config.example.toml
├── cpp/
│   ├── CMakeLists.txt
│   ├── include/cora_bridge.h
│   └── src/
│       ├── bridge.cpp
│       ├── subscriber.cpp
│       └── subscriber.h
└── src/
    ├── main.rs
    ├── config.rs       # TOML 配置解析
    ├── cora.rs         # Safe Rust wrapper over C++ FFI
    ├── cora_env.rs     # DDS domain ID 解析
    ├── ffi.rs          # bindgen 生成的 FFI 常量/类型
    ├── run.rs          # 运行时主循环
    ├── state.rs        # 双击检测状态机 + EdgeDetector
    └── wire.rs         # iceoryx2 service name 常量
```

### 6.2 配置 (`config.example.toml`)

```toml
# cora_domain_id = 0          # 默认从/opt/robot_app/configs/framework_config.json的dds.domain_id读取，fallback到环境变量 ROS_DOMAIN_ID,最后fallback到0
# cora_participant_name = "rollio_clapper"
# cora_use_shared_memory = true
# cora_use_udp = true
# cora_callback_threads = 2
# cora_qos = "reliable"       # "reliable" | "best_effort"

topics = [
    "/robot/button/left_gripper",
    "/robot/button/right_gripper",
]

double_click_window_ms = 2000
```

### 6.3 `state.rs` — ClapperState（双击检测）

```rust
pub struct ClapperState {
    /// 每个 topic 上一次 release 的时间戳（Armed 状态）
    last_release: HashMap<u32, Instant>,
    double_click_window: Duration,
}

impl ClapperState {
    pub fn new(double_click_window: Duration) -> Self;

    /// 在 falling edge 时调用。返回值：
    /// - Some(Abort) — 双击确认，立即发送
    /// - None — 进入 Armed，需要外部定时器在窗口到期后调用 `tick()`
    pub fn on_release(&mut self, topic_id: u32, now: Instant) -> Option<EpisodeCommand>;

    /// 定时器到期时调用。若 topic 仍处于 Armed 且已超时，返回 Trigger。
    pub fn tick(&mut self, topic_id: u32, now: Instant) -> Option<EpisodeCommand>;
}
```

### 6.4 `run.rs` — 主循环

```
loop {
    match recv_timeout(200ms) {
        ButtonRelease(topic_id, now) => {
            if let Some(cmd) = state.on_release(topic_id, now) {
                // 双击 → 立即发 Abort
                publish(cmd);
                cancel_timer(topic_id);
            } else {
                // 单击待定 → 启动/重置定时器
                schedule_timer(topic_id, double_click_window_ms);
            }
        }
        TimerExpired(topic_id) => {
            if let Some(cmd) = state.tick(topic_id, now) {
                publish(cmd);  // Trigger
            }
        }
        Signal(SIGINT|SIGTERM) => break;
    }
}
```

### 6.5 依赖

```toml
[dependencies]
rollio-types = { path = "../rollio-types" }
iceoryx2 = { path = "../third_party/iceoryx2/iceoryx2" }
clap = { version = "4", features = ["derive"] }
serde = { version = "1", features = ["derive"] }
toml = { version = "0.8", features = ["parse"] }
crossbeam-channel = "0.5"
parking_lot = "0.12"
thiserror = "1"
anyhow = "1"
tracing = "0.1"
tracing-subscriber = { version = "0.3", features = ["env-filter"] }
signal-hook = "0.3"

[build-dependencies]
bindgen = "0.69"
cmake = "0.1"
```

### 6.6 C++ FFI 接口 (`cora_bridge.h`)

```c
cora_bridge_ctx_t* cora_bridge_create(const cora_bridge_config_t* cfg);
int cora_bridge_start(cora_bridge_ctx_t* ctx);
int cora_bridge_stop(cora_bridge_ctx_t* ctx);
void cora_bridge_destroy(cora_bridge_ctx_t* ctx);
int cora_bridge_subscribe_bool(
    cora_bridge_ctx_t* ctx,
    const char* dds_topic,
    int qos,  // 0=best_effort, 1=reliable
    void (*callback)(uint32_t sub_id, uint64_t ts_us, uint8_t value, void* user),
    void* user_data
);
```

---

## 7. Controller 集成 (`controller/src/runtime_plan.rs`)

### 7.1 Clapper 进程生成

- 函数 `build_clapper_spec()` — opt-in，仅当配置文件存在时生成
- 默认配置路径：`/etc/rollio/clapper.toml`
- 环境变量覆盖：`ROLLIO_CLAPPER_CONFIG`
- 传递 `ROLLIO_DDS_DOMAIN_ID` 环境变量给子进程
- 构建开关：`ROLLIO_BUILD_CLAPPER`（跟随 `ROLLIO_BUILD_CORACAM`）

---

## 8. 构建与打包

### 8.1 Makefile

- `clapper-build` target：独立 workspace 构建 (`cargo build --release --manifest-path clapper/Cargo.toml`)
- `rust-build` 依赖 `clapper-build`
- 开关 `ROLLIO_BUILD_CLAPPER`，默认跟随 `ROLLIO_BUILD_CORACAM`

### 8.2 build.sh

- `stage_clapper()` 函数：
  - 安装 `rollio-clapper` 到 `/usr/libexec/rollio/rollio-clapper`
  - 生成 wrapper script `/usr/bin/rollio-clapper`（设置 LD_LIBRARY_PATH 优先 Cora SDK）
  - 安装 `config.example.toml` 到 `/etc/rollio/clapper.example.toml`
- `assert_built()` 检查 clapper 二进制存在
- `build_core()` 调用 `stage_clapper()`

---

## 9. 配置文件变更

所有 TOML 配置文件移除旧的 4 键配置段：

```diff
-start_key = "s"
-stop_key = "e"
-keep_key = "k"
-discard_key = "x"
+trigger_key = "s"
+abort_key = "x"
```

影响文件：`config.toml`, `config.bak.toml`, `config/config.example.toml`,
`config/mcap-flatbuffer-smoke.toml`, `config/pseudo-h264-yuyv-smoke.toml`,
`config/pseudo-x5-yuyv-smoke.toml`, `config/umi-collect.toml`

---

## 10. 测试要点

### Controller FSM
- Trigger 在 Idle/Recording/Pending 各状态正确推进
- Abort 在 Recording 产生两个事件（stop+discard）
- Abort 在 Idle 产生空 vec
- 背压仅阻塞 Idle 状态下的 Trigger

### Clapper 双击检测
- 单击：release 后等待窗口到期 → Trigger
- 双击：两次 release 间隔 < 2s → Abort
- 边界：间隔恰好 = 2s → Trigger（窗口为严格小于）
- 多 topic 独立追踪
- release 无匹配 press → 无事件
- EdgeDetector 过滤重复样本

### UI
- trigger_key/abort_key 正确映射到 WebSocket 命令
- CLI 参数和环境变量覆盖生效
- Setup UI 只展示两个按键配置项
