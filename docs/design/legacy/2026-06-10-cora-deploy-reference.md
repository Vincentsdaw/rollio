# Cora 部署机实测参考（for cora-bridge redesign P2）

- 日期：2026-06-10
- 来源：实地 ssh `root@192.168.31.73`（LIVE robot，只读采集）
- 用途：给 `cora-bridge` 重构 P2（bridge 进程）提供真实 DDS 形态，避免盲写。配套 `design/2026-06-10-cora-bridge-redesign.md`。

> ⚠️ 192.168.31.73 是活机。本次仅只读（cat config / ros2 topic list / ps / ls）。memory `deploy-machine-cora` 另记过 172.25.214.213——本机用 .73。

---

## 1. 机器 & DDS 栈版本（决定 API 形态）

| 项 | 值 |
|----|----|
| arch / OS | aarch64 / Ubuntu 22.04.5 LTS，kernel 6.1.83 |
| DDS domain | **31**（`/opt/robot_app/configs/framework_config.json` → `dds.domain_id`） |
| participant | name=`cora`，`use_shared_memory=true`，`shm_segment_size=134217728`(128MB)，`use_udp=true` |
| cora SDK | `libcora_framework.so.1.2.2`（soname `.so.1`，/opt/cora/lib） |
| **Fast-DDS** | **libfastrtps.so.2.6.10**（DDS 层 API `fastdds/dds/...` 可用） |
| **Fast-CDR** | **libfastcdr.so.1.0.24** |
| ROS2 | humble，`rmw_fastrtps_cpp`，ros2 daemon 跑在 domain 31 |
| 其它消费方 | foxglove_sdk_bridge、cora.web_gateway（domain 31） |

bridge 可**直接建 Fast-DDS DomainParticipant**（链 libfastrtps 2.6.10），不必经 cora framework SDK——发现/中继都在标准 DDS 层。

---

## 2. 真实 topic → 类型（domain 31，`ros2 topic list -t` 实测）

### 一期要接的（sensor + button + metadata）

| ROS topic | DDS 类型 | 目标 driver | QoS（现部署） |
|-----------|---------|-------------|------|
| `/imu/data` | `sensor_msgs/msg/Imu` | imu-cora | — |
| `/robot/imu/head/data` | `sensor_msgs/msg/Imu` | imu-cora | reliable |
| `/robot/imu/left_wrist/data` | `sensor_msgs/msg/Imu` | imu-cora | reliable |
| `/robot/imu/right_wrist/data` | `sensor_msgs/msg/Imu` | imu-cora | reliable |
| `/robot/tactile/left_gripper/finger0/points` | **`sensor_msgs/msg/PointCloud2`** | tactile-cora | best_effort |
| `/robot/tactile/left_gripper/finger1/points` | `sensor_msgs/msg/PointCloud2` | tactile-cora | best_effort |
| `/robot/tactile/right_gripper/finger0/points` | `sensor_msgs/msg/PointCloud2` | tactile-cora | best_effort |
| `/robot/tactile/right_gripper/finger1/points` | `sensor_msgs/msg/PointCloud2` | tactile-cora | best_effort |
| `/robot/left_gripper/joint_state` | `sensor_msgs/msg/JointState` | gripper-cora | best_effort |
| `/robot/right_gripper/joint_state` | `sensor_msgs/msg/JointState` | gripper-cora | best_effort |
| `/robot/button/left_gripper` | `std_msgs/msg/Bool` | button-cora | reliable |
| `/robot/button/right_gripper` | `std_msgs/msg/Bool` | button-cora | reliable |
| `/robot/camera/**/camera_info`（6 路 + isp_camera_info） | `sensor_msgs/msg/CameraInfo` | metadata-cora | — |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | metadata-cora | — |

**修正设计假设：tactile 是标准 `sensor_msgs/PointCloud2`（非自定义类型）**，带 `pointcloud_field_map=["x","y","z","fx","fy","fz"]`、`tactile_point_count=25`、grid`[5,5]`。

### 一期不接（camera，重数据，后续）
- 图像：`/robot/camera/**/image`、`/robot/camera/**/isp_image` → `sensor_msgs/msg/Image`
- 编码视频：`/robot/camera/**/video_encoded` → `foxglove_msgs/msg/CompressedVideo`
- 编解码上下文：`/camera/**/codec_ctx/**` → `hb_mem_msgs/msg/hb_mem_buffer`

### 其它（不在 rollio 采集范围）
`/gnss/fix`(NavSatFix)、`/localization/pose`(PoseStamped)、`/recorder/*`(cora_msgs)、`/*/feedback`(cora_msgs/TaskFeedback)、`/robot/**/preview`(Image)、`/rosout`、`/parameter_events`。

---

## 3. 当前参与者爆炸（实测，重构动机）

`rollio collect`(pid 68220) 现 spawn 出的 cora DDS 参与者：

| 进程 | participant | 备注 |
|------|-------------|------|
| 3× `rollio-device-camera-cora` | cora-head / cora-lefthand / cora-righthand | 各 1 参与者 |
| 1× `rollio-device-imu-cora` | `rollio_imu_cora_group_0` | **3 imu channel 合 1 进程/1 参与者** |
| 1× `rollio-device-tactile-cora` | `rollio_tactile_cora_group_1` | **4 tactile channel 合 1** |
| 1× `rollio-device-gripper-cora` | `rollio_gripper_cora_group_2` | **2 gripper channel 合 1** |
| 1× `rollio-device-metadata-writer-cora` | `rollio_metadata_writer` | 订 6 camera_info + /tf_static |
| 1× `rollio-clapper` | `rollio_clapper` | topics=两个 button，`double_click_window_ms=500`，qos=reliable |

合计 **8 个 cora 参与者**（+ cora 框架自身 + ros2 daemon + foxglove + web_gateway）。bridge 重构后这 8 个 sensor/button/metadata 参与者归 **0**（camera 一期保留 3 个）。

---

## 4. ⚠️ 待与设计校准：sensor 进程粒度

**实测与设计 Q6 冲突。** 设计定 sensor「一进程一 topic」；但 dev/stars 现部署已用 `runtime_device_configs` **按 driver 分组**：imu 1 进程带 3 channel、tactile 1 进程 4 channel、gripper 1 进程 2 channel。

bridge 下两种都让参与者归 0（设备只订 iceoryx2 relay、不建参与者），但进程数差异大：
- 「一进程一 topic」→ imu 3 进程 + tactile 4 + gripper 2 = 9 个 sensor 进程
- 「保留分组」→ imu/tactile/gripper 各 1 = 3 个进程（与现状一致）

**建议：保留现有分组**（一进程多 channel，每 channel 一个 relay 订阅），与现部署一致、改动最小、与 metadata「一进程聚合多 topic」对称。需用户确认是否改 Q6。

---

## 5. P2 bridge 关键技术结论（RawCdrType 类型擦除中继）

**直接建 Fast-DDS 参与者**（libfastrtps 2.6.10，DDS 层 API `fastdds/dds/...`），不经 cora SDK。

### 发现
`DomainParticipantListener`（`fastdds/dds/domain/DomainParticipantListener.hpp`）的 `on_subscriber_discovery` / `on_publisher_discovery` 回调收集 `(topic, type_name, qos)`。类型名形如 `sensor_msgs::msg::dds_::Imu_`（用现有 `dds_leaf_type()` 取 `Imu`）。DDS wire topic 带 `rt/` 前缀（`rt/robot/imu/head/data`），ROS 名去前缀（现有 `dds_topic_to_ros`）。

### RawCdrType（Fast-DDS 2.6.10 `TopicDataType` 子类，实测虚函数签名）
```cpp
class RawCdrType : public eprosima::fastdds::dds::TopicDataType {
  // 只读中继：仅 deserialize 拷原始 CDR 字节
  bool deserialize(fastrtps::rtps::SerializedPayload_t* payload, void* data) override;
    // → memcpy payload->data[0..payload->length] 进 data(buffer)，连同 payload->length
  bool serialize(void* data, fastrtps::rtps::SerializedPayload_t* payload) override; // 不用，return false
  std::function<uint32_t()> getSerializedSizeProvider(void* data) override;          // 返回 lambda
  void* createData() override;     // new 原始 buffer
  void deleteData(void* data) override;
  bool getKey(...) override { return false; }
  // m_typeSize 设为最大预期；setName(发现到的类型名) 必须匹配远端 writer
};
```

### 关键约束
- **TypeSupport 名必须匹配远端 writer 的注册类型名**，否则 DDS 不匹配收不到。→ bridge 在 `relay_subscribe(topic)` 时，先从发现表查该 topic 的类型名，`setName(type_name)` 再建 `DataReader`。**发现必须先于中继。**
- **QoS 匹配**：reliable writer 可被 best_effort reader 收（降级），反之不行。bridge reader 用发现到的 reliability 或直接用 reliable（能收 reliable+best_effort 两类）。实测：imu/button=reliable，tactile/gripper=best_effort。
- **传输**：cora 参与者 SHM(128MB)+UDP。bridge 参与者须开同样传输（至少 UDP）才能跨进程匹配；SHM 段大小需兼容。
- bridge `on_data_available` 回调里把 `(topic, ts, 原始CDR字节)` publish 到 iceoryx2 `cora/relay/<topic>`（P1 已定命名/常量）。

### 风险（遗留 PoC 门，dev box 无法运行验证——x86 无 arm64 交叉链 + 活机）
- 直接 Fast-DDS 参与者能否与 cora `cora` 参与者发现/匹配（cora 是否有自定义发现/安全插件）。
- RawCdrType TypeSupport 名匹配是否足够（有无 XTypes 版本/兼容性检查）。
- SHM 传输跨参与者是否需额外配置。
→ 这些只能真机 e2e 验。P2 计划须把「真机 PoC：bridge 收到任一 topic 的原始 CDR 字节」作为独立验收门。

---

## 6b. P2b bridge 真机验收结果（2026-06-10，PASS）

真机改为 `root@192.168.31.101`（aarch64，**DDS domain_id=0**，cora libs `/opt/cora/lib/libcora_framework.so.1.2.2`）。交叉编译产物 `target/aarch64-unknown-linux-gnu/release/rollio-cora-bridge` scp 到 `/root`，跑：

```
LD_LIBRARY_PATH=/opt/cora/lib:/opt/robot_app/lib /root/rollio-cora-bridge selftest --domain-id 0
```

结果 **SELFTEST PASS**：
- SDK 参与者初始化（SHM 2MB + UDP，domain 0）—— 印证 §3.0 必须经 cora SDK 建。
- **全量发现 56 topic**，类型解析正确：`Imu`/`Bool`/`PointCloud2`/`JointState`/`CameraInfo`/`Image`/`CompressedVideo`/`hb_mem_buffer` 等，reliable 标志正确（imu/button/camera_info=reliable，tactile/gripper/image=best_effort）。
- relay `/robot/imu/head/data`：3s 收 **294 samples / 97608 bytes（avg 332 B/sample = 98Hz）**，与 P2a 一致。RawCdr 类型擦除中继 + 引用计数 reader 实活。

> 一期目标 topic 全部出现且类型对：imu×3、tactile×4(PointCloud2)、gripper×2(JointState)、button×2(Bool)、camera_info×多(CameraInfo)。本次快照未见 `/tf_static`（采集时未发布；metadata-cora 接 tf_static 时按发现快照判定有无数据即可）。

**P2b 完成。** 下一步 P3（sensor 改造：imu/tactile/gripper 订 relay 本地解码）。

---

## 6c. P3a imu-cora 真机验收结果（2026-06-11，PASS）

机器 `root@192.168.31.101`（domain 0）。**卸载同事装的 `rollio`+`rollio-cora` 1.0.0~ci.64**（停+disable `rollio-collect.service`，`dpkg -r rollio-cora rollio`），装本地交叉编译 deb `rollio{,-cora}_1.0.1-1_arm64.deb`。imu-cora 落 `/usr/bin/rollio-device-imu-cora`(wrapper 设 `LD_LIBRARY_PATH=/opt/robot_app/lib:/opt/cora/lib`)+`/usr/libexec/rollio/`。

bridge 用 `systemd-run --unit=corabridge --setenv=LD_LIBRARY_PATH=... /root/rollio-cora-bridge run --domain-id 0` 起（**注意：cora-bridge 没进任何 deb——见下打包缺口，gate 用散 binary**）。

结果 **PASS**：
- `imu-cora probe --json` → 3 条（head/left_wrist/right_wrist），`driver=imu-cora`、无 `cora_qos`。**list RPC 端到端通**（device client ↔ bridge server）。
- `imu-cora selftest --topic /robot/imu/head/data --secs 3` → **decoded=296 failed=0**（~98Hz），accel=[-9.56,1.8,-1.49]（模长~9.9=重力，静止），gyro≈0，ts_us=1781145520822268（2026 epoch µs）。**standalone `ImuPubSubType::deserialize` 解码正确**，relay→RelaySubscriber→decode 全链通。

> ⚠️ **打包缺口（待补，P6/部署）：** `build.sh` 只扫 sensors/robots 下的设备 crate 打包，`cora-bridge`（repo 根）被漏，未进 `rollio-cora` deb。P6 controller lazy-spawn 前必须把 bridge binary 纳入打包（加进 debian-cora install + build.sh device 列表或单列）。

**ssh 起后台进程坑：** `nohup`/`setsid ... &` 经非交互 ssh 起 bridge 一律 ssh rc=255 且进程不活（channel 关闭杀子进程）。**用 `systemd-run --unit=` 才稳**（脱离 session、journal 抓日志、`systemctl stop <unit>` 干净停）。

**P3a 完成。** 下一步 P3b=套 tactile(PointCloud2 变长)/gripper(JointState)。

---

## 6d. P3b tactile/gripper 真机验收结果（2026-06-11，PASS）

机器换回 `root@192.168.31.73`（**domain 31**，非 .101 的 domain 0；`ROS_DOMAIN_ID=31`，cora web_gateway 也跑 domain 31）。binary 散装在 `/root`：`rollio-cora-bridge`、`p3b-{imu,tactile,gripper}`。bridge 用 `systemd-run --unit=corabridge --setenv=LD_LIBRARY_PATH=/opt/cora/lib:/opt/robot_app/lib /root/rollio-cora-bridge run --domain-id 31` 起，设备 selftest 带同样 `LD_LIBRARY_PATH`。

bridge selftest 全量发现快照（domain 31）：imu×3(`Imu`,reliable)、gripper×2(`JointState`,best_effort)、tactile×4(`PointCloud2`,best_effort)、camera 一堆(Image/CameraInfo/CompressedVideo)、`/rosout`(Log)。imu relay 295样本@332B=98Hz。

结果 **三个全 PASS**（bridge 常驻，设备 relay_subscribe→standalone decode）：
- **tactile** `p3b-tactile selftest`（默认 `/robot/tactile/left_gripper/finger0/points`）→ **decoded=333 failed=0**；末样本 `width=25 height=1 points=25 point_step=36`，fields=`[x,y,z,fx,fy,fz,total_fx,total_fy,total_fz]`（**实际 9 字段**，point_step=36=9×4B；硬编码 25 点确认）。
- **gripper** `p3b-gripper selftest --topic /robot/left_gripper/joint_state` → **decoded=401 failed=0**；末样本 `names=["encoder_left"] positions=[100.516]`（velocities/efforts 空）。
- **imu** sanity → decoded=295 failed=0，accel 模长≈9.9=重力。

> ⚠️ tactile 实际 PointCloud2 含 **9 字段**（x,y,z,fx,fy,fz,total_fx,total_fy,total_fz），P3b 代码硬编码取前 6（x,y,z,fx,fy,fz）作 6 f32/点投影——前 6 字段顺序匹配，decode 层无误（failed=0）。**converter 投影正确性（按 field offset 取值）selftest 未覆盖，仅验 raw decode**；如需严格验投影，跑 run 看下游 samples。

**P3b 完成。** 下一步 P4（button-cora 删 clapper）/ P5（metadata-cora）/ P6（controller lazy-spawn+setup+补打包）。

---

## 6. button-cora 实参（P4 用）
clapper 现配置：`topics=["/robot/button/left_gripper","/robot/button/right_gripper"]`，`double_click_window_ms=500`（**非 1000**），`cora_qos="reliable"`，`cora_callback_threads=2`。button-cora 默认双击窗口应取 **500**。

---

## 6e. P4 button-cora 真机验收结果（2026-06-11，PASS）

机器 `root@192.168.31.73`（domain 31）。binary 交叉编译 `docker exec ybuild cargo build -p button-cora --release --target aarch64-unknown-linux-gnu`（**纯 Rust Bool decode，不链 cora SDK**），散装 scp 到 `/root/p4-button`。bridge 用 `systemd-run --unit=corabridge ... rollio-cora-bridge run --domain-id 31` 起。

button topic 实况：`/robot/button/{left,right}_gripper` 在 `ros2 topic list`，type=`std_msgs/msg/Bool`，**Publisher count=1 但 `ros2 topic hz` 空**（按键触发/latched，不周期发）。→ 用 `ros2 topic pub -r 50 /robot/button/left_gripper std_msgs/Bool '{data: …}'` 注入 synthetic Bool 验 relay+decode 路径。

结果 **PASS**（bridge 常驻 + `p4-button selftest`）：
- `data=true` → **decoded=111 failed=0**，`last sample: value=true`，SELFTEST PASS。
- `data=false` → **decoded=83 failed=0**，`last sample: value=false`，SELFTEST PASS。

→ 纯 Rust `decode_bool`（4B 封装头 + 1B data，取 offset 4）真机解码正确，relay→RelaySubscriber→decode 全链通；true/false 都对。FSM（双击/边沿）为纯逻辑已有单测覆盖，run 端到 EpisodeCommand 的发布在 selftest 中不涉（selftest 只验 decode），与设计一致。

**P4 完成。** controller 侧的 button setup/runtime 建模（DeviceType 无 Button、输出 EpisodeCommand 非 sample-channel）+ 删 ClapperConfig schema 留 P6。下一步 P5（metadata-cora）。

---

## 6f. P5 metadata-cora 真机验收结果（2026-06-11，PASS）

机器 `root@192.168.31.73`（domain 31）。`metadata-writer-cora`→`metadata-cora`：去自起 DDS 参与者（删 bridge.cpp/subscriber.*），改 standalone decode（`cora_decode_camera_info`/`cora_decode_tf_message` 复用生成 `CameraInfoPubSubType`/`TFMessagePubSubType::deserialize`，**链 cora SDK**，与 tactile/gripper 同 C++ shim 路线）。binary 交叉编译 `docker exec ybuild cargo build -p metadata-cora --release --target aarch64-unknown-linux-gnu`，scp `/root/p5-metadata`（带 `LD_LIBRARY_PATH=/opt/cora/lib:/opt/robot_app/lib`）。bridge `systemd-run --unit=corabridge ... run --domain-id 31`。

结果 **两条 decode 路径全 PASS**：
- **camera_info**（live）`selftest --camera-info /robot/camera/head/left/camera_info` → **decoded=4 failed=0**；末样本 `frame_id="camera_head_left" width=640 height=480 distortion_model="rational_polynomial" d_len=8`。CameraInfo 全字段 marshalling 正确。
- **tf_static**：`/tf_static` 在 list 但 transient-local latched（volatile relay reader 收不到已发的 latched 帧）→ 用 `ros2 topic pub -r 10 /tf_static tf2_msgs/TFMessage '{...1 transform...}'` synthetic 注入。`selftest --tf /tf_static` → **decoded=40 failed=0**，`transforms=1`（ts_us=0 因 synthetic 没设 header.stamp，run 端会 fallback frame.ts_us）。TFMessage（sequence<TransformStamped>）解码正确。

> selftest pass 条件已修为**每个请求 topic 都需 decoded>0 && failed==0**（code-review #2，防 tf 没起被静默吞）。SerializedPayload_t double-free detach、TF 字符串 trampoline 生命周期、pick_ts_us 负秒守护、k/r/p 固定数组 static_assert 均经 review 验证。

**P5 完成。** 聚合输出仍走 `RECORDING_METADATA_SERVICE`（latched history=1）下游不变；run 端 latched 发布在 selftest 中不涉（只验 decode）。controller 已去旧 singleton spawn（`build_metadata_writer_spec`）+ 改名 known 设备 + 清 build.sh/Makefile/debian-cora 引用。**setup-selected metadata-cora spawn（单例聚合 + warm-before-recording）+ setup UI 留 P6。** 下一步 P6（controller lazy-spawn bridge + 一进程一topic分组 + button/metadata setup 建模 + setup UI + 补 cora-bridge 打包 + 清 ClapperConfig schema/cora_qos 遗留）。

---

## 6h. P6 整机 e2e + 乱序/丢帧修复真机验收（2026-06-12，PASS，.73 domain 0）

机器 `root@192.168.31.73` 切到 **domain 0**（framework_config.json domain_id=0；旧 §6d 的 domain 31 已过时）。deb `rollio{,-cora}_1.0.1-1` 全量安装（含 cora-bridge + button-cora 打包，P6c）。controller 一进程一 topic config（imu×3/tactile×4/gripper×2 独立 device + metadata 单聚合）。

**e2e（P6a Task6）**：controller 自启 bridge（`{log_dir}/cora-bridge.log`）→ 全量发现 → collect spawn 一进程一topic relay 设备 + 单 metadata 聚合 → 3-trigger 录制（T1 start / T2 stop / **T3 confirm save**）→ MCAP 落盘。45s episode 15 通道全在。

**两个录制 bug 根因+修复（均真机验证）：**

1. **MCAP 乱序**（`fb-short.mcap`：chunk overlap max=14，14 处通道边界回跳 ~5.9s）：`stage_episode_mcap` 按通道分组写。修 = k-way 时间归并写（commit `eb5550a`）。验收：45s episode `overlaps: no`、写序回跳 0、`scripts/mcap-check.py` GATE PASS。

2. **传感器突发丢帧**（imu 满载下丢 ~70%，~300ms 洞；独立 relay 消费者看到同样的洞 → 丢在 bridge）：bridge relay reader 用默认 QoS = **history KEEP_LAST(1)**，满载下 listener 回调晚几个采样间隔即覆盖/拒收；reliable(imu) 叠加拒收→NACK/重传风暴最惨。空载 selftest 永远追得上所以从未暴露。修 = 显式 KEEP_LAST(64)（commit `bed100c`）。验收（45s 满载，零探针）：imu 94.6-95.7Hz（源 ~90-98 bursty）gap 108-129→1-6；gripper 100.4Hz / tactile 83.7Hz / camera 29.8fps 全 0 gap；assembler IntakeDropMonitor 全程 0。

**CPU（录制中，top 3s delta，8核）**：修复后 rollio 总 **155%**（修复前 191%）——bridge 70→48%、relay devices 38→16%。depth-1 的 reliable 拒收/重传风暴本身烧 CPU；加上 poll 2→5ms（commit `0acfe63`），**丢帧修复与 CPU 双赢**。assembler 仅 12%（早前"assembler 丢帧"假设被否——丢帧根因在 bridge reader）。robot_app（数据源）~200-220% 不归 rollio。perf 证实 bridge 大头在 libfastrtps（66%）+kernel（16%），Rust relay 路径为噪声——relay 微优化（topic intern/Vec pool）无意义；后续降 CPU 唯一大杠杆 = cora 全链 SHM-only 传输（cora 团队推进）。

**坑（运维）：** ① 测源速率时 ros2 hz 的 reliable reader 会扰动 imu writer，须停 rollio 后测；② ssh 远程 `pkill -f <pattern>` 会匹配自身 bash -c 命令行自杀——用 `pidof` 精确杀；③ `/dev/shm/rollio` staged episode 在 storage 搬运中 scp 会拿到截断文件，从 `output/` 拿最终件；④ rootfs 仅 3.9G，45s×6 相机 ≈ 250MB/episode，测试后及时清。
