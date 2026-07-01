# SB_Follow: MSP → MAVLink 收发改造

> 目标：把 SB_Follow 接入雷达对端 / 地面站数据的方式，从 `AP_MSP`（MSP 协议，串口帧）改为 **MAVLink 2**（UDP 或串口封装均可）。
> 涉及：消息定义、`AP_Radar` 数据通路、`SB_Follow` 业务调用、多线程同步。

---

## 1. 链路对照

### 1.1 旧链路（MSP）
```
ESP32 (对端) ──MSP radar_pos──► UART ──► AP_MSP 解析
                                          │
                                          ▼
                              AP_Radar_MSP::handle_msp
                                          │
                                  peers[id] (backend 本地缓存)
                                          │
                                          ▼
                          AP_Radar_MSP::update() (主循环 1Hz)
                                          │
                                  _update_frontend(state)
                                          │
                                          ▼
                          AP_Radar::_state.peers[]  ←  无锁
                                          │
                                          ▼
                          SB_Follow::target_status_data_update()
                                  → sb_alter_sysid/diffalt/xyoff/...
```

副作用：MSP 路径下 `AP_Radar_MSP::handle_msp` 在 **写完 peers 后立即**调 `sb_follow->sb_alter_*()` 改本机参数（`SYSID_THISMAV` / `CHASE_DISTX` / `CHASE_FMODE` / 等）。这是业务绑定在数据通路里的写法。

### 1.2 新链路（MAVLink 2）
```
ESP32 ──RADAR_PEER (MAVLink2)──► UART/SERIAL ──► GCS_MAVLINK::handle_radar_peer
                                                       │  (IO 任务线程)
                                                       │  sem: take
                                                       ▼
                                       AP_Radar::update_state(state)
                                                       │  sem: take / give
                                                       ▼
                                       AP_Radar::_state.peers[]
                                                       │  sem: take / give
                                                       ▼
                          SB_Follow::target_status_data_update()
                              (主循环 1Hz, 走 sem 读)
                              → sb_alter_*() 业务调用
```

出向（10Hz）：
```
主循环 1Hz/调度 ──► GCS_MAVLINK::send_elrs_data() (IO 任务线程, 10Hz)
                       │  sem: take (读 SB_Follow 状态 + AP::gps())
                       │  sem: give
                       ▼
              mavlink_msg_elrs_data_send → SERIAL
```

---

## 2. 消息定义

### 2.1 `MAVLINK_MSG_ID_RADAR_PEER`（id=228, ESP32 → 飞控）
替代原 `MSP radar_pos`。xml 路径：`modules/mavlink/message_definitions/v1.0/ardupilotmega.xml`（id=228 段）。

**业务字段映射**（从原 `msp_radar_pos_message_t` 拆出，单位/类型保持一致）：

| 字段 | 类型 | 单位 | 落地 |
|---|---|---|---|
| `radar_no` | uint8 | — | `peers[id].radar_no` |
| `state` | uint8 | — | `peers[id].state` |
| `lat` / `lon` / `alt` | int32×3 | degE7 / cm | `peers[id].location` (ABSOLUTE) |
| `lat_form` / `lon_form` / `alt_form` | int32×3 | degE7 / cm | `peers[id].location_form` (ABSOLUTE) |
| `heading` | uint16 | deg | `peers[id].heading` |
| `speed` | uint16 | cm/s | `peers[id].speed` |
| `target_nav_roll_cd` | int16 | cdeg | `peers[id].target_nav_roll_cd` |
| `lq` | uint8 | — | `peers[id].lq` |
| `sys_id` | uint8 | — | `peers[id].sys_id` |
| `time_cycle` | uint16 | ms | `peers[id].time_cycle` |
| `lost_pack` | uint32 | — | `peers[id].lost_pack` |
| `from_mode` | uint8 | — | `peers[id].from_mode` |
| `target_distance_control_error` | float | m | `peers[id].target_distance_control_error` |
| `target_gps_yaw` / `curr_gps_yaw` / `target_sight_yaw` / `target_bearing_yaw` / `target_clip_yaw` | int32 | cdeg | `peers[id].*` |
| `error_num_type` | uint8 | — | `peers[id].error_num_type` |
| `last_update` | uint32 | ms | `peers[id].last_update` |
| `ELRS_data_update` | uint32 | ms | `peers[id].ELRS_data_update` |
| `curr_id` | uint8 | — | 触发 `sb_alter_sysid`（改 `SYSID_THISMAV`）|
| `gcs_target_id` | uint8 | — | 决定本机是否响应 `filt_factor/min_alt` |
| `off_alt` | int8 | m | 触发 `sb_alter_diffalt`（改 `CHASE_DISTZ`）|
| `interval` | int8 | cm | 派生 x/y 队形距离：`rint(interval * 0.707)` → `sb_alter_xyoff` |
| `filt_factor` | uint8 | — | 触发 `sb_alter_filt_factor`（改 `CHASE_DISTRATE`）|
| `min_alt` | uint8 | m | 触发 `sb_alter_min_alt`（改 `CHASE_ALTMIN`）|
| `home_distance_diff` | int16 | m | 触发 `sb_alter_home_distance_diff`（改 `CHASE_RNGMAX`）|

⚠ `interval` 字段语义与 MSP 时代不同：MSP 是"周期 ms"，此处复用为"队形 x 偏移 cm"。需与 ESP32 端约定一致。

### 2.2 `MAVLINK_MSG_ID_ELRS_DATA`（id=227, 飞控 → 对端/地面站, 10Hz）
替代 `MSP_ELRS_DATA + MSP_RAW_GPS` 合并包。
发送：`GCS_MAVLINK::send_elrs_data()` 10Hz 周期由 `set_mavlink_message_id_interval(MAVLINK_MSG_ID_ELRS_DATA, 100)` 锁定。

---

## 3. 多线程同步方案

### 3.1 线程模型
- **IO 任务线程**（高优先级）：处理 MAVLink 消息、调用 `handle_radar_peer`；10Hz 周期调 `send_elrs_data`。
- **主循环线程**：1Hz 调 `SB_Follow::target_status_data_update`；1Hz 调 `AP_Radar::update`。
- **调度线程**（scheduler）：可能在不同任务上下文触发 `target_status_data_update`。

### 3.2 共享对象
- `AP_Radar::_state`（含 `peers[RADAR_MAX_PEERS]`，`radar_peer_t` 不是原子类型）：**写** = `GCS_MAVLINK::handle_radar_peer`（IO 线程），**读** = `SB_Follow::target_status_data_update`（主循环）。
- `SB_Follow` 成员（`target_loc` / `target_speed` / 等）：**写** = `target_status_data_update`（主循环），**读** = `GCS_MAVLINK::send_elrs_data`（IO 任务）。
- `AP::gps()`：现有代码已用 `WITH_SEMAPHORE(gps.get_semaphore())` 保护，沿用。

### 3.3 同步原语
复用 `Radar_backend::_sem`（`HAL_Semaphore`，已存在但当前未在 `AP_Radar` 自身使用）提升为 `AP_Radar` 自身的成员（`AP_Radar::_state_sem`）。

所有读/写 `AP_Radar::_state` 的入口必须加锁：
- 写：`AP_Radar::update_state`（内部 `WITH_SEMAPHORE(_state_sem)`，整体替换 `Radar_state`，避免 read-modify-write 撕裂）。
- 读：新增 `AP_Radar::get_peer_locked(uint8_t id, radar_peer_t &out)`（在 `handle_radar_peer` 和 `target_status_data_update` 处用，避免 `get_peer` 返回值拷贝与并发写之间撕裂）。

`SB_Follow` 自身的成员锁：参照 ArduPilot 风格，给 `SB_Follow` 加一个 `HAL_Semaphore _state_sem`，保护 `target_*` / `formation_mode` / `elrs_target_dist_error` 等被 `send_elrs_data` 读取的字段。

### 3.4 避免的 race
1. **Location 撕裂写**：`radar_peer_t::location` 是 `{lat, lon, alt}` 三 int32，写一半时消费者读到混合新旧值的 location。**整体结构体替换**（`update_state(state)` 整体赋值）配合 sem 可消除。
2. **A-B-A**：原 `handle_radar_peer` 写 `for (i) state.peers[i] = ap_radar->get_peer(i); state.peers[id]=...; ap_radar->update_state(state);` 存在"读后写前被另一线程覆盖"的丢更新。**改造为 `get_peer_locked` 单点更新**，不做 read-modify-write 循环。
3. **业务调用与状态读取交错**：`sb_alter_*` 改 AP_Param（内部带 sem），但若与 `send_elrs_data` 读 SB_Follow 字段并发，需用 `SB_Follow::_state_sem` 串行化。
4. **多 peer 整体更新**：若一次到多个 peer（`RADAR_PEER` 批量），整体在一次 sem 内写入。

---

## 4. 实施步骤

### 4.1 协议层（已完成）
- [x] `ardupilotmega.xml` 新增 `ELRS_DATA` (id=227) / `RADAR_PEER` (id=228)，含全部业务字段。
- [x] 重新生成 mavlink C 头（`modules/mavlink/include/mavlink/v2.0/ardupilotmega/` 或 `build/.../include/mavlink/v2.0/ardupilotmega/`）。

### 4.2 AP_Radar 同步改造
- [ ] `AP_Radar.h` 新增 `HAL_Semaphore _state_sem;` 成员。
- [ ] `AP_Radar::update_state(const Radar_state &state)`：`WITH_SEMAPHORE(_state_sem); _state = state; _last_update_ms = AP_HAL::millis();`。
- [ ] `AP_Radar::get_peer(uint8_t id)` 改为内部加锁的 `get_peer_locked(uint8_t id, radar_peer_t &out)` 返回 bool；`get_peer` 旧签名保留为加锁拷贝版本（不引入破坏性变更）。
- [ ] 删除 `AP_Radar::Radar_backend::_sem` 旧引用，统一用 `AP_Radar::_state_sem`。

### 4.3 GCS_MAVLINK 接收（handle_radar_peer）
- [ ] 解码后整体构造 `Radar_state state{}`，单次写 `ap_radar->update_state(state)`，**不读旧 state**（消除 A-B-A）。
- [ ] 在 `update_state` 之后（同线程内）触发 `SB_Follow` 业务调用 `sb_alter_*()`，触发条件与原 MSP 实现一致：
  - `sb_alter_sysid(pkt.curr_id)` —— 始终。
  - `sb_alter_diffalt / xyoff / from_mode / home_distance_diff` —— `pkt.sys_id == 1 || pkt.gcs_target_id == 1`。
  - `sb_alter_filt_factor / min_alt` —— `pkt.gcs_target_id == sb_follow->curr_sysid`。
- [ ] 业务调用本身带 `WITH_SEMAPHORE(sb_follow->_state_sem)`（`SB_Follow` 端加锁），保护对 SB_Follow 内部状态与 AP_Param 的修改。

### 4.4 GCS_MAVLINK 发送（send_elrs_data）
- [ ] 读 `SB_Follow` 字段处加 `WITH_SEMAPHORE(sb_follow->_state_sem)`。
- [ ] 读 `AP::gps()` 沿用 `gps.get_semaphore()`。

### 4.5 SB_Follow 同步改造
- [ ] `SB_Follow.h` 新增 `HAL_Semaphore _state_sem;` 成员。
- [ ] `target_status_data_update` 中所有 `target_*` / `formation_mode` 写操作加锁。
- [ ] 读 `ap_radar->get_peer(id)` 改为 `ap_radar->get_peer_locked(id, tmp)`，避免拷贝期间写。

### 4.6 AP_MSP / AP_Radar_MSP 处置
- [ ] 保留 `AP_MSP` 库（不删，便于其他模块）。
- [ ] `AP_Radar_MSP` 暂时保留（兜底），后续 MAVLink 链路稳定后删除 `AP_Radar_MSP.cpp/h` 与 `HAL_MSP_RADAR_ENABLED` 宏。
- [ ] `SB_Follow` 移除对 `AP_MSP::msp_radar_pos_message_t` 的引用。

---

## 5. 数据通路（同步保护完整版）

```
[IO 任务线程]                              [主循环线程]
─────────────────                          ─────────────────
GCS_MAVLINK::handle_radar_peer             SB_Follow::target_status_data_update
  │                                          │
  │  decode pkt                              │  WITH_SEMAPHORE(_state_sem)
  │                                          │  ap_radar->get_peer_locked(id, tmp)
  │  build state (整体)                      │      │ WITH_SEMAPHORE(AP_Radar::_state_sem)
  │  ap_radar->update_state(state)           │      │   拷贝 radar_peer_t
  │      │ WITH_SEMAPHORE(_state_sem)        │      │
  │      │   _state = state                  │  target_loc = tmp.location  ...
  │  sb_alter_*(...)                         │  sb_alter_* (条件触发)
  │      │ WITH_SEMAPHORE(SB_Follow::_state_sem)
  │      │   改 AP_Param
```

```
[IO 任务线程] (10Hz 周期)
─────────────────
GCS_MAVLINK::send_elrs_data
  │  WITH_SEMAPHORE(SB_Follow::_state_sem)   ← 读 SB_Follow 内部状态
  │  WITH_SEMAPHORE(gps.get_semaphore())     ← 读 AP::gps()
  │  mavlink_msg_elrs_data_send(...)
```

---

## 6. 验证清单

- [ ] `AP_Radar::_state_sem` 编译通过
- [ ] `get_peer_locked` 单元测试：双线程同时读写无撕裂（人工 code review 即可）
- [ ] SITL：注入 `RADAR_PEER` (sys_id=1) → `CHASE_FMODE/CHASE_DISTX/CHASE_DISTY/CHASE_DISTZ/CHASE_RNGMAX` 立即更新
- [ ] SITL：注入 `RADAR_PEER` (gcs_target_id == 本机) → `CHASE_DISTRATE/CHASE_ALTMIN` 立即更新
- [ ] SITL：日志 `MSG_ELRS_DATA` 周期 ~100ms
- [ ] 链路断开 3s 后 `peers[id].location` 不再被消费（`RADAR_PEER_FRESH_TIME_MS=3000` 健康判定仍生效）
- [ ] 长跑 10 分钟无数据撕裂（`Location` 不出现 lat/lon 跨字段不一致）

---

## 7. 风险与权衡

- **保留 MSP 兜底**：增加 ~150 行死代码体积。权衡：MAVLink 链路出问题有退路。**建议**：先保留，灰度稳定后删。
- **`interval` 字段语义复用**：MSP 时代是 ms，现 xml 是 cm。**建议**：在 ESP32 端把 `interval` 重命名为 `formation_x_off_cm`，避免后人误读。
- **业务调用与 SB_Follow 状态解耦**：目前 `sb_alter_*` 改 AP_Param，不直接改 SB_Follow 内部 target_loc 等。但 `send_elrs_data` 读 SB_Follow 内部状态时仍需加锁（与 `target_status_data_update` 写 target_loc 互斥）。已通过 `SB_Follow::_state_sem` 解决。
- **AP_Param 自身的锁**：`AP_Param::set_and_save_by_name` 内部带 sem，跨线程安全。`sb_alter_*` 不需要额外锁 AP_Param，只需锁 SB_Follow 内部状态。
