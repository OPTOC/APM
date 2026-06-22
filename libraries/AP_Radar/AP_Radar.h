/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef AP_RADAR_ENABLED
#define AP_RADAR_ENABLED 1
#endif

#ifndef HAL_MSP_RADAR_ENABLED
#define HAL_MSP_RADAR_ENABLED (AP_RADAR_ENABLED && (HAL_MSP_ENABLED && !HAL_MINIMIZE_FEATURES))
#endif

#if AP_RADAR_ENABLED

/*
 * AP_Radar.h - Radar Base Class for ArduPilot
 */

#include <AP_MSP/msp.h>
#include <AP_HAL/Semaphores.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <AP_Common/Location.h>
#include <SB_Follow/SB_Follow.h>

#define RADAR_MAX_PEERS 7
#define RADAR_PEER_FRESH_TIME_MS 3000


typedef struct radar_peer_t {
    uint8_t radar_no;
    uint8_t state;
    Location location;
    Location location_form;
    uint16_t heading;
    uint16_t speed;
    int16_t target_nav_roll_cd;
    uint8_t lq;
    uint32_t last_update;

    uint8_t sys_id; //FOLLOW 获取系统ID
    uint16_t time_cycle; //雷达数据接收间隔
    uint32_t lost_pack; //无线通讯丢包数

    int32_t target_gps_yaw;                 //目标基于GPS的航向
    int32_t curr_gps_yaw;                   //自身gps角度
    float target_distance_control_error;    //目标距离误差
    int32_t target_sight_yaw;               //目标基于视线的航向
    int32_t target_bearing_yaw;             //目标前置角
    int32_t target_clip_yaw;                //目标夹角
    // int16_t target_nav_roll_cd;//目标翻滚值
    uint8_t from_mode;
    uint8_t error_num_type;               //错误码


    //APM自定义
    uint32_t ELRS_data_update; //数据更新时间

    // 新增字段(对齐 ESP32 端 msp_radar_pos_t,RADAR_PEER msgid=228 补齐后)
    uint8_t curr_id;             // 自身雷达ID
    uint8_t gcs_target_id;       // 地面站请求的雷达ID
    int8_t off_alt;              // 高度差(m)
    int8_t interval;             // 队形水平间距(cm)
    uint8_t filt_factor;         // 阻尼系数
    uint8_t min_alt;             // 最低跟随高度(m)
    int16_t home_distance_diff;  // 离家距离限制(m)
} radar_peer_t;

class Radar_backend;

class AP_Radar
{
    friend class Radar_backend;

public:
    AP_Radar();

    CLASS_NO_COPY(AP_Radar);

    // get singleton instance
    static AP_Radar *get_singleton() {
        return _singleton;
    }

    enum class Type {
        NONE = 0,
        MSP = 1,
    };

    // init - initialise sensor
    void init(uint32_t log_bit);

    // enabled - returns true if radar is enabled
    bool enabled() const { return _type != Type::NONE; }

    // healthy - return true if the sensor is healthy
    bool healthy() const { return backend != nullptr && _flags.healthy; }

    // periodic update processing
    void update(void);

    // handle radar mavlink messages
    void handle_msg(const mavlink_message_t &msg);

    // handle radar msp messages
    void handle_msp(const MSP::msp_radar_pos_message_t &pkt);

    struct Radar_state {
        radar_peer_t peers[RADAR_MAX_PEERS];   // container for peer statuses
    };

    // return peer at index (加锁拷贝)
    radar_peer_t get_peer(uint8_t id);

    // 加锁拷贝 peer 到 out，id 越界返回 false（读侧避免拷贝期间被并发写撕裂）
    bool get_peer_locked(uint8_t id, radar_peer_t &out);

    // return true if peer has been updated recently with valid data
    bool get_peer_healthy(uint8_t id);

    // 获取系统ID
    uint8_t get_healthy_sysid(uint8_t current_id);

    // returns the next peer with healthy data
    uint8_t get_next_healthy_peer(uint8_t current_id);

    // method called by backend to update frontend state.
    // 同样允许外部（GCS_MAVLink::handle_radar_peer 等）直接更新内部 state。
    void update_state(const Radar_state &state);

    // 单点加锁更新单个 peer（消除 A-B-A 丢更新与 Location 撕裂，保留其余 peer）
    void update_peer(uint8_t id, const radar_peer_t &peer);

    // parameter var info table
    static const struct AP_Param::GroupInfo var_info[];

private:

    static AP_Radar *_singleton;

    Radar_backend *backend;

    struct AP_Radar_Flags {
        uint8_t healthy     : 1;    // true if sensor is healthy
    } _flags;

    // parameters
    AP_Enum<Type>  _type;           // user configurable sensor type

    // state filled in by backend
    struct Radar_state _state;

    // 保护 _state.peers[] 的读写（IO 线程写 / 主循环、OSD 读）
    HAL_Semaphore _state_sem;

    uint32_t _last_update_ms;        // millis() time of last update

    uint32_t _log_bit = -1;     // bitmask bit which indicates if we should log.  -1 means we always log

};

namespace AP {
    AP_Radar *radar();
}

#include "AP_Radar_Backend.h"

#endif // AP_RADAR_ENABLED
