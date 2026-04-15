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

#include <AP_HAL/AP_HAL.h>
#include <AP_AHRS/AP_AHRS.h>
#include "AP_Radar_MSP.h"
#include <AP_Common/Location.h>

#if HAL_MSP_RADAR_ENABLED

extern const AP_HAL::HAL& hal;

using namespace MSP;

// detect the device
AP_Radar_MSP *AP_Radar_MSP::detect(AP_Radar &_frontend)
{
    // we assume msp messages will be sent into this driver
    return new AP_Radar_MSP(_frontend);
}

// read latest values from sensor and fill in x,y and totals.
void AP_Radar_MSP::update(void)
{
    // return without updating state if no new data
    if (update_count == 0) {
        return;
    }

    struct AP_Radar::Radar_state state {};

    for (uint8_t i = 0; i < RADAR_MAX_PEERS; i++)
    {
        state.peers[i] = peers[i];
    }

    _update_frontend(state);

    // reset local buffers
    update_count = 0;
}

// handle radar msp messages
void AP_Radar_MSP::handle_msp(const MSP::msp_radar_pos_message_t &pkt)
{
    // record peer state
    uint8_t id = pkt.radar_no;
    peers[id].radar_no = pkt.radar_no;
    peers[id].state = pkt.state;
    peers[id].location = Location(pkt.lat, pkt.lon, pkt.alt, Location::AltFrame::ABSOLUTE);
    peers[id].location_form = Location(pkt.lat_form, pkt.lon_form, pkt.alt_form, Location::AltFrame::ABSOLUTE);
    peers[id].heading = pkt.heading;
    peers[id].speed = pkt.speed;
    peers[id].target_nav_roll_cd = pkt.target_nav_roll_cd;
    peers[id].lq = pkt.lq;
    peers[id].last_update = AP_HAL::millis();
    peers[id].sys_id = pkt.sys_id;    //系统ID
    peers[id].time_cycle = pkt.time_cycle; //雷达数据接收间隔
    peers[id].from_mode = pkt.form_mode; //队形模式
    peers[id].lost_pack = pkt.lost_pack; //无线通讯丢包数
    peers[id].target_distance_control_error = pkt.target_distance_control_error;//目标距离误差
    peers[id].target_gps_yaw = pkt.target_gps_yaw;//目标基于GPS的航向
    peers[id].curr_gps_yaw = pkt.curr_gps_yaw;//目标基于GPS的航向
    peers[id].target_sight_yaw = pkt.target_sight_yaw;//目标基于视线的航向
    peers[id].target_bearing_yaw = pkt.target_bearing_yaw;//目标前置角
    peers[id].target_clip_yaw = pkt.target_clip_yaw;//目标夹角
    peers[id].error_num_type = pkt.error_num_type;  //错误码


    peers[id].ELRS_data_update = AP_HAL::millis();  //错误码
    update_count++;
#ifdef SB_FOLLOW_ENABLED
    SB_Follow *sb_follow = AP::sb_follow();

    //FOLLOW 修改系统ID  和 相离高度差
    sb_follow->sb_alter_sysid(pkt.curr_id);
    static uint8_t amend = 0;
    if((pkt.sys_id == 1 && amend == 0)|| (pkt.gcs_target_id == 1)){
        amend = 1;
        sb_follow->sb_alter_diffalt(pkt.off_alt);
        int8_t interval = rint(pkt.interval * 0.707);
        sb_follow->temp_interval = pkt.interval;
        sb_follow->sb_alter_xyoff(interval,interval);
        sb_follow->sb_alter_from_mode(pkt.form_mode);
        sb_follow->sb_alter_home_distance_diff(pkt.home_distance_diff);
    }
    if (pkt.gcs_target_id == sb_follow->curr_sysid)
    {
        sb_follow->sb_alter_filt_factor(pkt.filt_factor);
        sb_follow->sb_alter_min_alt(pkt.min_alt);
    }
    
    // gcs().send_text(MAV_SEVERITY_INFO,"yaw %d %ld",sb_follow->target_gps_yaw,pkt.target_gps_yaw); 
#endif
#ifdef DEBUG_RADAR_DATA
#if DEBUG_SIM_GPS
    DBGF("radar: l:%d l:%d a:%d",pkt.lat,pkt.lon,pkt.alt);
#else
    DBGF("radar: l:%ld l:%ld a:%ld",pkt.lat,pkt.lon,pkt.alt);
#endif
    DBGF("h:%d s:%d id:%d ti:%d",pkt.heading,peers[id].speed,pkt.radar_no,pkt.gcs_target_id);
    DBGF("i:%d ci:%d of:%d fm:%d in:%d",pkt.sys_id,pkt.curr_id,pkt.off_alt,pkt.form_mode,pkt.interval);
#endif
}

#endif // HAL_MSP_RADAR_ENABLED
