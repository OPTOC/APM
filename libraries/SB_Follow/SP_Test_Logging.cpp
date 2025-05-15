#include <AP_Logger/AP_Logger_config.h>

#if HAL_LOGGING_ENABLED
#include "SB_Follow.h"

#include <AP_Logger/AP_Logger.h>

#if !DEBUG_SIM_GPS || 1
//
void SB_Follow::Log_Write_control(uint64_t time_u, uint16_t dt, float exp_pos,float pos_error,float exp_spd,float spd_error,float accel,uint8_t throttle)
{
    log_sb_control pkt = {
        LOG_PACKET_HEADER_INIT(LOG_SB_CONTROL_MSG),
        time_us         :   time_u,
        time_cycle      :   dt,
        exp_pos         :   exp_pos,
        pos_error       :   pos_error,
        exp_spd         :   exp_spd,
        spd_error       :   spd_error,
        accel           :   accel,
        throttle        :   throttle,
    };
    AP::logger().WriteBlock(&pkt, sizeof(pkt));
}
void SB_Follow::Log_Write_target_data(uint64_t time_u)
{
    log_sb_target_data pkt = {
        LOG_PACKET_HEADER_INIT(LOG_SB_TARGET_DATA),
        time_us                     :   time_u,
        radar_time_cycle            :   radar_time_cycle,
        radar_to_fly_time_cycle     :   radar_to_fly_time_cycle,
        radar_lost_pack             :   radar_lost_pack,
        target_lat                  :   target_loc.lat,
        target_lng                  :   target_loc.lng,
        target_alt                  :   target_loc.alt,
        target_speed                :   target_speed,
        target_compass_yaw          :   target_compass_yaw,
        target_gps_yaw              :   target_gps_yaw,
        target_bearing_yaw          :   target_bearing_yaw,
        Distance_from_target        :   Distance_from_target,
        error_num_type              :   error_num_type,
    };
    AP::logger().WriteBlock(&pkt, sizeof(pkt));
}
void SB_Follow::Wrire_SB()
{
    const uint64_t time_us = AP_HAL::micros64();
    Log_Write_control(time_us,1,2,3,4,5,6,7);
}

#endif
#endif