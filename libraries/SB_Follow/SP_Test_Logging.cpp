#include <AP_Logger/AP_Logger_config.h>

#if HAL_LOGGING_ENABLED
#include "SB_Follow.h"

#include <AP_Logger/AP_Logger.h>

#if !DEBUG_SIM_GPS 
//
void SB_Follow::Log_Write_control(uint64_t time_u,float exp_pos,float pos_error,float exp_spd,float spd_error,float accel,uint8_t throttle)
{
    log_sb_control pkt = {
        LOG_PACKET_HEADER_INIT(LOG_SB_CONTROL_MSG),
        time_us         :   time_u,
        exp_pos         :   exp_pos,
        pos_error       :   pos_error,
        exp_spd         :   exp_spd,
        spd_error       :   spd_error,
        accel           :   accel,
        throttle        :   throttle,
    };
    AP::logger().WriteBlock(&pkt, sizeof(pkt));
}
void SB_Follow::Wrire_SB()
{
    const uint64_t time_us = AP_HAL::micros64();
    Log_Write_control(time_us,1,2,3,4,5,6);
}

#endif
#endif