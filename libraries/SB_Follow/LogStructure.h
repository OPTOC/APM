#pragma once

#include "SB_Follow.h"

#if !DEBUG_SIM_GPS

#define LOG_SB_MSG  LOG_SB_CONTROL_MSG,
#include <AP_Logger/LogStructure.h>


struct PACKED log_sb_control { //新增记录log
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float exp_pos;                  //期望位置
    float pos_error;                //目标位置误差
    float exp_spd;                  //期望速度
    float spd_error;                //速度误差
    float accel;                    //加速度数据
    uint8_t throttle;                //油门输出

};

#define LOG_STRUCTURE_SB_FOLLOW                                         \
    { LOG_SB_CONTROL_MSG, sizeof(log_sb_control), \
    "SBC",   "QfffffB", "TimeUS,EPos,PErr,ESpd,SErr,Accel,ThO", "smmnno-", "F------", false }, /*新增写入log*/
    
#else

#define LOG_SB_MSG
#include <AP_Logger/LogStructure.h>
#define LOG_STRUCTURE_SB_FOLLOW
#endif