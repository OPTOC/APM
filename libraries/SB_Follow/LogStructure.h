#pragma once

#include "SB_Follow.h"

#if !DEBUG_SIM_GPS || 1

#define LOG_SB_MSG  LOG_SB_CONTROL_MSG, LOG_SB_TARGET_DATA, LOG_SB_PID_DATA, LOG_SB_EKF_DATA,
#include <AP_Logger/LogStructure.h>


struct PACKED log_sb_control { //新增记录log
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint16_t time_cycle;            //运行周期
    float exp_pos;                  //期望位置
    float pos_error;                //目标位置误差
    float exp_spd;                  //期望速度
    float spd_error;                //速度误差
    float speed_out;                //输出速度
    int32_t trun_angle_roll;        //转向角补偿
    float accel;                    //加速度数据
    uint8_t throttle;                //油门输出
};
struct PACKED log_sb_target_data { //新增记录log
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint16_t radar_time_cycle;              //雷达数据接收间隔
    uint16_t radar_to_fly_time_cycle;       //飞控接收雷达数据的时间间隔
    uint32_t radar_lost_pack;                     //无线通讯丢包数雷达
    int32_t target_lat;                     //目标位置信息
    int32_t target_lng;
    int32_t target_alt;
    int32_t target_lat_form;                //C3传输过来的队形位置
    int32_t target_lng_form;
    float   target_speed;                   //目标速度
    int16_t target_compass_yaw;             //目标罗盘角度  0 ~ 360
    int16_t target_gps_yaw;                 //目标GPS角度   0 ~ 360
    int16_t target_bearing_yaw;             //目标方位角度
    float Distance_from_target;             //与目标间的距离
    uint16_t error_num_type;                //错误码 
};
struct PACKED log_sb_pid_data { //新增记录log
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float speed_p;
    float speed_i;
    float speed_d;
    float pos_p;
    float pos_i;
    float pos_d;
};
struct PACKED log_sb_ekf_data { //新增记录log
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float pitch;
    float roll;
    float yaw;
};

#define LOG_STRUCTURE_SB_FOLLOW                                         \
    { LOG_SB_CONTROL_MSG, sizeof(log_sb_control), \
    "SBC",   "QHfffffifB", "TimeUS,Tcle,EPos,PErr,ESpd,SErr,SOut,Tr,Accel,ThO", "s-mmnn--o-", "F---------", true }, /*记录油门控制数据*/  \
    { LOG_SB_TARGET_DATA, sizeof(log_sb_target_data), \
    "SBT",   "QHHIiiiiifhhfH", "TimeUS,Rtc,Rftc,RLos,Tlat,Tlng,Talt,Flat,Flng,TSp,TCY,TGY,Tfd,er", "s-------------", "F-------------", false },  /*记录雷达获取目标数据*/ \
    { LOG_SB_PID_DATA, sizeof(log_sb_pid_data), \
    "SBP",   "Qffffff", "TimeUS,SP,SI,SD,PP,PI,PD", "s------", "F------", true },   \
    { LOG_SB_EKF_DATA, sizeof(log_sb_ekf_data), \
    "SBKF",   "Qfff", "TimeUS,pitch,roll,yaw", "s---", "F---", true },  
#else

#define LOG_SB_MSG
#include <AP_Logger/LogStructure.h>
#define LOG_STRUCTURE_SB_FOLLOW
#endif