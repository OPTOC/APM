#pragma once

#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_FixedWing.h>
#include <AP_Math/AP_Math.h>
#include <stdlib.h>
#include <AP_Notify/AP_Notify.h>
#include <AC_PID/AC_PI.h>
#include <AP_Scheduler/AP_Scheduler.h>

//是否开启该类
#define SB_FOLLOW_ENABLED 1

#if SB_FOLLOW_ENABLED

#define DEBUG_SIM_GPS 1 //仿真辅助功能

#endif
//仿真接收数据包
typedef struct sim_start_data_t
{
    Location target_loc;
    float target_speed;
    int16_t target_yaw;
}start_data;

class SB_Follow
{
private:

public:
    //参数

    //自身数据
    const int16_t &curr_sysid; //系统ID
    Location curr_loc;          //当前位置
    Location curr_home_loc;     //获取当前home位置
    //目标数据
    Location target_loc;            //目标位置
    float target_speed;             //目标速度
    int16_t target_compass_yaw;    //目标罗盘角度 0 ~ 360 
    int16_t target_gps_yaw;        //目标GPS角度 0 ~ 360

    uint8_t target_sysid;           //目标系统ID
    uint8_t formation_mode;         //阵型模式

    //结合数据
    int16_t target_bearing_yaw;    //与目标的夹角
    int16_t target_offset_distance = 50; //目标偏移距离
    int16_t offset_alt = -10;             //偏移高度
    /*********************仿真数据**************************/
    start_data start_data_sim;
    
    //定义静态变量，单例
    static SB_Follow *_singleton;
    /************************辅助变量****************************/
    //错误码
    uint16_t error_num_type = 0; //错误码
    enum Error_num
    {
        SB_FOLLOW_OK    = 0,  //无异常
        LOC_ERROR       = 11, //定位异常

        /****************集群部分****************/
        TARGET_LOC_ERROR = 21,      //目标定位获取错误
        CONTROL_ERROR = 22,         //控制错误
        FORMATION_ERROR = 23,       //队形错误
    };



public:
    SB_Follow(const int16_t &sysid_in);
    ~SB_Follow();

    //获取单例
    static SB_Follow    *get_singleton(void) { return _singleton; }
    //目标定位、惯性、标志等状态数据更新
    void target_status_data_update();

};

namespace AP {
    SB_Follow *sb_follow();
};


//DEBUG是否开启打印数据
#ifndef DEBUG
#define DEBUG 1
#endif

#define DBGF(...) do { if (DEBUG) { gcs().send_text(MAV_SEVERITY_INFO, ##__VA_ARGS__); } } while (0)

// #define DEBUG_TARGET_DATA  //查看接收到的数据是否正常
// #define DEBUG_GUIDED_DATA  //查看GUIDED控制数据

