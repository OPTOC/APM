#pragma once

//注释头部标识 FOLLOW

#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Common/AP_Common.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_FixedWing.h>
#include <AP_Math/AP_Math.h>
#include <stdlib.h>
#include <AP_Notify/AP_Notify.h>
// #include <AC_PID/AC_PI.h>
#include <PID/PID.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_Radar/AP_Radar.h>
#include <SRV_Channel/SRV_Channel.h>

#include "ekf.h"
//是否开启该类
#define SB_FOLLOW_ENABLED 1

#if SB_FOLLOW_ENABLED

#define DEBUG_SIM_GPS 0 //仿真辅助功能
#define CONTROL_THROTTLE 1 //是否开启油门控制的位置环与速度环
#endif


#include "LogStructure.h"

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
    static const struct AP_Param::GroupInfo var_info[];

    AP_Int8  _follow_id;                //跟机ID    
    const int16_t &curr_sysid;          //系统ID
    AP_Int8  _from_mode;                // 队形模式 参数
    AP_Int8  _alt_diff;                 //目标高度差
    AP_Int8  _off_x;                    //队形x水平差距
    AP_Int8  _off_y;                    //队形y水平差距
    AP_Int8  _min_alt;                  //跟机最低高度
    AP_Int8 _filt_factor;               //防止超调的滤波因子
    AP_Float  _par_pro_vel;             //快速归正参数
    AP_Int16 _home_distance_diff;             //离家范围限制

    //自身数据
    AP_AHRS &ahrs = AP::ahrs(); //AHRS
    AP_Airspeed *airspeed = AP::airspeed(); //获取空速
    const AP_FixedWing &aparm;  //获取飞控参数
    uint8_t fiy_mode;           //获取当前模式
    bool curr_armed;            //是否解锁
    int16_t rtl_alt;            //RTL高度 
    int16_t cruisingSpeed;      //巡航速度
    Location curr_loc;          //当前位置
    Location curr_home_loc;     //获取当前home位置
    int32_t curr_nav_roll_cd = 0;           //飞行器的期望横滚角
    int16_t curr_gps_yaw;       //飞行器的GPS偏航角
    //控制参数保存
    float distance_diff;     //与主机的间距
    int8_t temp_interval;   //间距缓存
    //地速控制
    PID speed_pid_control{6.1, 0.13, 0.005, 20};
    PID pos_pid_control{0.4, 0.01, 0.008, 10};
    //空速控制
    PID pos_pid_control_ais{3.1, 1.5, 0.03, 500};
    //转弯补偿控制
    PID pos_pid_control_turn{0.6, 0.000, 0.006, 0};
    //目标数据
    Location target_loc;                    //目标位置
    Location target_loc_original;           //原始目标位置
    Location target_loc_form;               //目标偏移位置
    float target_speed;                     //目标速度
    int16_t target_compass_yaw;             //目标罗盘角度 0 ~ 360 
    int16_t target_gps_yaw;                 //目标GPS角度 0 ~ 360
    int16_t target_compass_yaw_diff;        //目标罗盘角度差 -360 ~ 360
    int32_t target_nav_roll_cd = 0;         //目标飞行器的期望横滚角
    uint8_t target_sysid;                   //目标系统ID
    uint8_t formation_mode;                 //阵型模式

    //结合数据
    float Distance_from_target; //与目标的距离
    uint16_t radar_time_cycle = 0; //雷达数据接收间隔
    uint16_t radar_to_fly_time_cycle = 0; //飞控接收雷达数据的时间间隔
    uint32_t radar_lost_pack = 0; //无线通讯丢包数
    int8_t follow_mode = 0;     //从机手控模式是否开启
    int8_t from_mode_old;       //上一次的队形模式
    int8_t target_follow_type;  //目标跟随机型
    int16_t target_bearing_yaw;    //与目标的夹角   0 ~ 360
    uint16_t target_turn_yaw;        //目标机偏离方向 0 ~ 36000
    int16_t target_offset_distance = 50; //目标偏移距离
    int16_t target_distance_control = 40; //目标距离
    int32_t trun_angle_roll; //转弯补偿
    float error_handling_coefficient;   //错误处理控制系数
    float target_x_distance,target_y_distance; //从机队形距离
    float between_distance; //与主机距离
    float pitch_input, roll_input,throttle_input, yaw_input; //遥控器输入

    float wander_radius;                              //GUIDED模式下，超过点的+该距离 进入游荡模式

    float elrs_target_dist_error;   //新增数据，目标距离误差
    //数据处理
    /*********************仿真数据**************************/
    start_data start_data_sim;
    
    // 保护被 GCS_MAVLINK::send_elrs_data / handle_radar_peer(IO 线程) 读写、
    // 与 target_status_data_update(主循环) 写入互斥的内部状态
    HAL_Semaphore _state_sem;

    //定义静态变量，单例
    static SB_Follow *_singleton;
    /************************辅助变量****************************/
    //错误码
    uint16_t error_num_type = 0; //错误码
    enum Error_num
    {
        SB_FOLLOW_OK    = 0,  //无异常
        CURR_IS_HOST    = 1,  //是主机
        
        CURR_POS_ERROR       = 31,                  //定位异常
        LEADER_POS_ERROR = 32,                      //目标定位获取错误
        LEADER_FORMATION_BOARD_ERROR = 33,          //目标错误
        CONTROL_ERROR = 34,                         //控制错误
        FORMATION_ERROR = 35,                       //队形错误
        FILTER_ERROR    = 36,                       //滤波错误
        CURR_FORMATION_BOARD_ERROR      = 37,       //ELRS错误  
        LEADER_POS_TIMEOUT = 38,                    //目标位置超时
        FORMATION_BOARD_TOOMUCH = 39,               //模块过多 (超出编队范围)

        ALT_HIGH = 10,        //高度太高
        ALT_MIN = 11,         //高度太低
        
        HOME_DIS_EXCEED = 12,   //离家距离超出

        FORMATION_RECONNECT = 19,                   // 重新连接
        
        SET_RTL_MODE = 20,                       // 设置RTL模式 
        CLOSE_FUNCTION = 100, //关闭该功能
    };
    //队形模式
    enum Mode_follow
    {
        LINE_MODE = 1,
        TRIANGLE_MODE = 2,
        FUNNEL_MODE = 3,
        MANUAL_MODE = 4,
        MODE_FOLLOW_MAX,
    };



public:
    SB_Follow(const AP_FixedWing &parms,const int16_t &sysid_in);
    ~SB_Follow();

    // 添加参数范围限制
    void init_params(void);
    //获取单例
    static SB_Follow    *get_singleton(void) { return _singleton; }
    //目标定位、惯性、标志等状态数据更新
    void target_status_data_update();
    //控制数据更新 没有空速计
    uint8_t control_data_ground_update(float* speed_out, float dt);
    //转弯补偿控制
    int32_t turn_compensation_control(void);
    /****************************功能新函数*********************************/
    //低通滤波器
    float lowPassFilter(float input, float lastValue, float alpha);
    //修改系统ID
    uint8_t sb_alter_sysid(uint8_t radar_sysid);
    //修改高度差
    uint8_t sb_alter_diffalt(uint8_t sb_alter_diffalt);
    //修改队形水平距离
    uint8_t sb_alter_xyoff(uint8_t _x_off,uint8_t _y_off);
    //修改队形
    uint8_t sb_alter_from_mode(uint8_t sb_alter_from_mode);
    // 修改阻尼系数
    uint8_t sb_alter_filt_factor(uint8_t sb_alter_filt_factor);
    // 修改最低高度
    uint8_t sb_alter_min_alt(uint8_t sb_alter_min_alt);
    // 修改离家距离
    uint8_t sb_alter_home_distance_diff(int16_t sb_alter_home_distance_diff);
    //更新游荡方向
    int8_t get_turn_direction(void);
    //错误码打印
    void put_error_num(void);
    //
    // EKF_t ekf;
    // YawKF_t yawkf;
    void ekf_new_updata(void);
    /****************************日志*********************************/
    void Wrire_SB(void);
    void Log_Write_control(uint64_t time_u, uint16_t dt, float exp_pos,float pos_error,float exp_spd,float spd_error,float speed_out,float accel,uint8_t throttle);
    void Log_Write_target_data(uint64_t time_u);
    void Log_Write_PID_data(uint64_t time_u);
    void Log_Write_EKF_data(uint64_t time_u,float pitch, float roll, float yaw);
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
// #define DEBUG_CONTROL_GOU_DATA  //查看地速控制数据
// #define DEBUG_CONTROL_AIS_DATA  //查看空速控制数据
// #define DEBUG_TUREN_COMPENSATION_DATA  //查看转弯补偿数据
// #define DEBUG_FORM_DATA         //查看队形数据
// #define DEBUG_RADAR_DATA        //查看雷达数据



