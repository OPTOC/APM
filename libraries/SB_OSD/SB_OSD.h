#pragma one

#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_FixedWing.h>
#include <AP_Math/AP_Math.h>
#include <stdlib.h>
#include <AP_Notify/AP_Notify.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_Radar/AP_Radar.h>

#define SB_OSD_ENABLED 1

#define DEBUG_OSD 0

#if SB_OSD_ENABLED

#define DEBUG_SIM 0 //辅助功能

#endif

class SB_OSD
{
private:

public:
    //定义静态变量，单例
    static SB_OSD *_singleton;
    //参数
    static const struct AP_Param::GroupInfo var_info[];
    AP_Int8  _mode;             // 模式
    AP_Int8  _yaw_fix;          //相机偏角修正
    AP_Float coke;              //焦距
    AP_Int32  _a_x;               // 加速度，消除畸变误差使用
    AP_Int32  _a_y;               // 加速度，消除畸变误差使用
    AP_Int32  _a_z;               // 加速度，消除畸变误差使用
    AP_Float _dimension;        //传感器尺寸
    AP_Float _scale;            //传感器比例 16:9  4:3
    AP_Int8 screen_x;                   //显示器屏幕大小
    AP_Int8 screen_y;                   //显示器屏幕大小
    AP_Int8 off_x;                      //X偏移
    AP_Int8 off_y;                      //Y偏移
    //自身数据
    AP_AHRS &ahrs = AP::ahrs(); //AHRS
    Location curr_loc;          //当前位置
    Location curr_home_loc;     //获取当前home位置
    float MSL;                  //离地高度 m
    //目标数据
    Location target_loc;            //目标位置
    float target_speed;             //目标速度
    int16_t target_compass_yaw;    //目标罗盘角度 0 ~ 360 
    int16_t target_gps_yaw;        //目标GPS角度 0 ~ 360
    
    //结合数据
    int16_t target_bearing_yaw;    //与目标的夹角 0 ~ 360
    float distance_share;          //与目标间的距离
    uint16_t target_turn_yaw;        //目标机偏离方向 0 ~ 36000
    struct Camera_parameter_t
    {
        float Sensor_diagonal;  //传感器对角线长度
        float Sensor_high;      //传感器高
        float Sensor_width;     //传感器宽
        uint8_t Osd_X_scale;      //OSD的字符X大小
        uint8_t Osd_Y_scale;      //OSD的字符Y大小
        float X_scale;          //X比例
        float Y_scale;          //Y比例
    }Camera_parameter;
    enum D_OSD_MODE
    {
        RADAR_MODE = 2,
        IMAGE_LOC_MODE_2 = 3,
    };
    //错误码
    uint16_t error_num_type = 0; //错误码
    enum Error_num
    {
        SB_FOLLOW_OK    = 0,  //无异常
        CURR_POS_ERROR       = 11, //定位异常

        /****************集群部分****************/
        LEADER_FORMATION_BOARD_ERROR = 21,      //目标定位获取错误
    };

    
public:
    SB_OSD();
    ~SB_OSD();
    //获取单例
    static SB_OSD    *get_singleton(void) { return _singleton; }
    //相机参数初始化
    void Camera_OSD_init();
    //X Y轴水平旋转
    void Screen_rotation(int8_t& x, int8_t& y,float angle);
    //绘制动态目标
    void draw_radar_dynamic(int8_t& x, int8_t& y,bool& flicker);
    //数据更新
    void target_status_data_update();

    //
    void set_coordinate(Location& loc);
};

namespace AP {
    SB_OSD *sb_osd();
};

// #define DEBUG_TARGET_DATA_OSD  //OSD目标数据
// #define DEBUG_DRAW_DATA_OSD  //OSD画图数据