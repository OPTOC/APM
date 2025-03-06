#include "SB_Follow.h"
//定义全局单例
SB_Follow *SB_Follow::_singleton;

SB_Follow::SB_Follow(const int16_t &sysid_in)
:curr_sysid(sysid_in)
{
    _singleton = this;
}

SB_Follow::~SB_Follow()
{
}
//获取单例
namespace AP {
    SB_Follow *sb_follow()
    {
        return SB_Follow::get_singleton();
    }
}

void SB_Follow::target_status_data_update()
{
    AP_AHRS &ahrs = AP::ahrs();
    // int8_t error_num;
    static Location target_loc_old[2];  //旧的目标位置
    static int loc_old_count = 0;

    if(!ahrs.get_location(curr_loc))         //获取但前位置
    {
        error_num_type = LOC_ERROR;
    }
    curr_home_loc = ahrs.get_home();        //获取当前home位置

#if DEBUG_SIM_GPS
    target_loc = start_data_sim.target_loc;
    target_speed = start_data_sim.target_speed * 0.01; //       m/s
    target_compass_yaw = start_data_sim.target_yaw * 0.01;  //  0 ~ 360 °
#else
    return 0;
#endif
    static uint16_t target_loc_error_count = 0;//计数是否读出数据异常

    if(target_loc.lat == target_loc_old[1].lat && target_loc.lng == target_loc_old[1].lng) {
        target_loc_error_count++;
        if(target_loc_error_count > 10){
            error_num_type = TARGET_LOC_ERROR;
        }  
    }  else {
        target_gps_yaw = target_loc_old[1].get_bearing_to(target_loc) * 0.01;
        target_loc_error_count = 0;     
    }

    if(loc_old_count > 4)
    {
        loc_old_count = 0;
        target_loc_old[1] = target_loc_old[0];
        target_loc_old[0] = target_loc;
    }
    loc_old_count++;

    //更新完所以数据在进行夹角获取
    target_bearing_yaw = wrap_360_cd(curr_loc.get_bearing_to(target_loc) - ahrs.yaw_sensor) * 0.01; 

#ifdef DEBUG_TARGET_DATA
    gcs().send_text(MAV_SEVERITY_INFO, "target_loc: %d %d %d", target_loc.lat, target_loc.lng, target_loc.alt);
    gcs().send_text(MAV_SEVERITY_INFO, "s: %f cy: %d gy:%d", target_speed, target_compass_yaw, target_gps_yaw);
#endif
}
