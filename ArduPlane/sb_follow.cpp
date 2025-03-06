#include "Plane.h"
#include "SB_Follow/SB_Follow.h"

void Plane::sb_follow_init()
{

}
void Plane::sb_follow_update()
{
    Location target_loc = plane.sb_follow.target_loc; //获取目标位置
    int16_t offset_target_yaw;     //偏移yaw角
#if DEBUG_SIM_GPS //仿真测试使用 作用：自动切换模式以及解锁
    if(AP_Notify::flags.gps_fusion && AP_Notify::flags.pre_arm_check \
    && plane.control_mode->mode_number() != Mode::Number::GUIDED) //解锁
        AP::arming().arm(AP_Arming::Method::AUXSWITCH, true);

    if(AP_Notify::flags.gps_fusion && AP_Notify::flags.pre_arm_check \
    && plane.control_mode->mode_number() != Mode::Number::FLY_BY_WIRE_A\
    && plane.control_mode->mode_number() != Mode::Number::GUIDED) //切换模式
        plane.set_mode(Mode::Number::FLY_BY_WIRE_A, ModeReason::RC_COMMAND); 

    Vector2f groundspeed = AP::ahrs().groundspeed_vector();//获取水平速度
    if(AP_Notify::flags.armed && plane.control_mode->mode_number() == Mode::Number::FLY_BY_WIRE_A\
     && groundspeed.length() > 14 && plane.sb_follow.curr_sysid != 1)
        plane.set_mode(Mode::Number::GUIDED, ModeReason::RC_COMMAND); 
#endif

    //与目标机做偏航，用于校准，加快到达目标点的速度
    offset_target_yaw = wrap_360(plane.sb_follow.target_gps_yaw + plane.sb_follow.target_bearing_yaw);
    //将目标点前移 target_offset_distance 距离 来解决盘旋问题以及实现快速归线
    target_loc.offset_bearing(offset_target_yaw, plane.sb_follow.target_offset_distance);
    //实现与僚机保持一定的高度差
    target_loc.alt =  plane.sb_follow.curr_home_loc.alt + target_loc.alt +  plane.sb_follow.offset_alt * 100;

#ifdef DEBUG_GUIDED_DATA
    DBGF("guided:  a:%d %d",target_loc.alt, offset_target_yaw);
#endif
    //GUIDED角度控制
    if(plane.set_target_location(target_loc)){

    }else{

    }

}