#include "Plane.h"
#include "SB_Follow/SB_Follow.h"

void Plane::sb_follow_init()
{

}
void Plane::sb_follow_update()
{
    static bool error_rtl_flag = false;
    // static uint32_t time_end = 0;
    // DBGF("mini %ld",AP_HAL::micros() - time_end);
    // time_end = AP_HAL::micros();
    static uint32_t time_error;
    //获取一些plane数据
    plane.sb_follow.fiy_mode = plane.control_mode->mode_number(); //获取当前的飞行模式

    Location target_loc = plane.sb_follow.target_loc_original; //获取原始目标位置
    int16_t offset_target_yaw;     //偏移yaw角

    if(plane.channel_throttle != nullptr)
        sb_follow.throttle_input = (plane.channel_throttle->get_control_in() * 0.01f - 0.5f) * 2; //获取遥控器输入
    if(plane.channel_rudder != nullptr)
        sb_follow.yaw_input = plane.channel_rudder->norm_input(); //获取遥控器输入
    if(plane.channel_sb_follow != nullptr)
        sb_follow.follow_mode = ((plane.channel_sb_follow->get_radio_in() + 100) * 0.0015 ); //获取跟随模式
    if(plane.channel_sb_target_type != nullptr)
        sb_follow.target_follow_type = ((plane.channel_sb_target_type->get_radio_in() + 100) * 0.0015 );
    //获取期望横滚值
    sb_follow.curr_nav_roll_cd = plane.nav_roll_cd;
    sb_follow.curr_armed = AP_Notify::flags.armed;
    sb_follow.rtl_alt = g.RTL_altitude;
#if DEBUG_SIM_GPS //仿真测试使用 作用：自动切换模式以及解锁
    static uint8_t debug_sim_type = 0;
    if(AP_Notify::flags.gps_fusion && AP_Notify::flags.pre_arm_check \
    && plane.control_mode->mode_number() != Mode::Number::GUIDED && debug_sim_type == 0 ) //解锁
        AP::arming().arm(AP_Arming::Method::AUXSWITCH, true);

    if(AP_Notify::flags.gps_fusion && AP_Notify::flags.pre_arm_check \
    && plane.control_mode->mode_number() != Mode::Number::FLY_BY_WIRE_A\
    && plane.control_mode->mode_number() != Mode::Number::GUIDED&& debug_sim_type == 1) //切换模式
        plane.set_mode(Mode::Number::FLY_BY_WIRE_A, ModeReason::RC_COMMAND ); 

    Vector2f groundspeed = AP::ahrs().groundspeed_vector();//获取水平速度
    if(AP_Notify::flags.armed && plane.control_mode->mode_number() == Mode::Number::FLY_BY_WIRE_A\
    //  && groundspeed.length() > 14 && plane.sb_follow._follow_id != 1 && debug_sim_type == 2)
    && groundspeed.length() > 14 && plane.sb_follow.curr_sysid != 1 && debug_sim_type == 2)
        plane.set_mode(Mode::Number::GUIDED, ModeReason::RC_COMMAND); 
    
    if(AP_Notify::flags.armed && debug_sim_type == 0)
        debug_sim_type = 1;
    if(plane.control_mode->mode_number() == Mode::Number::FLY_BY_WIRE_A && debug_sim_type == 1)
        debug_sim_type = 2;
    if(plane.control_mode->mode_number() == Mode::Number::GUIDED && debug_sim_type == 2)
        debug_sim_type = 3;
#endif
    // sb_follow.Wrire_SB();

    //如果从机不是GUIDED模式，跳出控制
    if(plane.control_mode->mode_number() != Mode::Number::GUIDED)
        return;
        
    if(plane.sb_follow.error_num_type == SB_Follow::CURR_IS_HOST){
        //主机处理
        // sb_follow.control_data_airspeed_update(nullptr,0);
        goto host_processing; 
    }else if(plane.sb_follow.error_num_type > 30 || plane.sb_follow.error_num_type == 12){

        plane.sb_follow.error_handling_coefficient = 0.1f;
        //问题处理
        // 设置位置
        target_loc = ahrs.get_home();
        if(sb_follow.rtl_alt == -1)
            target_loc.alt += 8000;
        else
            target_loc.alt += sb_follow.rtl_alt * 100;
        
        static uint32_t error_time_out = 0;
        if(!error_rtl_flag)
        {
            error_rtl_flag = true;
            error_time_out = AP_HAL::millis();
        }
        if(AP_HAL::millis() - error_time_out > 10000) //10秒一次
        {
            sb_follow.error_num_type = SB_Follow::SET_RTL_MODE;
            plane.set_mode(Mode::Number::RTL, ModeReason::RC_COMMAND); 
            error_rtl_flag = false;
            error_time_out = AP_HAL::millis();
        }

        // 如果接收不到GPS数据则进行错误处理
        if(plane.sb_follow.error_num_type == SB_Follow::CURR_POS_ERROR)
            goto host_processing;

        goto error;
    } else {
        error_rtl_flag = false;
    }
    
    plane.sb_follow.error_handling_coefficient = 1.0f;
    //与目标机做偏航，用于校准，加快到达目标点的速度
    offset_target_yaw = wrap_360(plane.sb_follow.target_gps_yaw + plane.sb_follow.target_bearing_yaw);
    //将目标点前移 target_offset_distance 距离 来解决盘旋问题以及实现快速归线
    target_loc.offset_bearing(offset_target_yaw, plane.sb_follow.target_offset_distance);
    //目标点高度调整
    target_loc.alt =  plane.sb_follow.curr_home_loc.alt + target_loc.alt +  plane.sb_follow._alt_diff * 100;
#ifdef DEBUG_GUIDED_DATA
    DBGF("guided:  a:%d %d",target_loc.alt, offset_target_yaw);
#endif
error:
    //GUIDED角度控制
    if(plane.set_target_location(target_loc)){

    }else{

    }
host_processing:
    //错误码打印
    static uint8_t error_num_type_lat = 254;
    if(AP_HAL::millis() - time_error > 5000 || plane.sb_follow.error_num_type != error_num_type_lat) //5秒一次 或者出现不同错误码
    {
        time_error = AP_HAL::millis();
        sb_follow.put_error_num();
        error_num_type_lat = plane.sb_follow.error_num_type;
    }
}