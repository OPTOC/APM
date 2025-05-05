#include "SB_Follow.h"
//定义全局单例
SB_Follow *SB_Follow::_singleton;

//准备参数  记得参数名字不能太长，有字符限制
const AP_Param::GroupInfo SB_Follow::var_info[] = {
   
    AP_GROUPINFO("FMODE", 1, SB_Follow, _from_mode, 1),
    
    AP_GROUPINFO("ADIFF", 2, SB_Follow, _alt_diff,  -10),

    AP_GROUPINFO("OFFX", 3, SB_Follow, _off_x,  20),

    AP_GROUPINFO("OFFY", 4, SB_Follow, _off_y,  20), 

    AP_GROUPINFO("MALT", 5, SB_Follow, _min_alt,  50), 

    AP_GROUPINFO("PPV", 6, SB_Follow, _par_pro_vel,  0.3), 

    AP_GROUPINFO("FILT", 7, SB_Follow, _filt_factor,  5), 

    AP_GROUPEND
};

SB_Follow::SB_Follow(const AP_FixedWing &parms,const int16_t &sysid_in)
:aparm(parms)
,curr_sysid(sysid_in)
{
    _singleton = this;
    AP_Param::setup_object_defaults(this, var_info); //设置参数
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
    AP_Radar *ap_radar = AP_Radar::get_singleton();
    // int8_t error_num;
    //如果该机是领航机
    if(curr_sysid == 1){
        error_num_type = CURR_IS_HOST;
        return;
    }
        

    static Location target_loc_old[2];  //旧的目标位置
    static int loc_old_count = 0;

    error_num_type = 0;

    if(!ahrs.get_location(curr_loc))         //获取但前位置
    {
        error_num_type = LOC_ERROR;
        goto data_error;
    }
    curr_home_loc = ahrs.get_home();        //获取当前home位置

#if DEBUG_SIM_GPS
    target_loc = start_data_sim.target_loc;
    target_speed = start_data_sim.target_speed * 0.01; //       m/s
    target_compass_yaw = start_data_sim.target_yaw;  //  0 ~ 360 °
#else
    static uint8_t id = 0;
    static uint32_t last_peer_change = 0,time_cycle = 0;

    //定时获取ID
    if (AP_HAL::millis() - last_peer_change > 2000) {
        id = ap_radar->get_next_healthy_peer(id);
        last_peer_change = AP_HAL::millis();
    }

    //判断是否有数据，如果有则返回数据
    if (ap_radar->get_peer_healthy(id)){

        target_loc          = ap_radar->get_peer(id).location;
        // target_loc.alt      = target_loc.alt * 0.01; //单位转换为cm
        target_speed        = (float)(ap_radar->get_peer(id).speed) * 0.01;//单位转换为m/s
        target_compass_yaw  = ap_radar->get_peer(id).heading * 0.1; //单位转换为0 ~ 360
        
        formation_mode  = ap_radar->get_peer(id).from_mode;
        target_sysid    = ap_radar->get_peer(id).sys_id;
        radar_time_cycle = ap_radar->get_peer(id).time_cycle;

        radar_to_fly_time_cycle = AP_HAL::millis() - time_cycle;
        radar_lost_pack = ap_radar->get_peer(id).lost_pack;
        
        time_cycle = AP_HAL::millis();
    }else{
        error_num_type  =  TARGET_LOC_ERROR;
        goto data_error;
    }
#ifdef DEBUG_TARGET_DATA
    DBGF("radar_t: id:%d",id);
#endif
#endif
    //获取与目标间的距离
    Distance_from_target = curr_loc.get_distance(target_loc);
    //计算罗盘偏差
    static uint16_t target_compass_yaw_lat = 0;//保存旧罗盘数据
    target_compass_yaw_diff = target_compass_yaw - target_compass_yaw_lat;
    target_compass_yaw_lat = target_compass_yaw;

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

    //手控控制处理
    if(follow_mode == 3)
        formation_mode = 4;
    //队形控制
    formation_position_generation(curr_sysid,formation_mode,&target_loc,target_gps_yaw);

    //更新完所以数据在进行夹角获取
    target_bearing_yaw = wrap_360_cd(curr_loc.get_bearing_to(target_loc) - ahrs.yaw_sensor) * 0.01; 
    //获取主机偏离角
    target_turn_yaw = wrap_360_cd(target_gps_yaw * 100 - ahrs.yaw_sensor);
    //高度过低
    if((target_loc.alt + _alt_diff * 100) <  _min_alt * 100 && error_num_type <= 30)
        error_num_type = ALT_WAIN;

data_error:
#if !DEBUG_SIM_GPS
    Log_Write_target_data(AP_HAL::micros64());
#endif

#ifdef DEBUG_TARGET_DATA
#if DEBUG_SIM_GPS
    DBGF("target_loc: %d %d %d", target_loc.lat, target_loc.lng, target_loc.alt);
#else
    DBGF("target_loc: %ld %ld %ld", target_loc.lat, target_loc.lng, target_loc.alt);
#endif
    DBGF("s: %f cy: %d cyd: %d gy:%d by:%d", target_speed, target_compass_yaw, target_compass_yaw_diff, target_gps_yaw,target_bearing_yaw);
    DBGF("m: %d",formation_mode);
#endif
}

uint8_t SB_Follow::control_data_ground_update(float* speed_out, float dt)
{
    //位置环部分
    static float curr_distance,pos_out;
    //获取水平速度
    Vector2f groundspeed = ahrs.groundspeed_vector(); 
    //获取但前距离目标机距离
    float _curr_distance = curr_loc.get_distance(target_loc) * cosf(radians(target_bearing_yaw));
    curr_distance = lowPassFilter(_curr_distance,curr_distance,1.0); //低通滤波

// // 简单的自适应控制，来抑制超调 距离误差方式
//     static float target_distance_filte = 0;
//     target_distance_filte = lowPassFilter(curr_distance,target_distance_filte,0.05);

//     //设置的滤波参数太大，直接报错
//     if((uint8_t)(_filt_factor * 0.1) > 15)
//         error_num_type = FILTER_ERROR;

//     static uint8_t pos_flag[15];
    
//     static float target_distance_control_new = target_distance_control + _filt_factor;
    
//     if(target_distance_filte -  target_distance_control > _filt_factor){
//         if(pos_flag[(uint8_t)(_filt_factor * 0.1)] > 10 || (target_distance_filte -  target_distance_control > _filt_factor + 10)){
//             pos_flag[(uint8_t)(_filt_factor * 0.1)] = 0;
//             target_distance_control_new = target_distance_control + _filt_factor;
//         }     
//     }
//     for(int i = _filt_factor * 0.1; i > 0  ; i--){

//         if((target_distance_filte -  target_distance_control)  >  10 * i && target_distance_filte -  target_distance_control  <  10 * (i + 1)){
//             if(pos_flag[i]  < 20)
//                 pos_flag[i] ++;
//             target_distance_control_new -= 0.05f;
//             if(pos_flag[i - 1] > 10){
//                 pos_flag[i - 1] = 0;
//                 target_distance_control_new = MAX(target_distance_control_new,target_distance_control + 10 * i );
//             }
//             if(target_distance_control_new - target_distance_control < 10 * (i - 1))
//                 target_distance_control_new = target_distance_control;
//         }
//     }
//     if(target_distance_filte  < target_distance_control + 10){
//         if(pos_flag[0]  < 20)
//             pos_flag[0] ++;
//         target_distance_control_new -= 0.05f;
//         if(target_distance_control_new < target_distance_control){
//             target_distance_control_new = target_distance_control;
//         }    
//     }
//速度误差方式
    static float target_distance_control_new = target_distance_control;
    target_distance_control_new = MAX(target_distance_control_new,target_distance_control + (int8_t)((groundspeed.length() - target_speed) * 0.2) * 10 + ((int8_t)((groundspeed.length() - target_speed) * 0.2) - 1) * 5);
    target_distance_control_new -= (0.01f * _filt_factor);
    target_distance_control_new = MAX(target_distance_control_new,target_distance_control);
    // if(0)
        // DBGF("t %f",target_distance_control_new);
    float target_distance_error = curr_distance - target_distance_control_new;

    
    // float scaler = abs(curr_distance) * 0.2;

    // pos_pid_control.set_scaler_I(scaler > 1 ? 1 : (scaler < 0.2 ? 0.2 : scaler));

    float _pos_out = pos_pid_control.get_pid(target_distance_error,1);

    pos_out = lowPassFilter(_pos_out,pos_out,0.1);

    if((pos_out > 0 && target_distance_error < 0 )|| (pos_out < 0 && target_distance_error > 0 ))
    {
        pos_pid_control.overshoot_scaler_I(0.03);
    }

    //速度环部分
    static float target_speed_control;

    target_speed_control = target_speed + pos_out;
    //结合系统参数进行速度限幅
    target_speed_control = constrain_float(target_speed_control,aparm.airspeed_min,aparm.airspeed_max);

    float curr_speed_error = target_speed_control - groundspeed.length();   //获取速度误差

    // curr_speed_error = constrain_float(curr_speed_error,-10.0f,10.0f);

    int16_t target_bearing_yaw_symbol = abs(wrap_180(ahrs.roll_sensor * 0.01));

    *speed_out = speed_pid_control.get_pid(curr_speed_error,1);
    
    if((*speed_out > 0 && curr_speed_error < 0 )|| (*speed_out < 0 && curr_speed_error > 0 ))
    {
        speed_pid_control.overshoot_scaler_I(0.03);
    }

    int16_t Throttle_output_ratio;

    // if(*speed_out > 0 )
        // Throttle_output_ratio = 1 - ((target_bearing_yaw_symbol / 180));
    Throttle_output_ratio = 1 - ((target_bearing_yaw_symbol / 35) > 1 ? 1 : (target_bearing_yaw_symbol / 35));
    // else
    //     Throttle_output_ratio = 1;

    *speed_out *= Throttle_output_ratio;
    
    static float min_pos = 100;
    //获取距离最小值，用于衡量控制能力
    min_pos = MIN(min_pos,_curr_distance); 
    
#if !DEBUG_SIM_GPS
    static float curll_speed_old;
    float accel;
    uint8_t throttle;
    //获取加速度   m/s^2
    accel = (groundspeed.length() - curll_speed_old) /  (dt * 1000);
    //获取油门值
    throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);

    //保存旧的速度信息
    curll_speed_old = groundspeed.length();

    Log_Write_control(AP_HAL::micros64(),dt,target_distance_control_new,target_distance_error,target_speed_control,curr_speed_error,accel,throttle);
#endif

#ifdef DEBUG_CONTROL_GOU_DATA
    DBGF("control: po: %f pe: %f pc: %f pm: %f pt: %f", pos_out, target_distance_error,curr_distance,min_pos,target_distance_control_new);
    DBGF("so: %f se: %f sc: %f ", *speed_out, curr_speed_error,groundspeed.length());
#endif

    return SB_FOLLOW_OK;
}
uint8_t SB_Follow::control_data_airspeed_update(float* speed_out, float dt)
{
    //关闭该功能
    return CLOSE_FUNCTION;

    //位置环部分
    static float curr_distance,pos_out,min_pos = 100;
    
    //获取但前距离目标机距离
    float _curr_distance = curr_loc.get_distance(target_loc) * cosf(radians(target_bearing_yaw));

    curr_distance = lowPassFilter(_curr_distance,curr_distance,1.0);

    distance_diff = curr_distance;
    //简单的自适应控制，来抑制超调
    static float target_distance_filte = 0;
    target_distance_filte = lowPassFilter(curr_distance,target_distance_filte,0.05);

    //设置的滤波参数太大，直接报错
    if((uint8_t)(_filt_factor * 0.1) > 15)
        error_num_type = FILTER_ERROR;

    static uint8_t pos_flag[15];
    
    static float target_distance_control_new = target_distance_control + _filt_factor;
    
    if(target_distance_filte -  target_distance_control > _filt_factor){
        if(pos_flag[(uint8_t)(_filt_factor * 0.1)] > 10 || (target_distance_filte -  target_distance_control > _filt_factor + 10)){
            pos_flag[(uint8_t)(_filt_factor * 0.1)] = 0;
            target_distance_control_new = target_distance_control + _filt_factor;
        }     
    }
    for(int i = _filt_factor * 0.1; i > 0  ; i--){

        if((target_distance_filte -  target_distance_control)  >  10 * i && target_distance_filte -  target_distance_control  <  10 * (i + 1)){
            if(pos_flag[i]  < 20)
                pos_flag[i] ++;
            target_distance_control_new -= 0.05f;
            if(pos_flag[i - 1] > 10){
                pos_flag[i - 1] = 0;
                target_distance_control_new = MAX(target_distance_control_new,target_distance_control + 10 * i );
            }
            if(target_distance_control_new - target_distance_control < 10 * (i - 1))
                target_distance_control_new = target_distance_control;
        }
    }
    if(target_distance_filte  < target_distance_control + 10){
        if(pos_flag[0]  < 20)
            pos_flag[0] ++;
        target_distance_control_new -= 0.05f;
        if(target_distance_control_new < target_distance_control){
            target_distance_control_new = target_distance_control;
        }    
    }

    float target_distance_error = curr_distance - target_distance_control_new;
    //获取距离最小值，用于衡量控制能力
    min_pos = MIN(min_pos,_curr_distance); 

    float scaler = abs(curr_distance) * 0.2;
    pos_pid_control_ais.set_scaler_I(scaler > 1 ? 1 : (scaler < 0.2 ? 0.2 : scaler));

    float _pos_out = pos_pid_control_ais.get_pid(target_distance_error,1);

    pos_out = lowPassFilter(_pos_out,pos_out,0.1);

    if((pos_out > 0 && target_distance_error < 0 )|| (pos_out < 0 && target_distance_error > 0 ))
    {
        pos_pid_control_ais.overshoot_scaler_I(0.01);
    }

    *speed_out = pos_out + target_speed * 0.2;
    
#ifdef DEBUG_CONTROL_AIS_DATA
    Vector2f groundspeed = ahrs.groundspeed_vector(); //获取水平速度
    DBGF("ais: as:%f gs:%f so:%f ",airspeed->get_airspeed(),groundspeed.length(),*speed_out);
    DBGF("control:  pe: %f pc: %f pm: %f pt: %f", target_distance_error,curr_distance,min_pos,target_distance_control_new);
#endif 
    return SB_FOLLOW_OK;
}
int32_t SB_Follow::turn_compensation_control(void)
{   
    int32_t trun_angle_roll = 0;

    //获取角度误差
    float turn_angle_roll_error = 0 + target_nav_roll_cd;

    if(abs(target_nav_roll_cd) < 300)
    {
        turn_angle_roll_error = 0 + wrap_180(target_bearing_yaw) * 100;
    }

    static float turn_angle_roll_error_filt = 0;

    turn_angle_roll_error_filt = lowPassFilter(turn_angle_roll_error,turn_angle_roll_error_filt,1);

    trun_angle_roll = pos_pid_control_turn.get_pid(turn_angle_roll_error_filt,1);
#ifdef DEBUG_TUREN_COMPENSATION_DATA
    #if DEBUG_SIM_GPS
        DBGF("trun_angle_roll :%d",trun_angle_roll);
    #else
        DBGF("trun_angle_roll :%ld",trun_angle_roll);
    #endif
#endif
    return trun_angle_roll;
}
/************************队形部分******************************/
uint8_t SB_Follow::formation_position_generation(uint8_t curr_sysid_x, uint8_t team_mode, Location* target, int16_t target_yaw)
{
    if(curr_sysid_x == 0 && team_mode >= MODE_FOLLOW_MAX && target == nullptr && target_yaw < 0){
        error_num_type = FORMATION_ERROR;
        return FORMATION_ERROR;
    }
    if(team_mode != MANUAL_MODE)
        line_formation(0,target,target_yaw,target_distance_control); //为了补偿掉PID控制器的偏移

    switch (team_mode){
    case LINE_MODE:
        line_formation(curr_sysid_x,target,target_yaw,_off_y);
        break;
    case TRIANGLE_MODE:
        triangle_formation(curr_sysid_x,target,target_yaw,_off_x,_off_y);
        break;
    case FUNNEL_MODE:
        funnel_formation(curr_sysid_x,target,target_yaw,_off_x,_off_y);
        break;
    case MANUAL_MODE:
        manual_formation(curr_sysid_x,target,target_yaw,1,1);
    default :
        break;
    }
    //更新游荡点盘旋距离
    wander_radius = (target_y_distance > 0 ? 0 : -target_y_distance) + target_offset_distance * 2;

 #ifdef DEBUG_FORM_DATA
    DBGF("form: w:%f x:%f y:%f",wander_radius,target_x_distance,target_y_distance);
 #endif   
    return SB_FOLLOW_OK;
}

void SB_Follow::line_formation(uint8_t sys_id, Location* target, int16_t target_yaw, float interval_distance)
{
    /* 屁股尾随 */
    target_y_distance = -1 * (sys_id - 1) * interval_distance;
    
    target->offset_bearing((ftype)target_yaw,target_y_distance);
    
}
void SB_Follow::triangle_formation(uint8_t sys_id, Location* target, int16_t target_yaw, float X_interval_distance, float Y_interval_distance)
{
    /*            1
            2           3    
        4         5         6    */
    int16_t r = ceilF(((sqrtf(8 * sys_id + 1) - 1) * 0.5));
    int16_t j = sys_id - (r -1) * r * 0.5;
    int16_t x = (j - (r + 1) * 0.5) * 2;
    int16_t y = r - 1 ;
    
    target_x_distance = x * X_interval_distance;
    target_y_distance = -1 * y * Y_interval_distance;

    target->offset_bearing((ftype)target_yaw,target_y_distance);
    target->offset_bearing((ftype)(wrap_360(target_yaw + 90)),target_x_distance);

    // gcs().send_text(MAV_SEVERITY_INFO,"x %d y %d",x,y);
}

void SB_Follow::funnel_formation(uint8_t sys_id, Location* target, int16_t target_yaw, float X_interval_distance, float Y_interval_distance)
{   
    /*            1
            2           3    
        4                   5    */
    
    target_x_distance = ((sys_id % 2) ? 1 : -1) * (int)((sys_id) * 0.5) * X_interval_distance;
    target_y_distance = (int)(-1 * (sys_id) * 0.5) * Y_interval_distance;

    target->offset_bearing((ftype)target_yaw,target_y_distance);
    target->offset_bearing((ftype)(wrap_360(target_yaw + 90)),target_x_distance);

    // gcs().send_text(MAV_SEVERITY_INFO,"x %f y %f",target_x_distance,target_y_distance);
    // float target_y_distance = 
}
void  SB_Follow::manual_formation(uint8_t sys_id, Location* target, int16_t target_yaw, float X_interval_distance, float Y_interval_distance)
{
    float RC_PIATH_K = 0.05, RC_ROLL_K = 0.05;
    
    if(yaw_input > 0.1 || yaw_input < -0.1)
        target_x_distance += yaw_input * RC_ROLL_K * X_interval_distance;
    if(throttle_input > 0.2 || throttle_input < -0.2)
        target_y_distance += throttle_input * RC_PIATH_K * Y_interval_distance;
    
    target_x_distance = constrain_float(target_x_distance,-150, 150);
    target_y_distance = constrain_float(target_y_distance,-150, 150);

    target->offset_bearing((ftype)target_yaw,target_y_distance);
    target->offset_bearing((ftype)(wrap_360(target_yaw + 90)),target_x_distance);
    // gcs().send_text(MAV_SEVERITY_INFO,"x %f y %f",target_x_distance,target_y_distance);
}
/************************功能函数******************************/
float SB_Follow::lowPassFilter(float input, float lastValue, float alpha) {
    return lastValue + alpha * (input - lastValue);
}

uint8_t SB_Follow::sb_alter_sysid(uint8_t radar_sysid)
{
    if(radar_sysid !=0 && radar_sysid != curr_sysid){
        AP_Param::set_and_save_by_name("SYSID_THISMAV",radar_sysid);
    }
    
    return SB_FOLLOW_OK;
}
uint8_t SB_Follow::sb_alter_diffalt(uint8_t sb_alter_diffalt)
{
    if(sb_alter_diffalt != _alt_diff){
         AP_Param::set_and_save_by_name("SBF_ADIFF",sb_alter_diffalt);
    }
    
    return SB_FOLLOW_OK;
}
uint8_t SB_Follow:: sb_alter_xyoff(uint8_t _x_off,uint8_t _y_off)
{
    if(_x_off != _off_x || _y_off != _off_y){
        AP_Param::set_and_save_by_name("SBF_OFFX",_x_off);
        AP_Param::set_and_save_by_name("SBF_OFFY",_y_off);
    }
    
    return SB_FOLLOW_OK;
}
uint8_t SB_Follow::sb_alter_from_mode(uint8_t sb_alter_from_mode)
{
    if(sb_alter_from_mode != _from_mode){
         AP_Param::set_and_save_by_name("SBF_FMODE",sb_alter_from_mode);
    }
    
    return SB_FOLLOW_OK;
}
int8_t SB_Follow::get_turn_direction(void)
{
    if(target_turn_yaw - 18000 > 0)
        return 1;
    else
        return -1;
}
//错误码打印
void SB_Follow::put_error_num(void)
{
    switch (error_num_type)
    {
    case SB_FOLLOW_OK:
        /* code */
        break;
    case CURR_IS_HOST:
        break;
    /****************错误********************/
    case LOC_ERROR:
        gcs().send_text(MAV_SEVERITY_INFO,"LOC_ERROR");
        break;
    case TARGET_LOC_ERROR:
        gcs().send_text(MAV_SEVERITY_INFO,"TARGET_LOC_ERROR");
        break;
    case CONTROL_ERROR:
        gcs().send_text(MAV_SEVERITY_INFO,"CONTROL_ERROR");
        break;
    case FORMATION_ERROR:
        gcs().send_text(MAV_SEVERITY_INFO,"FORMATION_ERROR");
        /* code */
        break;
    case FILTER_ERROR:
        gcs().send_text(MAV_SEVERITY_INFO,"FILTER_ERROR");
        break;
    /****************警告********************/
    case ALT_WAIN:
        gcs().send_text(MAV_SEVERITY_INFO,"ALT_WING");
        break;
    default:
        break;
    }
}
