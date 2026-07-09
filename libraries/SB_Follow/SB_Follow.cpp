#include "SB_Follow.h"

//定义全局单例
SB_Follow *SB_Follow::_singleton;

//准备参数  记得参数名字不能太长，有字符限制
const AP_Param::GroupInfo SB_Follow::var_info[] = {

    AP_GROUPINFO("ENABLED", 1, SB_Follow, _follow_id, 1),

    AP_GROUPINFO("FORM", 2, SB_Follow, _from_mode, 1),

    AP_GROUPINFO("DISTX", 3, SB_Follow, _off_x,  20),

    AP_GROUPINFO("DISTY", 4, SB_Follow, _off_y,  20), 

    AP_GROUPINFO("DISTZ", 5, SB_Follow, _alt_diff,  -10),

    AP_GROUPINFO("RNGMAX", 6, SB_Follow, _home_distance_diff,  1000), 

    AP_GROUPINFO("ALTMIN", 7, SB_Follow, _min_alt,  50), 

    AP_GROUPINFO("DISTRATE", 8, SB_Follow, _filt_factor,  5), 

    AP_GROUPINFO("TURNRATE", 9, SB_Follow, _par_pro_vel,  0.0), 

    
    AP_GROUPEND
};

void SB_Follow::init_params()
{

}
SB_Follow::SB_Follow(const AP_FixedWing &parms,const int16_t &sysid_in)
:aparm(parms)
,curr_sysid(sysid_in)
{

    _singleton = this;
    AP_Param::setup_object_defaults(this, var_info); //设置参数   

    cruisingSpeed = aparm.airspeed_cruise;
    // ekf_init(ekf);
    
    // yawkf_init(&yawkf, 0.02);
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
    static bool updata_parm_init = 0;
    if(updata_parm_init == 0){
        temp_interval = _off_x * 1.42;
        updata_parm_init = 1;
    }

#if !DEBUG_SIM_GPS
    AP_Radar *ap_radar = AP_Radar::get_singleton();
#endif
    // int8_t error_num;
        
    error_num_type = 0;

#if DEBUG_SIM_GPS
    target_loc = start_data_sim.target_loc;
    target_loc_original = start_data_sim.target_loc;
    target_speed = start_data_sim.target_speed * 0.01; //       m/s
    target_compass_yaw = start_data_sim.target_yaw;  //  0 ~ 360 °
#else
    

    static uint8_t id = 1;
    // static uint32_t last_peer_change = 0,time_cycle = 0;
    static uint32_t time_cycle = 0;
    // //定时获取ID
    // if (AP_HAL::millis() - last_peer_change > 2000) {
    //     id = ap_radar->get_next_healthy_peer(id);
    //     last_peer_change = AP_HAL::millis();
    // }
    
    //判断是否有数据，如果有则返回数据
    // 一次性加锁拷贝 peer 到 tmp（在 _state_sem 之外取，避免两锁嵌套），
    // 后续读 tmp、写 target_* 时再取 SB_Follow::_state_sem
    radar_peer_t tmp;
    bool have_peer = ap_radar->get_peer_locked(id, tmp);
    if (have_peer && (AP_HAL::millis() - tmp.ELRS_data_update < 2000)){
        WITH_SEMAPHORE(_state_sem);
        target_loc          = tmp.location;
        target_loc_original = tmp.location;
        target_loc_form = tmp.location_form;

        target_loc_original.alt = target_loc_form.alt;

        target_speed        = (float)(tmp.speed) * 0.01;//单位转换为m/s
        target_compass_yaw  = tmp.heading * 0.1; //单位转换为0 ~ 360

        target_nav_roll_cd = tmp.target_nav_roll_cd;

        formation_mode  = tmp.from_mode;
        target_sysid    = tmp.sys_id;
        radar_time_cycle = tmp.time_cycle;

        radar_to_fly_time_cycle = AP_HAL::millis() - time_cycle;
        radar_lost_pack = tmp.lost_pack;

        elrs_target_dist_error = tmp.target_distance_control_error;

        target_gps_yaw = tmp.target_gps_yaw * 0.01;
        curr_gps_yaw = tmp.curr_gps_yaw * 0.01;
        target_bearing_yaw = tmp.target_bearing_yaw * 0.01;

        error_num_type = tmp.error_num_type;
        time_cycle = AP_HAL::millis();
    }else{
        error_num_type  =  CURR_FORMATION_BOARD_ERROR;
        goto data_error;
    }
#ifdef DEBUG_TARGET_DATA
    DBGF("radar_t: id:%d",id);
#endif
#endif
    //手控控制处理
    static uint8_t from_mode_flag = 0;
    if(follow_mode == 3)
    {
        from_mode_flag = 1;
        sb_alter_from_mode(4);
    }
    else if(from_mode_flag == 1)
    {
        from_mode_flag = 0;
        sb_alter_from_mode(from_mode_old);
    }
    // DBGF("from_mode_old:%d",from_mode_old);
    
    if(!ahrs.get_location(curr_loc))         //获取但前位置
    {
        goto data_error;
    }
    curr_home_loc = ahrs.get_home();        //获取当前home位置

    //获取与目标间的距离
    Distance_from_target = curr_loc.get_distance(target_loc);  
        
    {
        WITH_SEMAPHORE(_state_sem);
        target_loc = tmp.location_form;
    }
    wander_radius = 100;
    //获取主机偏离角
    target_turn_yaw = wrap_360_cd(target_gps_yaw - ahrs.yaw_sensor);
        
data_error:
    ;
#if !DEBUG_SIM_GPS || 1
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

    //速度误差方式
    static float target_distance_control_new = target_distance_control;
    target_distance_control_new = MAX(target_distance_control_new,target_distance_control + (int8_t)((groundspeed.length() - target_speed) * 0.2) * 10 + ((int8_t)((groundspeed.length() - target_speed) * 0.2) - 1) * 5);
    target_distance_control_new -= (0.01f * _filt_factor);
    target_distance_control_new = MAX(target_distance_control_new,target_distance_control);

    float target_distance_error = curr_distance - target_distance_control_new;
    // float target_distance_error = elrs_target_dist_error;
    // DBGF("T_dis %f %f %ld", target_distance_error,_curr_distance,ahrs.yaw_sensor);

    //近距离的时候要缩小I的总量，防止超调
    if(target_distance_error < 40)
    {
        float scaler_i = target_distance_error * 0.025;

        scaler_i = constrain_float(scaler_i,0.15f,1.0f);

        pos_pid_control.set_scaler_I( scaler_i);
        pos_pid_control.overshoot_scaler_I(scaler_i);
    }
    
    float _pos_out = pos_pid_control.get_pid(target_distance_error,1);

    pos_out = lowPassFilter(_pos_out,pos_out,0.1);

    pos_out = constrain_float(pos_out,-25.0f,25.0f);

    if((pos_out > 0 && target_distance_error < 0 )|| (pos_out < 0 && target_distance_error > 0 ))
    {
        pos_pid_control.overshoot_scaler_I(0.03);
    }

    //速度环部分
    static float target_speed_control, target_speed_filt;

    // if(target_speed - groundspeed.length() > 10)
    //     target_speed_filt = lowPassFilter(target_speed_filt,target_speed,0.1);
    // else
        target_speed_filt = target_speed;
    
    target_speed_control = target_speed_filt + pos_out;
    // 出问题时，限制速度
    if(error_num_type > 30)
        target_speed_control = cruisingSpeed;
    //结合系统参数进行速度限幅
    target_speed_control = constrain_float(target_speed_control,aparm.airspeed_min,aparm.airspeed_max);

    float curr_speed_error = target_speed_control - groundspeed.length();   //获取速度误差

    DBGF("Ts %f %f %f", curr_speed_error,pos_out,target_speed);
    int16_t target_bearing_yaw_symbol = abs(wrap_180(ahrs.roll_sensor * 0.01));

//近距离的时候要缩小I的总量，防止超调
    if(target_distance_error < 40)
    {
        float scaler_i = target_distance_error * 0.025;

        scaler_i = constrain_float(scaler_i,0.15f,1.0f);

        speed_pid_control.set_scaler_I( scaler_i);
    }
    
    *speed_out = speed_pid_control.get_pid(curr_speed_error,1) * error_handling_coefficient;
    
    if((*speed_out > 0 && curr_speed_error < 0 )|| (*speed_out < 0 && curr_speed_error > 0 ))
    {
        speed_pid_control.overshoot_scaler_I(0.03);
    }

    int16_t Throttle_output_ratio;

    Throttle_output_ratio = 1 - ((target_bearing_yaw_symbol / 35) > 1 ? 1 : (target_bearing_yaw_symbol / 35));

    *speed_out *= Throttle_output_ratio;
    
    *speed_out = constrain_float(*speed_out,-50.0f,50.0f);

    static float min_pos = 100;
    //获取距离最小值，用于衡量控制能力
    min_pos = MIN(min_pos,_curr_distance); 
    
#if !DEBUG_SIM_GPS || 1
    static float curll_speed_old;
    float accel;
    uint8_t throttle;
    //获取加速度   m/s^2
    accel = (groundspeed.length() - curll_speed_old) /  (dt * 1000);
    //获取油门值
    throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);

    //保存旧的速度信息
    curll_speed_old = groundspeed.length();

    Log_Write_control(AP_HAL::micros64(),dt,target_distance_control_new,target_distance_error,target_speed_control,curr_speed_error,*speed_out,accel,throttle);
    Log_Write_PID_data(AP_HAL::micros64());
#endif

#ifdef DEBUG_CONTROL_GOU_DATA
    DBGF("control: po: %f pe: %f pc: %f pm: %f pt: %f", pos_out, target_distance_error,curr_distance,min_pos,target_distance_control_new);
    DBGF("so: %f se: %f sc: %f ", *speed_out, curr_speed_error,groundspeed.length());
#endif

    return SB_FOLLOW_OK;
}
int32_t SB_Follow::turn_compensation_control(void)
{   
    trun_angle_roll = 0;

    //获取角度误差
    float turn_angle_roll_error = 0 + target_nav_roll_cd;
    // static float turn_angle_roll_error_old = 0;
    if(abs(target_nav_roll_cd) < 300)
    {
        turn_angle_roll_error = 0 + wrap_180(target_bearing_yaw) * 100 * 0.25;
    }
    //yaw边界处理
    
    // turn_angle_roll_error_old = turn_angle_roll_error;

    static float turn_angle_roll_error_filt = 0;

    turn_angle_roll_error_filt = lowPassFilter(turn_angle_roll_error,turn_angle_roll_error_filt,0.1);

    trun_angle_roll = pos_pid_control_turn.get_pid(turn_angle_roll_error_filt,1);

    trun_angle_roll = constrain_int32(trun_angle_roll,-3500,3500);
#ifdef DEBUG_TUREN_COMPENSATION_DATA
    #if DEBUG_SIM_GPS
        DBGF("trun_angle_roll :%d",trun_angle_roll);
    #else
        DBGF("trun_angle_roll :%ld",trun_angle_roll);
    #endif
#endif
    return trun_angle_roll;
}
/************************功能函数******************************/
float SB_Follow::lowPassFilter(float input, float lastValue, float alpha) {
    return lastValue + alpha * (input - lastValue);
}

uint8_t SB_Follow::sb_alter_sysid(uint8_t radar_sysid)
{
    // if(radar_sysid !=0 && radar_sysid != _follow_id){
    //     AP_Param::set_and_save_by_name("SBF_ID",radar_sysid);
    // }
    if(radar_sysid !=0 && radar_sysid != curr_sysid){
        AP_Param::set_and_save_by_name("SYSID_THISMAV",radar_sysid);
    }
    return SB_FOLLOW_OK;
}
uint8_t SB_Follow::sb_alter_diffalt(uint8_t sb_alter_diffalt)
{
    if(sb_alter_diffalt != _alt_diff){
         AP_Param::set_and_save_by_name("CHASE_DISTZ",sb_alter_diffalt);
    }
    
    return SB_FOLLOW_OK;
}
uint8_t SB_Follow:: sb_alter_xyoff(uint8_t _x_off,uint8_t _y_off)
{
    if(_x_off != _off_x || _y_off != _off_y){
        AP_Param::set_and_save_by_name("CHASE_DISTX",_x_off);
        AP_Param::set_and_save_by_name("CHASE_DISTY",_y_off);
    }
    
    return SB_FOLLOW_OK;
}
uint8_t SB_Follow::sb_alter_from_mode(uint8_t sb_alter_from_mode)
{
    if(sb_alter_from_mode != _from_mode){
        from_mode_old = _from_mode;
        AP_Param::set_and_save_by_name("CHASE_FORM",sb_alter_from_mode);
    }
    
    return SB_FOLLOW_OK;
}
uint8_t SB_Follow::sb_alter_filt_factor(uint8_t sb_alter_filt_factor)
{
    if(sb_alter_filt_factor != _filt_factor){
        AP_Param::set_and_save_by_name("CHASE_DISTRATE",sb_alter_filt_factor);
    }
    
    return SB_FOLLOW_OK;
}
uint8_t SB_Follow::sb_alter_min_alt(uint8_t sb_alter_min_alt)
{
    if(sb_alter_min_alt != _min_alt){
        AP_Param::set_and_save_by_name("CHASE_ALTMIN",sb_alter_min_alt);
    }
    
    return SB_FOLLOW_OK;
}
uint8_t SB_Follow::sb_alter_home_distance_diff(int16_t sb_alter_home_distance_diff)
{
    if(sb_alter_home_distance_diff != _home_distance_diff){
        AP_Param::set_and_save_by_name("CHASE_RNGMAX",sb_alter_home_distance_diff);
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
    static uint8_t error_num_type_lat = 0;;
    switch (error_num_type)
    {
    case SB_FOLLOW_OK:
        if(error_num_type_lat != error_num_type && error_num_type_lat != FORMATION_RECONNECT)
            gcs().send_text(MAV_SEVERITY_INFO,"SkyChase Ready | Set Lead/Wingman to start");
        break;
    case CURR_IS_HOST:
        // if(error_num_type_lat != error_num_type)
        //     gcs().send_text(MAV_SEVERITY_INFO,"CURR_IS_HOST");
        break;
    /****************错误********************/
    case CURR_POS_ERROR:
        gcs().send_text(MAV_SEVERITY_INFO,"SkyChase FAIL: GPS required | Check GPS");
        break;
    case LEADER_POS_ERROR:
        gcs().send_text(MAV_SEVERITY_INFO,"Wingman: Lead position frozen | Holding");
        break;
    case LEADER_FORMATION_BOARD_ERROR:
        gcs().send_text(MAV_SEVERITY_INFO,"Network not ready | Check antenna");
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
    case CURR_FORMATION_BOARD_ERROR:
        gcs().send_text(MAV_SEVERITY_INFO,"Module offline | Check connection");
        break;
    case LEADER_POS_TIMEOUT: // 长机目标位置超时
        gcs().send_text(MAV_SEVERITY_INFO,"Wingman: Lead data timeout | Return home");
        break;    
    case FORMATION_BOARD_TOOMUCH:
        gcs().send_text(MAV_SEVERITY_INFO,"FORMATION_BOARD_TOOMUCH");
        break;
    /****************警告********************/
    case ALT_HIGH:
        gcs().send_text(MAV_SEVERITY_INFO,"Wingman: Altitude limited — Min 120m");
        break;
    case ALT_MIN:
        gcs().send_text(MAV_SEVERITY_INFO,"Wingman: Altitude limited — Max 50m");
        break;
    case HOME_DIS_EXCEED:
        gcs().send_text(MAV_SEVERITY_INFO,"Wingman: Safety limit reached | Returning home");
        break;
    case FORMATION_RECONNECT:
        gcs().send_text(MAV_SEVERITY_INFO,"Wingman: Lead recovered | Resume following");
        break;
    case SET_RTL_MODE:
        gcs().send_text(MAV_SEVERITY_INFO,"Exit SkyChase | Switch to GUIDED to restart");
        break;
    default:
        break;
    }
    error_num_type_lat = error_num_type;
}


void SB_Follow::ekf_new_updata()
{
    // static uint32_t lat_time;
    // const AP_InertialSensor &ins = AP::ins();
    // const Compass &compass = AP::compass();
    // Vector3f accel_V = ins.get_accel();
    // Vector3f gyro_V = ins.get_gyro();
    // Vector3f mag_V = compass.get_field(1);
    // float accel[3],gyro[3],mag[3];

    // accel[0] = accel_V.x ;
    // accel[1] = accel_V.y ;
    // accel[2] = accel_V.z ;

    // gyro[0] = gyro_V.x;
    // gyro[1] = gyro_V.y;
    // gyro[2] = gyro_V.z;

    // mag[0] = mag_V.x;
    // mag[1] = mag_V.y;
    // mag[2] = mag_V.z;


    // ekf_predict(ekf, gyro, (AP_HAL::millis() - lat_time)*0.001);
    // ekf_update(ekf, accel);



    // float roll,pitch,yaw;
    // quat_to_euler_zyx(ekf.x,&roll,&pitch,&yaw); 
    
    // // 旋转补偿：  
    // float sx = -sinf(pitch)*mag[0] + cosf(pitch)*mag[2];
    // float sy =  cosf(roll)*mag[1] + sinf(roll)*(cosf(pitch)*mag[0] + sinf(pitch)*mag[2]);
    // float z_yaw = atan2f(-sy, sx);  // 得到磁航向

    // yawkf_update(&yawkf, z_yaw);
    // // float yaw_fused = yawkf.x[0];
    // // DBGF("accel %f %f %f",accel[0],accel[1],accel[2]);
    // // DBGF("roll %f pitch %f yaw %f",roll * RAD_TO_DEG,pitch * RAD_TO_DEG,yaw * RAD_TO_DEG);
    // Log_Write_EKF_data(AP_HAL::micros64(),pitch * RAD_TO_DEG, roll * RAD_TO_DEG, yaw * RAD_TO_DEG);
    // lat_time = AP_HAL::millis();
}
