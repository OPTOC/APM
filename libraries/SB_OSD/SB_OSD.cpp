#include "SB_OSD.h"
#include <SB_Follow/SB_Follow.h>

SB_OSD *SB_OSD::_singleton;

//准备参数  记得参数名字不能太长，有字符限制
const AP_Param::GroupInfo SB_OSD::var_info[] = {
   
    AP_GROUPINFO("_MODE", 1, SB_OSD, _mode, 3),
    
    AP_GROUPINFO("_COKE", 2, SB_OSD, coke,  0.00403),

    AP_GROUPINFO("_A_X", 3, SB_OSD, _a_x,  61),

    AP_GROUPINFO("_A_Y", 4, SB_OSD, _a_y,  0),

    AP_GROUPINFO("_A_Z", 5, SB_OSD, _a_z,  0),

    AP_GROUPINFO("_DIME", 6, SB_OSD, _dimension,  0.37037), 

    AP_GROUPINFO("_SCALE", 7, SB_OSD, _scale,  16.9), 

    AP_GROUPINFO("_YFIX", 8, SB_OSD, _yaw_fix,  0), 

    AP_GROUPINFO("SCRX", 9, SB_OSD, screen_x,  50), 

    AP_GROUPINFO("SCRY", 10, SB_OSD, screen_y,  19), 

    AP_GROUPINFO("OFFX", 11, SB_OSD, off_x,  0), 

    AP_GROUPINFO("OFFY", 12, SB_OSD, off_y,  0), 

    AP_GROUPEND
};

SB_OSD::SB_OSD()
{
    _singleton = this;
    AP_Param::setup_object_defaults(this, var_info); //设置参数
    Camera_OSD_init(); //OSD参数初始化
}
SB_OSD::~SB_OSD()
{
    
}

void SB_OSD::set_coordinate(Location& loc)
{
    loc.lat = (int32_t)(23.129101 * 1e7);
    loc.lng = (int32_t)(113.264401 * 1e7);
    loc.alt = 2000;
    MSL = -20;
}

//获取单例
namespace AP {
    SB_OSD *sb_osd()
    {
        return SB_OSD::get_singleton();
    }
}


void SB_OSD::Camera_OSD_init()
{
    //获取传感器大小
    Camera_parameter.Sensor_diagonal = _dimension * 2.54;
    //获取缩放比例的平方
    uint16_t scale_square_integer = static_cast<uint16_t>(_scale);
    uint16_t scale_square_fractional = (uint16_t)((_scale - scale_square_integer + 0.0001f) * 10);
    float scale_square = sqrtf(scale_square_integer *  scale_square_integer + scale_square_fractional * scale_square_fractional);
    //计算实际传感器像素尺寸
    Camera_parameter.Sensor_width = Camera_parameter.Sensor_diagonal * (scale_square_integer / scale_square) * 0.01;
    Camera_parameter.Sensor_high = Camera_parameter.Sensor_diagonal * (scale_square_fractional / scale_square) * 0.01;
    
    Camera_parameter.Osd_X_scale = screen_x;
    Camera_parameter.Osd_Y_scale = screen_y;

    Camera_parameter.X_scale =   Camera_parameter.Osd_X_scale / Camera_parameter.Sensor_width;
    Camera_parameter.Y_scale =  Camera_parameter.Osd_Y_scale / Camera_parameter.Sensor_high;
}
void SB_OSD::Screen_rotation(int8_t& x, int8_t& y,float angle)
{
    int8_t x_1 = x, y_1 = y;
    x = rint(x_1 * cosf((angle)) - y_1 * sinf((angle)));
    y = rint(x_1 * sinf((angle)) + y_1 * cosf((angle)));
}
void SB_OSD::draw_radar_dynamic(int8_t& x, int8_t& y,bool& flicker)
{
    //模式1的地图缩放比例
    float K = 0.054; 
    //区分正负
    int16_t angle_cd = wrap_180(target_bearing_yaw);
    
    //获取距离
    distance_share = target_loc.get_distance(curr_loc);
    
    //得出目标离自身相对坐标
    float z_distance = distance_share * sinf(M_PI_2 - radians(angle_cd));
    float x_distance = distance_share * cosf(M_PI_2 - radians(angle_cd)) + off_x;
    float y_distance = (- MSL - (float)(target_loc.alt) * 0.01) + off_y;

    //使用非线性函数去消除简单边沿图像畸变带来的影响
    float k_x = abs(_a_x * 0.00000001* (float)(angle_cd) * (float)(angle_cd));
    k_x = k_x > 0.003 ? 0.003 : k_x;
 
    float k_y = abs(_a_y * 0.00000001 * (y_distance) * (y_distance));
    k_y = k_y > 0.003 ? 0.003 : k_y;

    float k_z = abs(_a_y  * 10 / ((float)(distance_share)));
    k_z = k_z > 5 ? 5 : (k_z < 1 ? 1 : k_z);

    //得出目标在传感器上的相对坐标
    float x_Camera = ((coke - k_x) * x_distance) / (z_distance * k_z);          
    float y_Camera = ((coke - k_y) * y_distance) / (z_distance * k_z);  

    switch (_mode)
    {
        //雷达方式显示目标
        case RADAR_MODE:
            x = (int8_t)(x_distance * K );
            y = -(int8_t)(z_distance * K );
            x = x > 8 ? 8 : (x < -8 ? -8 : x) ;
            y = y > 8 ? 8 : (y < -8 ? -8 : y) ;
            break;
        case IMAGE_LOC_MODE_2:
            if(angle_cd > -90 && angle_cd < 90) //确定飞机所在位置
            {
                flicker = false;
                x = (int8_t)(rint(x_Camera * Camera_parameter.X_scale));   
                y = (int8_t)(rint(y_Camera * Camera_parameter.Y_scale * 0.48));  
            } else {
                flicker = true;
                x =   -1 * (int8_t)(rint((x_Camera) / fabsf(x_Camera) * Camera_parameter.Osd_X_scale * 0.5));
                y = -(int8_t)(rint(y_Camera * Camera_parameter.Y_scale * 0.48));  
            }
            
            Screen_rotation(x,y,-ahrs.get_roll()); //旋转屏幕
            
            y = y + ahrs.get_pitch() * 16.0f/(DEG_TO_RAD * 80); //俯仰跟随
            
            x = constrain_int16(x,-Camera_parameter.Osd_X_scale/2,Camera_parameter.Osd_X_scale/2);
            y = constrain_int16(y,-Camera_parameter.Osd_Y_scale/2,Camera_parameter.Osd_Y_scale/2);

            break;
        default :
            break;
    }
    // DBGF("radar_o: x:%d y:%d ",x,y);
    // DBGF("d:%f x:%f y%f z:%f",distance_share,x_distance,y_distance,z_distance);
#ifdef DEBUG_DRAW_DATA_OSD
    DBGF("radar_o: x:%d y:%d ",x,y);
    DBGF("taget d:%f x:%f y%f z:%f",distance_share,x_distance,y_distance,z_distance);
#endif
}
void SB_OSD::target_status_data_update()
{
     // int8_t error_num;
    static Location target_loc_old[2];  //旧的目标位置
    static int loc_old_count = 0;
#if DEBUG_OSD
    set_coordinate(curr_loc);
    target_loc = curr_loc;
    target_loc.offset_bearing(30.0f,100);
#else
    if(!ahrs.get_location(curr_loc))         //获取但前位置
    {
        error_num_type = CURR_POS_ERROR;
        return;
    }
    curr_home_loc = ahrs.get_home();        //获取当前home位置
    ahrs.get_relative_position_D_home(MSL); //获取离地高度
    static uint8_t id = 0;
    static uint32_t last_peer_change = 0;

    AP_Radar *ap_radar = AP_Radar::get_singleton();

    //定时获取ID
    if (AP_HAL::millis() - last_peer_change > 2000) {
        id = ap_radar->get_next_healthy_peer(id);
        last_peer_change = AP_HAL::millis();
    }

    //判断是否有数据，如果有则返回数据
    if (ap_radar->get_peer_healthy(id)){
        target_loc          = ap_radar->get_peer(id).location;
        target_speed        = (float)(ap_radar->get_peer(id).speed) * 0.01; //单位转换为m/s
        target_compass_yaw  = ap_radar->get_peer(id).heading * 0.1;         //单位转换为0 ~ 360
    }else{
        error_num_type  =  LEADER_FORMATION_BOARD_ERROR;
        return;
    }
#endif

    static uint16_t target_loc_error_count = 0;//计数是否读出数据异常

    if(target_loc.lat == target_loc_old[1].lat && target_loc.lng == target_loc_old[1].lng) {
        target_loc_error_count++;
        if(target_loc_error_count > 10){
            error_num_type = LEADER_FORMATION_BOARD_ERROR;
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

    target_bearing_yaw = wrap_360_cd(curr_loc.get_bearing_to(target_loc) - ahrs.yaw_sensor + _yaw_fix * 100 ) * 0.01; 

    target_turn_yaw = wrap_360_cd(target_gps_yaw * 100 - ahrs.yaw_sensor);
#ifdef DEBUG_TARGET_DATA_OSD
#if DEBUG_SIM_GPS
    DBGF("target_loc: %d %d %d", target_loc.lat, target_loc.lng, target_loc.alt);
#else
    DBGF("target_loc: %ld %ld %ld", target_loc.lat, target_loc.lng, target_loc.alt);
    DBGF("target_loc: %ld %ld %ld", curr_loc.lat, curr_loc.lng, curr_loc.alt);
#endif
    DBGF("s: %f cy: %d gy:%d by:%d ccy:%ld", target_speed, target_compass_yaw, target_gps_yaw,target_bearing_yaw,curr_loc.get_bearing_to(target_loc));
#endif 
}