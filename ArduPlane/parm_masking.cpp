#include "Plane.h"

typedef struct 
{
    float rll_pid_p;
    float rll_pid_i;
    float rll_pid_d;
    float ptch_pid_p;
}name_def_parm_t;

name_def_parm_t name_def_parm = {
    .rll_pid_p = 0.12f,
    .rll_pid_i = 0.04f,
    .rll_pid_d = 0.003f,
    .ptch_pid_p = 0.15f,
};
void Plane::parm_masking_init()
{
    AP_Param::set_and_save_by_name("RLL_RATE_P",name_def_parm.rll_pid_p);
    AP_Param::set_and_save_by_name("RLL_RATE_I",name_def_parm.rll_pid_i);
    AP_Param::set_and_save_by_name("RLL_RATE_D",name_def_parm.rll_pid_d);
    AP_Param::set_and_save_by_name("PTCH_RATE_P",name_def_parm.ptch_pid_p);
}
