#include "AP_Param.h"
#include <string.h>

// 参数掩码名称数组
static const char* param_mask_name[] = {
    "RLL",
    "RLL_RATE_",
    "PTCH",
    "ACRO_ROLL_RATE",
    "ACRO_PITCH_RATE",
    "ACRO_YAW_RATE",
    "MAN_EXPO_ROLL",
    "MAN_EXPO_PITCH",
    "MAN_EXPO_RUDDER",
    "ROLL_LIMIT_DEG",
    "YAW",
    "KFF_RDDRMIX",
    "KFF_THR2PTCH",
    "RUDD_DT_GAIN",
    "RUDDER_ONLY",
    "TRIM_THROTTLE",
    "THR_MAX",
    "THR_MIN",
};

// 跟踪数组中剩余的参数数量
static uint8_t param_mask_count = sizeof(param_mask_name) / sizeof(char*);

/**
 * 检查参数名是否在掩码数组中
 * 如果找到，则从数组中移除该参数（剥离）
 *
 * @param name 要检查的参数名
 * @return true-参数在掩码中，false-参数不在掩码中
 */
bool coyi_param_masking_init(const char* name)
{
    // 遍历当前有效的参数数组
    for (uint8_t i = 0; i < param_mask_count; i++) {
        if (strcmp(name, param_mask_name[i]) == 0) {
            // 找到匹配的参数，从数组中移除（剥离）

            // 将后面的元素前移覆盖当前位置
            for (uint8_t j = i; j < param_mask_count - 1; j++) {
                param_mask_name[j] = param_mask_name[j + 1];
            }

            // 减少数组计数
            param_mask_count--;

            // 将最后一个位置设置为nullptr
            param_mask_name[param_mask_count] = nullptr;

            // 返回true表示找到了该参数
            return true;
        }
    }

    // 没有找到匹配的参数
    return false;
}
