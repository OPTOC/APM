#pragma one
#include <stdlib.h>
#include <AP_Math/AP_Math.h>

#define NX 7    // 状态维度：四元数(4) + 偏置(3)
#define NZ 3    // 观测维度：加速度三轴

// KF 状态维度
#define KF_N 2  // [yaw, bias]
#define KF_M 1  // 观测 yaw

typedef struct EKF_s {
    float x[NX];
    float P[NX][NX];
}EKF_t;

typedef struct {
    float x[KF_N];      // [yaw; bias]
    float P[KF_N][KF_N];
    float Q[KF_N][KF_N];
    float R;            // 标量观测噪声
    float F[KF_N][KF_N];
    float G[KF_N];      // 输入增益
    float H[KF_M][KF_N];
} YawKF_t;

void ekf_init(EKF_t &ekf);
void ekf_predict(EKF_t &ekf, const float *gyro, float dt);
void ekf_update(EKF_t &ekf, const float *acc);

void quat_to_euler_zyx(float q[4], float *roll, float *pitch, float *yaw);


void compute_magnetic_ref_NED(float decl_deg, float incl_deg, float m_ref[3]);

void yawkf_init(YawKF_t *kf, float dt);
void yawkf_update(YawKF_t *kf, float z_yaw) ;