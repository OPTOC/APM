
// #pragma once
// #include <stdlib.h>
// #include <string.h>
// #include <math.h>
// #include <AP_Math/AP_Math.h>

// #define NX 7    // 状态维度：四元数(4) + 偏置(3)
// #define NZ 3    // 观测维度：加速度三轴

// // KF 状态维度
// #define KF_N 2  // [yaw, bias]
// #define KF_M 1  // 观测 yaw

// typedef struct EKF_s {
//     float x[NX];        // [q0, q1, q2, q3, bgx, bgy, bgz]
//     float P[NX][NX];    // 协方差
// } EKF_t;

// typedef struct {
//     float x[KF_N];
//     float P[KF_N][KF_N];
//     float Q[KF_N][KF_N];
//     float R;
//     float F[KF_N][KF_N];
//     float G[KF_N];
//     float H[KF_M][KF_N];
// } YawKF_t;

// // EKF 主流程
// void ekf_init(EKF_t &ekf);
// void ekf_predict(EKF_t &ekf, const float *gyro, float dt);
// void ekf_update(EKF_t &ekf, const float *acc);

// // 辅助函数
// void quat_to_euler_zyx(float q[4], float *roll, float *pitch, float *yaw);
// void compute_magnetic_ref_NED(float decl_deg, float incl_deg, float m_ref[3]);

// // Yaw-only KF
// void yawkf_init(YawKF_t *kf, float dt);
// void yawkf_predict(YawKF_t *kf, float omega_z);
// void yawkf_update(YawKF_t *kf, float z_yaw);
