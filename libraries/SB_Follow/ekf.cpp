// // ekf_attitude_fixed.cpp

// #include "ekf.h"

// // 过程噪声协方差 Q
// static const float Q[NX][NX] = {
//     {0.0000038F, 0,    0,    0},
//     {0,    0.0000038F, 0,    0},
//     {0,    0,    0.0000038F, 0},
//     {0,    0,    0,    0.0000038F}
// };
// // 观测噪声协方差 R
// static const float R[NZ][NZ] = {
//     {0.00051f, 0,     0},
//     {0,    0.00051f,  0},
//     {0,    0,     0.00051f}
// };

// // 【工具】矩阵乘法：C = A * B
// // A: m×n, B: n×p, C: m×p
// static void mat_mul(int m, int n, int p,
//                     const float *A,  // 长度 m*n
//                     const float *B,  // 长度 n*p
//                     float *C)        // 长度 m*p
// {
//     // C[i*p + j] = Σ_k A[i*n + k] * B[k*p + j]
//     for (int i = 0; i < m; i++) {
//         for (int j = 0; j < p; j++) {
//             float sum = 0.0;
//             for (int k = 0; k < n; k++) {
//                 sum += A[i * n + k] * B[k * p + j];
//             }
//             C[i * p + j] = sum;
//         }
//     }
// }

// // 【工具】矩阵加法 C = A + B (m×n)
// // static void mat_add(int m, int n,
// //                     const float *A,
// //                     const float *B,
// //                     float *C)
// // {
// //     for (int i = 0; i < m*n; i++) {
// //         C[i] = A[i] + B[i];
// //     }
// // }

// // 【工具】矩阵减法 C = A - B (m×n)
// // static void mat_sub(int m, int n,
// //                     const float *A,
// //                     const float *B,
// //                     float *C)
// // {
// //     for (int i = 0; i < m*n; i++) {
// //         C[i] = A[i] - B[i];
// //     }
// // }

// // 【工具】矩阵转置: At[j*m + i] = A[i*n + j]
// static void mat_transpose(int m, int n,
//                           const float *A,
//                           float *At)
// {
//     for (int i = 0; i < m; i++) {
//         for (int j = 0; j < n; j++) {
//             At[j * m + i] = A[i * n + j];
//         }
//     }
// }

// // 【工具】求 3×3 矩阵逆 Ainv = A^{-1}
// static bool mat_inv3(const float *A, float *Ainv) {
//     // A is length 9, row-major
//     float det =
//         A[0]*(A[4]*A[8] - A[5]*A[7]) -
//         A[1]*(A[3]*A[8] - A[5]*A[6]) +
//         A[2]*(A[3]*A[7] - A[4]*A[6]);
//     if (fabsf(det) < 1e-12) return false;
//     float invDet = 1.0 / det;
//     // cofactor matrix transposed
//     Ainv[0] =  (A[4]*A[8] - A[5]*A[7]) * invDet;
//     Ainv[1] = -(A[1]*A[8] - A[2]*A[7]) * invDet;
//     Ainv[2] =  (A[1]*A[5] - A[2]*A[4]) * invDet;
//     Ainv[3] = -(A[3]*A[8] - A[5]*A[6]) * invDet;
//     Ainv[4] =  (A[0]*A[8] - A[2]*A[6]) * invDet;
//     Ainv[5] = -(A[0]*A[5] - A[2]*A[3]) * invDet;
//     Ainv[6] =  (A[3]*A[7] - A[4]*A[6]) * invDet;
//     Ainv[7] = -(A[0]*A[7] - A[1]*A[6]) * invDet;
//     Ainv[8] =  (A[0]*A[4] - A[1]*A[3]) * invDet;
//     return true;
// }

// // 四元数乘法 q_out = q ⊗ p
// // static void quat_mul(const float *q, const float *p, float *q_out) {
// //     q_out[0] = q[0]*p[0] - q[1]*p[1] - q[2]*p[2] - q[3]*p[3];
// //     q_out[1] = q[0]*p[1] + q[1]*p[0] + q[2]*p[3] - q[3]*p[2];
// //     q_out[2] = q[0]*p[2] - q[1]*p[3] + q[2]*p[0] + q[3]*p[1];
// //     q_out[3] = q[0]*p[3] + q[1]*p[2] - q[2]*p[1] + q[3]*p[0];
// // }

// // 四元数归一化
// static void quat_normalize(float *q) {
//     float n = sqrtF(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
//     for (int i = 0; i < 4; i++) q[i] /= n;
// }

// // --------- EKF 核心实现 ---------

// // 初始化
// void ekf_init(EKF_t &ekf) {
//     memset(&ekf, 0, sizeof(EKF_t));
//     ekf.x[0] = 1.0;  // 单位四元数
//     for (int i = 0; i < NX; i++) {
//         ekf.P[i][i] = 1e-3;
//     }
// }

// // 预测步骤
// void ekf_predict(EKF_t &ekf, const float *gyro, float dt) {
//     // 1. 剔除偏置
//     float wx = gyro[0] - ekf.x[4],
//            wy = gyro[1] - ekf.x[5],
//            wz = gyro[2] - ekf.x[6];

//     // 2. 更新四元数
//     float Ω[16] = {
//          0,  -wx, -wy, -wz,
//         wx,   0,   wz, -wy,
//         wy,  -wz,  0,   wx,
//         wz,   wy, -wx,   0
//     };
//     float dq[4] = {0};
//     for (int i = 0; i < 4; i++) {
//         for (int j = 0; j < 4; j++) {
//             dq[i] += 0.5 * Ω[i*4 + j] * ekf.x[j] * dt;
//         }
//         ekf.x[i] += dq[i];
//     }
//     quat_normalize(ekf.x);
//     //状态转移函数矩阵
//     /*
//     A = [   0,      -1/2*wxq1,  -1/2*wxq2,  -1/2*wxq3,  0,  0,  0;
//           1/2*wxq1,     0,      1/2*wzq3,   -1/2*wzq2,  0,  0,  0;
//           1/2*wxq2, -1/2*wzq3,      0,      1/2*wxq1,   0,  0,  0;
//           1/2*wxq3, 1/2*wzq2,   -1/2*wxq1,      0,      0,  0,  0;
//             0,          0,          0,          0,      0,  0,  0;
//             0,          0,          0,          0,      0,  0,  0;
//             0,          0,          0,          0,      0,  0,  0;  ]  
//     */
//    //雅可比矩阵
//    /*
   
//    */
//     // 3. 构造雅可比 F = I + dt * ∂f/∂x
//     float F[NX*NX] = {0};
//     // I
//     for (int i = 0; i < NX; i++) F[i*NX + i] = 1.0;
//     // ∂f_q/∂q = 0.5*Ω*dt
//     for (int i = 0; i < 4; i++) {
//         for (int j = 0; j < 4; j++) {
//             F[i*NX + j] += 0.5 * Ω[i*4 + j] * dt;
//         }
//     }
//     // bias 部分
//     for (int i = 0; i < 3; i++) {
        
//     }
//     // 4. P = F*P*Fᵀ + Q
//     float tmp1[NX*NX], Ft[NX*NX];
//     mat_mul(NX, NX, NX, F, &ekf.P[0][0], tmp1);
//     mat_transpose(NX, NX, F, Ft);
//     mat_mul(NX, NX, NX, tmp1, Ft, &ekf.P[0][0]);
//     // + Q
//     for (int i = 0; i < NX; i++)
//         for (int j = 0; j < NX; j++)
//             ekf.P[i][j] += Q[i][j];
// }

// // 更新步骤
// void ekf_update(EKF_t &ekf, const float *acc) {
//     // 1. 归一化加速度
//     float norm = sqrtF(acc[0]*acc[0] + acc[1]*acc[1] + acc[2]*acc[2]);
//     float z[NZ] = { acc[0]/norm, acc[1]/norm, acc[2]/norm };

//     // 2. 预测测量 h(x)
//     float q0=ekf.x[0], q1=ekf.x[1], q2=ekf.x[2], q3=ekf.x[3];
//     // 重力分量[0,0,1]
//     // float hx[NZ] = {
//     //     2*(q1*q3 - q0*q2),
//     //     2*(q2*q3 + q0*q1),
//     //     (q0*q0 - q1*q1 - q2*q2 + q3*q3)
//     // };
//     // 重力分量[0,0,-1]
//     float hx[NZ] = {
//         -2*(q1*q3 - q0*q2),
//         -2*(q2*q3 + q0*q1),
//         -(q0*q0 - q1*q1 - q2*q2 + q3*q3)
//     };

//     // 3. 残差 r = z - h 
//     float r[NZ];
//     for (int i = 0; i < NZ; i++) r[i] = z[i] - hx[i];

//     // 4. 观测雅可比 H (3×7)
//     // 重力分量[0,0,1]
//     // float H[NZ*NX] = {
//     //     -2*q2,  2*q3, -2*q0,  2*q1, 0,0,0,
//     //      2*q1,  2*q0,  2*q3,  2*q2, 0,0,0,
//     //         0, -4*q1, -4*q2,     0, 0,0,0
//     // };
//     // 重力分量[0,0,-1]
//     float H[NZ*NX] = {
//         2*q2,   -2*q3,   2*q0,  -2*q1, 0,0,0,
//         -2*q1,  -2*q0,  -2*q3,  -2*q2, 0,0,0,
//         -2*q0,  2*91,   2*q2,   -2*q3, 0,0,0
//     };

//     // 5. S = H*P*Hᵀ + R  (3×3)
//     float P_ht[NX*NZ], S[NZ*NZ];
//     mat_transpose(NZ, NX, H, /*Hᵀ*/ P_ht);      // reuse buffer for Hᵀ
//     mat_mul(NX, NX, NZ, &ekf.P[0][0], P_ht, P_ht);  // P*Hᵀ -> P_ht
//     mat_mul(NZ, NX, NZ, H, P_ht, S);               // H*(P*Hᵀ)

//     for (int row = 0; row < NZ; row++) {
//         for (int col = 0; col < NZ; col++) {
//             S[row*NZ + col] += R[row][col];
//         }
//     }

//     // 6. K = P*Hᵀ * S⁻¹  (7×3)
//     float S_inv[NZ*NZ];
//     if (!mat_inv3(S, S_inv)) return;
//     float K[NX*NZ];
//     mat_mul(NX, NZ, NZ, P_ht, S_inv, K);

//     // 7. 更新状态 x = x + K * r
//     for (int i = 0; i < NX; i++) {
//         float sum = 0;
//         for (int j = 0; j < NZ; j++) {
//             sum += K[i*NZ + j] * r[j];
//         }
//         ekf.x[i] += sum;
//     }
//     quat_normalize(ekf.x);

//     // 8. P = (I - K*H) * P
//     float KH[NX*NX], I_KH[NX*NX], newP[NX*NX];
//     mat_mul(NX, NZ, NX, K, H, KH);
//     for (int i = 0; i < NX; i++){
//         for (int j = 0; j < NX; j++){
//             I_KH[i*NX + j] = (i==j?1.0:0.0) - KH[i*NX + j];
//         }
//     }
//     mat_mul(NX, NX, NX, I_KH, &ekf.P[0][0], newP);
//     // 写回 P
//     memcpy(&ekf.P[0][0], newP, sizeof(newP));
// }

// void compute_magnetic_ref_NED(float decl_deg, float incl_deg, float m_ref[3]) {
//     // 1. 度转弧度
//     float decl_rad = decl_deg * (M_PI / 180.0f);
//     float incl_rad = incl_deg * (M_PI / 180.0f);
//     // 2. 计算 cos(I), sin(I)
//     float cosI = cosf(incl_rad);
//     float sinI = sinf(incl_rad);
//     // 3. 计算 cos(D), sin(D)
//     float cosD = cosf(decl_rad);
//     float sinD = sinf(decl_rad);
//     // 4. NED 分量
//     m_ref[0] = cosI * cosD;  // North 分量
//     m_ref[1] = cosI * sinD;  // East  分量
//     m_ref[2] = sinI;         // Down  分量 (正表示向下)
//     // （此向量理论上已归一化；如需再归一化，可加下面代码）
//     /*
//     float norm = sqrtf(m_ref[0]*m_ref[0] + m_ref[1]*m_ref[1] + m_ref[2]*m_ref[2]);
//     if (norm > 1e-6f) {
//         m_ref[0] /= norm;
//         m_ref[1] /= norm;
//         m_ref[2] /= norm;
//     }
//     */
// }



// // 初始化 KF
// void yawkf_init(YawKF_t *kf, float dt) {
//     // 初始状态
//     kf->x[0] = 0;    // yaw 初始为 0
//     kf->x[1] = 0;    // bias 初始为 0

//     // 初始协方差 P
//     kf->P[0][0] = 1e-2; kf->P[0][1] = 0;
//     kf->P[1][0] = 0;    kf->P[1][1] = 1e-4;

//     // 过程噪声 Q
//     kf->Q[0][0] = 1e-4; kf->Q[0][1] = 0;
//     kf->Q[1][0] = 0;    kf->Q[1][1] = 1e-6;

//     // 观测噪声 R (方差)
//     kf->R = 1e-2f;

//     // 状态转移 F 和增益 G
//     // F = [1, -dt; 0, 1], G=[dt; 0]
//     kf->F[0][0] = 1; kf->F[0][1] = -dt;
//     kf->F[1][0] = 0; kf->F[1][1] = 1;
//     kf->G[0] = dt;  kf->G[1] = 0;

//     // 观测矩阵 H = [1, 0]
//     kf->H[0][0] = 1; kf->H[0][1] = 0;
// }

// // 预测步骤
// void yawkf_predict(YawKF_t *kf, float omega_z) {
//     // x = F*x + G*omega_z
//     float x0 = kf->F[0][0]*kf->x[0] + kf->F[0][1]*kf->x[1] + kf->G[0]*omega_z;
//     float x1 = kf->F[1][0]*kf->x[0] + kf->F[1][1]*kf->x[1] + kf->G[1]*omega_z;
//     kf->x[0] = x0;
//     kf->x[1] = x1;

//     // P = F*P*F' + Q
//     float P00 = kf->F[0][0]*kf->P[0][0] + kf->F[0][1]*kf->P[1][0];
//     float P01 = kf->F[0][0]*kf->P[0][1] + kf->F[0][1]*kf->P[1][1];
//     float P10 = kf->F[1][0]*kf->P[0][0] + kf->F[1][1]*kf->P[1][0];
//     float P11 = kf->F[1][0]*kf->P[0][1] + kf->F[1][1]*kf->P[1][1];

//     float P00n = P00*kf->F[0][0] + P01*kf->F[0][1] + kf->Q[0][0];
//     float P01n = P00*kf->F[1][0] + P01*kf->F[1][1] + kf->Q[0][1];
//     float P10n = P10*kf->F[0][0] + P11*kf->F[0][1] + kf->Q[1][0];
//     float P11n = P10*kf->F[1][0] + P11*kf->F[1][1] + kf->Q[1][1];

//     kf->P[0][0] = P00n;
//     kf->P[0][1] = P01n;
//     kf->P[1][0] = P10n;
//     kf->P[1][1] = P11n;
// }

// // 更新步骤（使用磁力计算出的 z_yaw）
// void yawkf_update(YawKF_t *kf, float z_yaw) {
//     // 1. 计算 S = H P H' + R  (标量)
//     // H = [1 0], P = [[P00,P01],[P10,P11]]
//     float PHt0 = kf->P[0][0]*kf->H[0][0] + kf->P[0][1]*kf->H[0][1]; // = P00
//     // float PHt1 = P10; but not used since H only first column
//     float S = PHt0 * kf->H[0][0] + kf->R;  // = P00 + R

//     // 2. 卡尔曼增益 K = P H' S^{-1}  (2×1)
//     float K0 = PHt0 / S; // P00 / S
//     float K1 = (kf->P[1][0]*kf->H[0][0]) / S; // P10 / S

//     // 3. 更新状态 x += K * (z - H x)
//     float y = z_yaw - (kf->H[0][0]*kf->x[0] + kf->H[0][1]*kf->x[1]); // = z - x0
//     kf->x[0] += K0 * y;
//     kf->x[1] += K1 * y;

//     // 4. 更新协方差 P = (I - K H) P
//     // (I - K H) = [[1-K0, -K0*0],[ -K1, 1-K1*0]] = [[1-K0,0],[-K1,1]]
//     float P00 = (1 - K0)*kf->P[0][0];
//     float P01 = (1 - K0)*kf->P[0][1];
//     float P10 = -K1 * kf->P[0][0] + kf->P[1][0];
//     float P11 = -K1 * kf->P[0][1] + kf->P[1][1];

//     kf->P[0][0] = P00;
//     kf->P[0][1] = P01;
//     kf->P[1][0] = P10;
//     kf->P[1][1] = P11;
// }
// //四元数转欧拉角，旋转方向Z-Y-X
// void quat_to_euler_zyx(float q[4], float *roll, float *pitch, float *yaw)
// {
//     float w = q[0];
//     float x = q[1];
//     float y = q[2];
//     float z = q[3];

//     // Roll (x-axis rotation)
//     *roll = atan2F(2.0 * (w * x + y * z),
//                   1.0 - 2.0 * (x * x + y * y));

//     // Pitch (y-axis rotation)
//     float sinp = 2.0 * (w * y - z * x);
//     if (fabsF(sinp) >= 1)
//         *pitch = copysign(M_PI / 2, sinp); // use 90 degrees if out of range
//     else
//         *pitch = asinF(sinp);

//     // Yaw (z-axis rotation)
//     *yaw = atan2F(2.0 * (w * z + x * y),
//                  1.0 - 2.0 * (y * y + z * z));
// }



// // // ---------- 示例调用 ----------
// // int main() {
// //     EKF_t ekf;
// //     ekf_init(ekf);

// //     // TODO: 替换为真实传感器数据
// //     float gyro[5][3] = {{0}};
// //     float acc [5][3] = {{0}};
// //     float dt = 0.01;

// //     for (int i = 0; i < 5; i++) {
// //         ekf_predict(ekf, gyro[i], dt);
// //         ekf_update(ekf, acc[i]);
// //         printf("q = [%.3f, %.3f, %.3f, %.3f]\n",
// //                ekf.x[0], ekf.x[1], ekf.x[2], ekf.x[3]);
// //     }
// //     return 0;
// // }
