#ifndef ARM_DH_PARAMS_H
#define ARM_DH_PARAMS_H

/*
 * Craig 改进 DH：Rx(alpha) Tx(a) Rz(q_urdf + theta0) Tz(d)。长度 m，角 rad，质量 kg。
 * 来源：new_matlab/new_arm/new_arm_dh_table.m、robot.urdf、new_arm_calibration.mat。
 * J1 保留 CAD 初值；J2~J7 使用旧几何补偿拟合出的 balanced_equivalent 参数。
 * 拟合参数是等效数学参数，不代表实测质量/质心；实际连杆、电机和装配质量仍需辨识。
 * COM 已从 URDF link frame 转到各节旋转后的 DH frame；禁止直接填原 URDF xyz。
 * 静态重力仅用质量与质心，不使用转动惯量、速度或加速度项。
 * q_urdf = URDF_ZERO + JOINT_TO_URDF_DIR * joint_angle_rad；与发送 TX 宏完全独立。
 */
#define ARM_DH_GRAVITY_X_M_S2       0.0f
#define ARM_DH_GRAVITY_Y_M_S2       0.0f
#define ARM_DH_GRAVITY_Z_M_S2       9.81f /* URDF 基座系，显示挂载 Rx(pi) 后对应世界 -Z。 */
#define ARM_DH_GRAVITY_SCALE        1.0f  /* 仅允许 [0,1]；0=只计算观察，仍保留现有阻尼。 */

/* J1 / link_002：COM 为本节 DH 坐标系坐标。 */
#define ARM_DH_J1_ALPHA_RAD         0.0f
#define ARM_DH_J1_A_M               0.0f
#define ARM_DH_J1_THETA_ZERO_RAD    -2.6179938736f
#define ARM_DH_J1_D_M               -0.0915100009f
#define ARM_DH_J1_URDF_ZERO_RAD     -0.5569f
#define ARM_DH_J1_JOINT_TO_URDF_DIR -1.0f
#define ARM_DH_J1_MASS_KG           0.34034941f
#define ARM_DH_J1_COM_X_M           0.014983494724f
#define ARM_DH_J1_COM_Y_M           -0.000458027926f
#define ARM_DH_J1_COM_Z_M           0.0195218069f

/* J2 / link_003：COM 为本节 DH 坐标系坐标。 */
#define ARM_DH_J2_ALPHA_RAD         1.5707963f
#define ARM_DH_J2_A_M               0.0266676218f
#define ARM_DH_J2_THETA_ZERO_RAD    3.0588024037f
#define ARM_DH_J2_D_M               0.0348f
#define ARM_DH_J2_URDF_ZERO_RAD     1.65077f
#define ARM_DH_J2_JOINT_TO_URDF_DIR -1.0f
#define ARM_DH_J2_MASS_KG           0.28557706f
#define ARM_DH_J2_COM_X_M           0.160535400761f
#define ARM_DH_J2_COM_Y_M           0.080725514134f
#define ARM_DH_J2_COM_Z_M           -0.000521718191f

/* J3 / link_004：COM 为本节 DH 坐标系坐标。 */
#define ARM_DH_J3_ALPHA_RAD         0.0f
#define ARM_DH_J3_A_M               0.2040000018f
#define ARM_DH_J3_THETA_ZERO_RAD    1.4952438278f
#define ARM_DH_J3_D_M               -0.0457999996f
#define ARM_DH_J3_URDF_ZERO_RAD     0.086f
#define ARM_DH_J3_JOINT_TO_URDF_DIR -1.0f
#define ARM_DH_J3_MASS_KG           0.47612051f
#define ARM_DH_J3_COM_X_M           -0.040484153024f
#define ARM_DH_J3_COM_Y_M           -0.055721184547f
#define ARM_DH_J3_COM_Z_M           -0.000214329158f

/* J4 / link_005：COM 为本节 DH 坐标系坐标。 */
#define ARM_DH_J4_ALPHA_RAD         -1.5707963197f
#define ARM_DH_J4_A_M               0.0000000034f
#define ARM_DH_J4_THETA_ZERO_RAD    0.2774608697f
#define ARM_DH_J4_D_M               -0.1218000008f
#define ARM_DH_J4_URDF_ZERO_RAD     -0.31717f
#define ARM_DH_J4_JOINT_TO_URDF_DIR -1.0f
#define ARM_DH_J4_MASS_KG           0.32030245f
#define ARM_DH_J4_COM_X_M           -0.000293025742f
#define ARM_DH_J4_COM_Y_M           0.016335635609f
#define ARM_DH_J4_COM_Z_M           -0.012040600840f

/* J5 / link_006：COM 为本节 DH 坐标系坐标。 */
#define ARM_DH_J5_ALPHA_RAD         -1.5707963188f
#define ARM_DH_J5_A_M               0.0000000004f
#define ARM_DH_J5_THETA_ZERO_RAD    1.7253101687f
#define ARM_DH_J5_D_M               0.0403999998f
#define ARM_DH_J5_URDF_ZERO_RAD     -0.15131f
#define ARM_DH_J5_JOINT_TO_URDF_DIR -1.0f
#define ARM_DH_J5_MASS_KG           0.38187281f
#define ARM_DH_J5_COM_X_M           0.047084885541f
#define ARM_DH_J5_COM_Y_M           -0.008225841580f
#define ARM_DH_J5_COM_Z_M           0.001203926656f

/*
 * J6 / link_007：COM 为本节旋转后 DH frame 中的质心，单位 m。
 * J6 保持力矩同时包含本节、J7/link_008 和额外负载的作用，不能只调 J6 质量。
 * 本节与 J7 轴向安装偏置会在递推中自动参与；不要改方向或零点来调补偿大小。
 * 仅降低 J6 实际输出可用 arm_def.h 的 ARM_J6_GRAVITY_OUTPUT_SCALE；
 * 改 MASS/COM 会同时改变所有上游关节的理论重力矩。当前为等效拟合参数，非实测质量/质心。
 */
#define ARM_DH_J6_ALPHA_RAD         3.141592612f
#define ARM_DH_J6_A_M               0.0935000003f
#define ARM_DH_J6_THETA_ZERO_RAD    1.6782081752f
#define ARM_DH_J6_D_M               0.0909999993f
#define ARM_DH_J6_URDF_ZERO_RAD     -0.10472f
#define ARM_DH_J6_JOINT_TO_URDF_DIR 1.0f
#define ARM_DH_J6_MASS_KG           0.30250752f
#define ARM_DH_J6_COM_X_M           -0.000454580283f
#define ARM_DH_J6_COM_Y_M           0.016044198319f
#define ARM_DH_J6_COM_Z_M           -0.021842709299f

/* J7 / link_008：COM 为本节 DH 坐标系坐标。 */
#define ARM_DH_J7_ALPHA_RAD         -1.5707963115f
#define ARM_DH_J7_A_M               0.0000000011f
#define ARM_DH_J7_THETA_ZERO_RAD    0.0f
#define ARM_DH_J7_D_M               0.0f
#define ARM_DH_J7_URDF_ZERO_RAD     -0.56549f
#define ARM_DH_J7_JOINT_TO_URDF_DIR -1.0f
#define ARM_DH_J7_MASS_KG           0.24394001f
#define ARM_DH_J7_COM_X_M           -0.000145488401f
#define ARM_DH_J7_COM_Y_M           0.000406487155f
#define ARM_DH_J7_COM_Z_M           -0.019539254941f

/* 可选新增末端负载：质量 kg、质心坐标 m，均相对于 DH7；不包含 link_008 自重。 */
#define ARM_DH_PAYLOAD_MASS_KG      0.0f
#define ARM_DH_PAYLOAD_COM_X_M      0.0f
#define ARM_DH_PAYLOAD_COM_Y_M      0.0f
#define ARM_DH_PAYLOAD_COM_Z_M      0.0f

#endif /* ARM_DH_PARAMS_H */
