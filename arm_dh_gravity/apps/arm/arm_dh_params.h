#ifndef ARM_DH_PARAMS_H
#define ARM_DH_PARAMS_H

/*
 * Craig 改进 DH：Rx(alpha) Tx(a) Rz(q_urdf + theta0) Tz(d)。长度 m，角 rad，质量 kg。
 * 来源：new_matlab/new_arm/new_arm_dh_table.m、robot.urdf、new_arm_calibration.mat。
 * 质量/质心仅为 CAD 初值，未包含全部真实电机与装配质量，必须后续辨识。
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
#define ARM_DH_J2_COM_X_M           0.145002721615f
#define ARM_DH_J2_COM_Y_M           -0.000022307064f
#define ARM_DH_J2_COM_Z_M           -0.000521718191f

/* J3 / link_004：COM 为本节 DH 坐标系坐标。 */
#define ARM_DH_J3_ALPHA_RAD         0.0f
#define ARM_DH_J3_A_M               0.2040000018f
#define ARM_DH_J3_THETA_ZERO_RAD    1.4952438278f
#define ARM_DH_J3_D_M               -0.0457999996f
#define ARM_DH_J3_URDF_ZERO_RAD     0.086f
#define ARM_DH_J3_JOINT_TO_URDF_DIR -1.0f
#define ARM_DH_J3_MASS_KG           0.38563068f
#define ARM_DH_J3_COM_X_M           0.000630218772f
#define ARM_DH_J3_COM_Y_M           -0.056301311672f
#define ARM_DH_J3_COM_Z_M           -0.00026462238f

/* J4 / link_005：COM 为本节 DH 坐标系坐标。 */
#define ARM_DH_J4_ALPHA_RAD         -1.5707963197f
#define ARM_DH_J4_A_M               0.0000000034f
#define ARM_DH_J4_THETA_ZERO_RAD    0.2774608697f
#define ARM_DH_J4_D_M               -0.1218000008f
#define ARM_DH_J4_URDF_ZERO_RAD     -0.31717f
#define ARM_DH_J4_JOINT_TO_URDF_DIR -1.0f
#define ARM_DH_J4_MASS_KG           0.17112345f
#define ARM_DH_J4_COM_X_M           0.000616029849f
#define ARM_DH_J4_COM_Y_M           0.001764090172f
#define ARM_DH_J4_COM_Z_M           0.005620812389f

/* J5 / link_006：COM 为本节 DH 坐标系坐标。 */
#define ARM_DH_J5_ALPHA_RAD         -1.5707963188f
#define ARM_DH_J5_A_M               0.0000000004f
#define ARM_DH_J5_THETA_ZERO_RAD    1.7253101687f
#define ARM_DH_J5_D_M               0.0403999998f
#define ARM_DH_J5_URDF_ZERO_RAD     -0.15131f
#define ARM_DH_J5_JOINT_TO_URDF_DIR -1.0f
#define ARM_DH_J5_MASS_KG           0.21277473f
#define ARM_DH_J5_COM_X_M           0.071217096419f
#define ARM_DH_J5_COM_Y_M           -0.000076821224f
#define ARM_DH_J5_COM_Z_M           -0.021011518079f

/*
 * J6 / link_007：COM 为本节旋转后 DH frame 中的质心，单位 m。
 * J6 保持力矩同时包含本节、J7/link_008 和额外负载的作用，不能只调 J6 质量。
 * 本节与 J7 轴向安装偏置会在递推中自动参与；不要改方向或零点来调补偿大小。
 * 仅降低 J6 实际输出可用 arm_def.h 的 ARM_J6_GRAVITY_OUTPUT_SCALE；
 * 改 MASS/COM 会同时改变所有上游关节的理论重力矩。参数仍为 CAD 初值。
 */
#define ARM_DH_J6_ALPHA_RAD         3.141592612f
#define ARM_DH_J6_A_M               0.0935000003f
#define ARM_DH_J6_THETA_ZERO_RAD    1.6782081752f
#define ARM_DH_J6_D_M               0.0909999993f
#define ARM_DH_J6_URDF_ZERO_RAD     -0.10472f
#define ARM_DH_J6_JOINT_TO_URDF_DIR 1.0f
#define ARM_DH_J6_MASS_KG           0.15184198f
#define ARM_DH_J6_COM_X_M           -0.004670000949f
#define ARM_DH_J6_COM_Y_M           0.022336891733f
#define ARM_DH_J6_COM_Z_M           -0.011045146632f

/* J7 / link_008：COM 为本节 DH 坐标系坐标。 */
#define ARM_DH_J7_ALPHA_RAD         -1.5707963115f
#define ARM_DH_J7_A_M               0.0000000011f
#define ARM_DH_J7_THETA_ZERO_RAD    0.0f
#define ARM_DH_J7_D_M               0.0f
#define ARM_DH_J7_URDF_ZERO_RAD     -0.56549f
#define ARM_DH_J7_JOINT_TO_URDF_DIR -1.0f
#define ARM_DH_J7_MASS_KG           0.093274485f
#define ARM_DH_J7_COM_X_M           -0.000492091881f
#define ARM_DH_J7_COM_Y_M           -0.000178551016f
#define ARM_DH_J7_COM_Z_M           -0.06677301767f

/* 可选新增末端负载：质量 kg、质心坐标 m，均相对于 DH7；不包含 link_008 自重。 */
#define ARM_DH_PAYLOAD_MASS_KG      0.0f
#define ARM_DH_PAYLOAD_COM_X_M      0.0f
#define ARM_DH_PAYLOAD_COM_Y_M      0.0f
#define ARM_DH_PAYLOAD_COM_Z_M      0.0f

#endif /* ARM_DH_PARAMS_H */
