/*
 * 机械臂 APP 层静态配置。
 *
 * 本文件集中保存关节 CAN ID、软件零点、方向约定和安全限位参数。
 * 所有角度参数默认使用 rad，原始编码器值会在注释中显式标明。
 */
#ifndef _ARM_DEF_H_
#define _ARM_DEF_H_

#include <stdint.h>

#define ARM_MOTOR_COUNT 7U

/** J1~J7 在反馈、力矩及板间协议数组中的固定索引。 */
typedef enum
{
    ARM_JOINT_J1 = 0U,
    ARM_JOINT_J2,
    ARM_JOINT_J3,
    ARM_JOINT_J4,
    ARM_JOINT_J5,
    ARM_JOINT_J6,
    ARM_JOINT_J7,
} Arm_Joint_Index_t;

/* board_link 前 32 字节固定为 J1~J7 位置和第 8 个夹爪目标位置，共 8 个 float。 */
#define ARM_BOARD_LINK_GRIPPER_FIELD_INDEX ARM_MOTOR_COUNT
#define ARM_BOARD_LINK_FIELD_COUNT         (ARM_MOTOR_COUNT + 1U)
#define ARM_BOARD_LINK_STATUS_OFFSET       (ARM_BOARD_LINK_FIELD_COUNT * sizeof(float))
#define ARM_BOARD_LINK_PAYLOAD_LEN         (ARM_BOARD_LINK_STATUS_OFFSET + sizeof(uint32_t))

/* board_link 最后 4 字节是 uint32_t 位掩码；两种模式互斥。 */
#define ARM_BOARD_LINK_STATUS_HOLD_CURRENT (1UL << 0)
#define ARM_BOARD_LINK_STATUS_FULL_FOLLOW  (1UL << 1)

/* board_link 第 8 个 float：夹爪位置目标和遥控位置控制参数，单位 rad / s。 */
#define ARM_GRIPPER_POSITION_MIN_RAD       (-2.23f)
#define ARM_GRIPPER_POSITION_MAX_RAD       (-0.99f)
#define ARM_GRIPPER_POSITION_INITIAL_RAD   ARM_GRIPPER_POSITION_MIN_RAD
#define ARM_GRIPPER_TRAVEL_TIME_S          2.0f
#define ARM_GRIPPER_SPEED_SCALE            1.5f
#define ARM_GRIPPER_POSITION_SPEED_RAD_S                                                                                                             \
    (((ARM_GRIPPER_POSITION_MAX_RAD - ARM_GRIPPER_POSITION_MIN_RAD) / ARM_GRIPPER_TRAVEL_TIME_S) * ARM_GRIPPER_SPEED_SCALE)

/* 仅翻转发送给接收端的 J1~J7 角度；不影响本机角度、重力模型或电机输出。取值只能为 +1 或 -1。 */
#define ARM_J1_TX_DIR                         1
#define ARM_J2_TX_DIR                         -1
#define ARM_J3_TX_DIR                         -1
#define ARM_J4_TX_DIR                         1
#define ARM_J5_TX_DIR                         1
#define ARM_J6_TX_DIR                         1
#define ARM_J7_TX_DIR                         1

/* 仅叠加到发送角度的接收端坐标偏置，单位 rad。 */
#define ARM_J1_TX_OFFSET_RAD                  0.0f
#define ARM_J2_TX_OFFSET_RAD                  0.0f
#define ARM_J3_TX_OFFSET_RAD                  0.0f
#define ARM_J4_TX_OFFSET_RAD                  0.0f
#define ARM_J5_TX_OFFSET_RAD                  0.0f
#define ARM_J6_TX_OFFSET_RAD                  0.04309896f
#define ARM_J7_TX_OFFSET_RAD                  0.0f

/* board_link 接收端允许的 J1~J7 指令范围，单位 rad。 */
#define ARM_BOARD_LINK_J1_MIN_RAD             (-6.28318530718f)
#define ARM_BOARD_LINK_J1_MAX_RAD             6.28318530718f
#define ARM_BOARD_LINK_J2_MIN_RAD             (-1.9f)
#define ARM_BOARD_LINK_J2_MAX_RAD             1.8f
#define ARM_BOARD_LINK_J3_MIN_RAD             (-3.2f)
#define ARM_BOARD_LINK_J3_MAX_RAD             3.0f
#define ARM_BOARD_LINK_J4_MIN_RAD             (-6.28318530718f)
#define ARM_BOARD_LINK_J4_MAX_RAD             6.28318530718f
#define ARM_BOARD_LINK_J5_MIN_RAD             (-2.1f)
#define ARM_BOARD_LINK_J5_MAX_RAD             2.7f
#define ARM_BOARD_LINK_J6_MIN_RAD             (-6.28318530718f)
#define ARM_BOARD_LINK_J6_MAX_RAD             6.28318530718f
#define ARM_BOARD_LINK_J7_MIN_RAD             (-2.0f)
#define ARM_BOARD_LINK_J7_MAX_RAD             2.0f

/*
 * 临时输出力矩硬限幅，单位 N·m。
 *
 * 用于重力补偿探索阶段，防止试参时力矩过大导致机械臂快速运动或损伤结构。
 * 该值会写入 Motor_Base.info.max_torque，并由模块层在最终 Apply 前统一限幅。
 */
#define ARM_TEMP_OUTPUT_TORQUE_LIMIT_NM       7.0f

/* 重力补偿安全停机诊断日志；设为 0 可在编译期关闭诊断输出，不改变安全行为。 */
#define ARM_GRAVITY_DIAGNOSTIC_LOG_ENABLE     1U

/* DH 质量、质心、几何、模型方向和缩放统一见 arm_dh_params.h；旧几何公式参数已移除。 */
/* 初版保持原有输出范围；J1/J7 的理论力矩先只观察，确认参数后可逐轴打开。 */
#define ARM_J1_GRAVITY_OUTPUT_ENABLE          0U
#define ARM_J2_GRAVITY_OUTPUT_ENABLE          1U
#define ARM_J3_GRAVITY_OUTPUT_ENABLE          1U
#define ARM_J4_GRAVITY_OUTPUT_ENABLE          1U
#define ARM_J5_GRAVITY_OUTPUT_ENABLE          1U
#define ARM_J6_GRAVITY_OUTPUT_ENABLE          1U
#define ARM_J7_GRAVITY_OUTPUT_ENABLE          0U

/* J6 理论重力输出的独立调试缩放，最终还会乘 ARM_DH_GRAVITY_SCALE。取值 [0,1]。 */
#define ARM_J6_GRAVITY_OUTPUT_SCALE           1.0f

/* J1/J7 不参与重力补偿；J6 已开启理论重力项；基础使能用于解除失能状态下的电磁阻尼。 */
#define ARM_J1_ZERO_TORQUE_ENABLE             1U
#define ARM_J6_ZERO_TORQUE_ENABLE             1U
#define ARM_J7_ZERO_TORQUE_ENABLE             1U

/* 七个关节均须有在线且有效的反馈，才允许通过重力补偿的反馈保护。 */
#define ARM_GRAVITY_IGNORE_J7_FEEDBACK_ENABLE 0U

/*
 * 手动拖动模式的粘滞阻尼。
 *
 * 阻尼力矩始终与电机转速方向相反，不引入位置回中力矩。每轴可独立配置阻尼系数、
 * 速度死区和阻尼分量限幅；ARM_DAMPING_GLOBAL_SCALE 用于上机时整体缓慢放大。
 * 阻尼系数单位为 N*m/(rad/s)，速度死区单位为 rad/s，力矩限幅单位为 N*m。
 */
#define ARM_DAMPING_ENABLE                    1U
#define ARM_DAMPING_GLOBAL_SCALE              1.0f  /* 整体阻尼缩放。 */
#define ARM_DAMPING_FILTER_ALPHA              0.08f /* 一阶低通滤波系数。 */

#define ARM_J1_DAMPING_ENABLE                 1U
#define ARM_J1_DAMPING_COEFF                  0.80f /* 阻尼强度系数。 */
#define ARM_J1_DAMPING_DEADBAND_RAD_S         0.03f /* 阻尼死区，微动不阻尼。 */
#define ARM_J1_DAMPING_LIMIT_NM               1.0f  /* 最大阻尼力矩。 */

#define ARM_J2_DAMPING_ENABLE                 1U
#define ARM_J2_DAMPING_COEFF                  0.80f
#define ARM_J2_DAMPING_DEADBAND_RAD_S         0.03f
#define ARM_J2_DAMPING_LIMIT_NM               0.80f

#define ARM_J3_DAMPING_ENABLE                 1U
#define ARM_J3_DAMPING_COEFF                  0.35f
#define ARM_J3_DAMPING_DEADBAND_RAD_S         0.03f
#define ARM_J3_DAMPING_LIMIT_NM               0.50f

#define ARM_J4_DAMPING_ENABLE                 1U
#define ARM_J4_DAMPING_COEFF                  0.10f
#define ARM_J4_DAMPING_DEADBAND_RAD_S         0.10f
#define ARM_J4_DAMPING_LIMIT_NM               0.20f

#define ARM_J5_DAMPING_ENABLE                 1U
#define ARM_J5_DAMPING_COEFF                  0.10f
#define ARM_J5_DAMPING_DEADBAND_RAD_S         0.03f
#define ARM_J5_DAMPING_LIMIT_NM               0.35f

#define ARM_J6_DAMPING_ENABLE                 1U
#define ARM_J6_DAMPING_COEFF                  0.04f
#define ARM_J6_DAMPING_DEADBAND_RAD_S         0.04f
#define ARM_J6_DAMPING_LIMIT_NM               0.05f

#define ARM_J7_DAMPING_ENABLE                 0U
#define ARM_J7_DAMPING_COEFF                  0.04f
#define ARM_J7_DAMPING_DEADBAND_RAD_S         0.04f
#define ARM_J7_DAMPING_LIMIT_NM               0.15f

/* 达妙命令 ID / 反馈 ID，沿用旧机械臂的 CAN 分配。 */
#define ARM_J1_DM_TX_ID                       0x01U
#define ARM_J1_DM_RX_ID                       0x11U
#define ARM_J2_DM_TX_ID                       0x08U
#define ARM_J2_DM_RX_ID                       0x18U
#define ARM_J3_DM_TX_ID                       0x03U
#define ARM_J3_DM_RX_ID                       0x13U
#define ARM_J4_DJI_TX_ID                      0x04U
#define ARM_J4_DJI_RX_ID                      0x208U
#define ARM_J5_DM_TX_ID                       0x05U
#define ARM_J5_DM_RX_ID                       0x15U
#define ARM_J6_DM_TX_ID                       0x06U
#define ARM_J6_DM_RX_ID                       0x16U
#define ARM_J7_DM_TX_ID                       0x07U
#define ARM_J7_DM_RX_ID                       0x17U

/*
 * DH 工程的模型参考姿态软件零点。
 *
 * 标定姿态：与 MATLAB 标定后的相对关节角 Q=0 姿态一致，取静止日志末段读数。
 * 此处不是原始 URDF 的全零关节配置；后续 DH 映射仍需模型标定偏置及方向。
 * 使用范围：仅用于 APP 层将电机原始反馈换算为机械臂关节坐标，不写入电机内部零点。
 */
#define ARM_J1_ZERO_VALID                     1U
#define ARM_J1_ZERO_RAW_RAD                   1.360f
#define ARM_J1_JOINT_DIR                      1.0f

#define ARM_J2_ZERO_VALID                     1U
#define ARM_J2_ZERO_RAW_RAD                   (-1.003f)
#define ARM_J2_JOINT_DIR                      (-1.0f)

#define ARM_J3_ZERO_VALID                     1U
#define ARM_J3_ZERO_RAW_RAD                   3.148f
#define ARM_J3_JOINT_DIR                      1.0f

#define ARM_J4_ZERO_VALID                     1U
#define ARM_J4_ZERO_ECD                       5780U
#define ARM_J4_ZERO_RAW_RAD                   4.433260f /* total_round=0，ECD * 驱动系数 0.000767。 */
#define ARM_J4_JOINT_DIR                      1.0f

#define ARM_J5_ZERO_VALID                     1U
#define ARM_J5_ZERO_RAW_RAD                   (-2.137f)
#define ARM_J5_JOINT_DIR                      (-1.0f)

#define ARM_J6_ZERO_VALID                     1U
#define ARM_J6_ZERO_RAW_RAD                   (-1.563f)
#define ARM_J6_JOINT_DIR                      1.0f

#define ARM_J7_ZERO_VALID                     1U
#define ARM_J7_ZERO_RAW_RAD                   (-4.757f)
#define ARM_J7_JOINT_DIR                      1.0f

/* APP 注册到电机模块的机械关节软件限位，单位 rad。 */
#define ARM_J1_LIMIT_ENABLE                   1U
#define ARM_J1_ANGLE_MIN                      (-5.80f)
#define ARM_J1_ANGLE_MAX                      (2.19f)

#define ARM_J2_LIMIT_ENABLE                   1U
#define ARM_J2_ANGLE_MIN                      (-2.90f)
#define ARM_J2_ANGLE_MAX                      (0.92f)

#define ARM_J3_LIMIT_ENABLE                   1U
#define ARM_J3_ANGLE_MIN                      (0.14f)
#define ARM_J3_ANGLE_MAX                      (5.40f)

#define ARM_J4_LIMIT_ENABLE                   1U
#define ARM_J4_ANGLE_MIN                      (-5.865f)
#define ARM_J4_ANGLE_MAX                      (5.86f)

#define ARM_J5_LIMIT_ENABLE                   1U
#define ARM_J5_ANGLE_MIN                      (-1.57f)
#define ARM_J5_ANGLE_MAX                      (1.55f)

#define ARM_J6_LIMIT_ENABLE                   1U
#define ARM_J6_ANGLE_MIN                      (-5.23f)
#define ARM_J6_ANGLE_MAX                      (7.408f)

#define ARM_J7_LIMIT_ENABLE                   1U
#define ARM_J7_ANGLE_MIN                      (-2.068f)
#define ARM_J7_ANGLE_MAX                      (2.09f)

#endif /* _ARM_DEF_H_ */
