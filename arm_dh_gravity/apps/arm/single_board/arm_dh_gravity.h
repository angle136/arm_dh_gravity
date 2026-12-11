#ifndef ARM_DH_GRAVITY_H
#define ARM_DH_GRAVITY_H

#include "arm_def.h"

/** 纯静态 DH 模型结果；力矩为抵消重力所需保持力矩，不含阻尼、输出缩放和限幅。 */
typedef struct
{
    float urdf_q_rad[ARM_MOTOR_COUNT];      /**< 实际输入到 MDH 表的七轴 URDF 角度。 */
    float urdf_torque_nm[ARM_MOTOR_COUNT];  /**< 与 URDF 关节角共轭的保持力矩。 */
    float motor_torque_nm[ARM_MOTOR_COUNT]; /**< 按虚功转换后的电机驱动坐标保持力矩。 */
} Arm_Dh_Gravity_Result_t;

/**
 * @brief 由本机软件零点关节角计算七轴静态重力补偿。
 * @param joint_q_rad 输入，J1~J7 joint_angle_rad；不使用发送角或旧 J3 +pi 模型角。
 * @param result 输出，七轴角度和保持力矩；失败时清零（非空的）结果。
 * @return uint8_t 参数及结果有限、配置有效返回 1，否则返回 0。
 * @note 无驱动、通信或使能副作用；调用者在失败时必须失能，不能使用部分结果。
 */
uint8_t arm_dh_gravity_calculate(const float joint_q_rad[ARM_MOTOR_COUNT], Arm_Dh_Gravity_Result_t *result);

#endif /* ARM_DH_GRAVITY_H */
