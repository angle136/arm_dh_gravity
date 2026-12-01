#ifndef _ARM_ROBOT_CONTROL_H_
#define _ARM_ROBOT_CONTROL_H_

#include "arm_def.h"

/**
 * @brief 最近一次交给 UART 的 8 个位置值，供 Ozone 监看。
 * @note [0..6] 对应 J1..J7 的发送角度，[7] 对应夹爪位置目标；单位 rad。
 */
extern volatile float g_arm_link_tx_q[ARM_BOARD_LINK_FIELD_COUNT];

/**
 * @brief 初始化机械臂 APP 控制入口。
 *
 * @param 无。
 *
 * @retval 无。
 *
 * @note 调用关系：由 APP_Init() 调用；依次初始化关节电机、board_link 串口层、SBUS 调试快照
 *       和重力补偿安全状态，最后创建控制、发送和状态日志线程。
 * @note 安全说明：初始化不会直接开启输出；只有遥控器在线、CH7=1807 且 J1~J7 反馈全部
 *       有效时，周期线程才允许重力补偿输出。
 */
void robot_control_init(void);

#endif /* _ARM_ROBOT_CONTROL_H_ */
