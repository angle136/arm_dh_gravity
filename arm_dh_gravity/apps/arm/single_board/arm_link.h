#ifndef ARM_LINK_H
#define ARM_LINK_H

#include <stdint.h>

/**
 * @brief 初始化板间发送状态、RTT 通道和发送线程。
 * @return uint8_t 初始化成功返回 1；失败时保持电机停止并返回 0。
 */
uint8_t arm_link_init(void);

/**
 * @brief 启动已创建的板间发送线程。
 * @return uint8_t 启动成功返回 1；失败时保持电机停止并返回 0。
 */
uint8_t arm_link_start(void);

/**
 * @brief 发布当前控制周期的发送快照，或排队一次停止帧。
 * @param 无。
 * @retval 无。
 * @note 由机械臂控制线程在重力控制器更新之后调用。
 */
void arm_link_publish_feedback(void);

#endif /* ARM_LINK_H */
