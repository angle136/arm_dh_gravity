#include "arm_gravity_controller.h"

#include "arm_def.h"
#include "arm_dh_model.h"
#include "arm_dh_params.h"
#include "arm_motor.h"
#include "arm_remote.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define LOG_TAG "arm_gravity"
#define LOG_LVL LOG_LVL_INFO
#include "ulog_def.h"

/** 单关节粘滞阻尼配置。 */
typedef struct
{
    uint8_t enable;          /**< 非 0 时计算该关节阻尼。 */
    float   coefficient;     /**< 粘滞阻尼系数，单位 N·m/(rad/s)。 */
    float   deadband_rad_s;  /**< 角速度死区，单位 rad/s。 */
    float   torque_limit_nm; /**< 阻尼分量绝对值上限，单位 N·m。 */
} Arm_Damping_Config_t;

static const Arm_Damping_Config_t g_arm_damping_config[ARM_MOTOR_COUNT] = {
    {ARM_J1_DAMPING_ENABLE, ARM_J1_DAMPING_COEFF, ARM_J1_DAMPING_DEADBAND_RAD_S, ARM_J1_DAMPING_LIMIT_NM},
    {ARM_J2_DAMPING_ENABLE, ARM_J2_DAMPING_COEFF, ARM_J2_DAMPING_DEADBAND_RAD_S, ARM_J2_DAMPING_LIMIT_NM},
    {ARM_J3_DAMPING_ENABLE, ARM_J3_DAMPING_COEFF, ARM_J3_DAMPING_DEADBAND_RAD_S, ARM_J3_DAMPING_LIMIT_NM},
    {ARM_J4_DAMPING_ENABLE, ARM_J4_DAMPING_COEFF, ARM_J4_DAMPING_DEADBAND_RAD_S, ARM_J4_DAMPING_LIMIT_NM},
    {ARM_J5_DAMPING_ENABLE, ARM_J5_DAMPING_COEFF, ARM_J5_DAMPING_DEADBAND_RAD_S, ARM_J5_DAMPING_LIMIT_NM},
    {ARM_J6_DAMPING_ENABLE, ARM_J6_DAMPING_COEFF, ARM_J6_DAMPING_DEADBAND_RAD_S, ARM_J6_DAMPING_LIMIT_NM},
    {ARM_J7_DAMPING_ENABLE, ARM_J7_DAMPING_COEFF, ARM_J7_DAMPING_DEADBAND_RAD_S, ARM_J7_DAMPING_LIMIT_NM},
};

static float   g_arm_damping_speed_rad_s[ARM_MOTOR_COUNT];
static uint8_t g_arm_damping_filter_initialized;

volatile Arm_Gravity_Debug_t     g_arm_gravity_debug;
static Arm_Gravity_Stop_Reason_t g_last_reported_stop_reason;
static uint8_t                   g_stop_report_active;

static void arm_damping_reset(void);
static void arm_gravity_clear_debug_torque(void);

#if (ARM_GRAVITY_DIAGNOSTIC_LOG_ENABLE != 0U)
/** 将停机原因转换为稳定的日志文本。 */
static const char *arm_gravity_stop_reason_name(Arm_Gravity_Stop_Reason_t reason)
{
    switch (reason)
    {
    case ARM_GRAVITY_STOP_REMOTE_OFFLINE:
        return "REMOTE_OFFLINE";
    case ARM_GRAVITY_STOP_REMOTE_SWITCH_OFF:
        return "REMOTE_SWITCH_OFF";
    case ARM_GRAVITY_STOP_FEEDBACK_NOT_READY:
        return "FEEDBACK_NOT_READY";
    case ARM_GRAVITY_STOP_MODEL_INVALID:
        return "MODEL_INVALID";
    case ARM_GRAVITY_STOP_NONFINITE_TORQUE:
        return "NONFINITE_TORQUE";
    default:
        return "NONE";
    }
}
#endif

/** 仅在停机原因边沿打印诊断，避免每个 1 ms 控制周期重复刷屏。 */
static void arm_gravity_report_stop(Arm_Gravity_Stop_Reason_t reason)
{
    if (reason == ARM_GRAVITY_STOP_NONE) return;

    g_arm_gravity_debug.stop_reason = (uint8_t)reason;
    if (g_stop_report_active != 0U && g_last_reported_stop_reason == reason) return;

    g_arm_gravity_debug.stop_event_count++;
    g_last_reported_stop_reason = reason;
    g_stop_report_active        = 1U;
#if (ARM_GRAVITY_DIAGNOSTIC_LOG_ENABLE != 0U)
    LOG_W("gravity stop reason=%s remote=%u ch7=%d feedback_ready=%u model_valid=%u", arm_gravity_stop_reason_name(reason),
          (unsigned)g_arm_remote_debug.online, (int)g_arm_remote_debug.ch7_raw, (unsigned)g_arm_gravity_debug.feedback_ready,
          (unsigned)g_arm_gravity_debug.model_valid);

    const volatile Arm_Feedback_Snapshot_t *feedback = arm_motor_feedback_get();
    for (size_t i = 0U; i < ARM_MOTOR_COUNT; ++i)
    {
        LOG_W("gravity feedback J%u online=%u valid=%u err=%u", (unsigned)(i + 1U), (unsigned)feedback->joint[i].online,
              (unsigned)feedback->joint[i].valid, (unsigned)feedback->joint[i].error_code);
    }
#endif
}

/** 记录一次安全恢复；下次同原因停机仍会重新报告。 */
static void arm_gravity_report_recovery(void)
{
    if (g_stop_report_active == 0U) return;
#if (ARM_GRAVITY_DIAGNOSTIC_LOG_ENABLE != 0U)
    LOG_I("gravity output resumed after %s", arm_gravity_stop_reason_name(g_last_reported_stop_reason));
#endif
    g_last_reported_stop_reason     = ARM_GRAVITY_STOP_NONE;
    g_stop_report_active            = 0U;
    g_arm_gravity_debug.stop_reason = ARM_GRAVITY_STOP_NONE;
}

/** 执行统一的安全停机动作，并保存可观测的停机原因。 */
static void arm_gravity_stop(Arm_Gravity_Stop_Reason_t reason)
{
    g_arm_gravity_debug.output_active = 0U;
    arm_gravity_clear_debug_torque();
    arm_damping_reset();
    arm_gravity_report_stop(reason);
    arm_motor_stop_all();
}

/**
 * @brief 对角速度应用连续死区，保留死区外的超出量。
 * @param speed_rad_s 输入角速度，单位 rad/s。
 * @param deadband_rad_s 输入对称死区半宽，单位 rad/s。
 * @return float 死区处理后的角速度，单位 rad/s。
 */
static float arm_damping_apply_deadband(float speed_rad_s, float deadband_rad_s)
{
    if (speed_rad_s > deadband_rad_s) return speed_rad_s - deadband_rad_s;
    if (speed_rad_s < -deadband_rad_s) return speed_rad_s + deadband_rad_s;
    return 0.0f;
}

/**
 * @brief 对阻尼力矩做对称限幅。
 * @param torque_nm 输入力矩，单位 N·m。
 * @param limit_nm 输入绝对值上限，单位 N·m。
 * @return float 限幅后的力矩，单位 N·m。
 */
static float arm_damping_limit_torque(float torque_nm, float limit_nm)
{
    if (torque_nm > limit_nm) return limit_nm;
    if (torque_nm < -limit_nm) return -limit_nm;
    return torque_nm;
}

/**
 * @brief 清空阻尼滤波器和阻尼调试快照。
 * @param 无。
 * @retval 无。
 * @note 调用关系：初始化或任一安全条件失效时调用；下一次计算从当前速度重新初始化。
 */
static void arm_damping_reset(void)
{
    memset(g_arm_damping_speed_rad_s, 0, sizeof(g_arm_damping_speed_rad_s));
    memset((void *)g_arm_gravity_debug.damping_speed_rad_s, 0, sizeof(g_arm_gravity_debug.damping_speed_rad_s));
    memset((void *)g_arm_gravity_debug.damping_torque_nm, 0, sizeof(g_arm_gravity_debug.damping_torque_nm));
    g_arm_damping_filter_initialized = 0U;
}

/**
 * @brief 计算 J1~J7 驱动坐标系粘滞阻尼力矩。
 * @param torque_nm 输出，长度为 ARM_MOTOR_COUNT 的阻尼力矩数组。
 * @retval 无。
 * @note 使用驱动层速度可直接保证阻尼力矩与电机转动方向相反，不依赖重力模型符号约定。
 */
static void arm_damping_calculate(float torque_nm[ARM_MOTOR_COUNT])
{
    if (torque_nm == NULL) return;

    const volatile Arm_Feedback_Snapshot_t *feedback = arm_motor_feedback_get();

    if (g_arm_damping_filter_initialized == 0U)
    {
        for (size_t i = 0U; i < ARM_MOTOR_COUNT; ++i) g_arm_damping_speed_rad_s[i] = feedback->joint[i].speed_rad_s;
        g_arm_damping_filter_initialized = 1U;
    }

    for (size_t i = 0U; i < ARM_MOTOR_COUNT; ++i)
    {
        const Arm_Damping_Config_t *config          = &g_arm_damping_config[i];
        float                       raw_speed_rad_s = feedback->joint[i].speed_rad_s;

        g_arm_damping_speed_rad_s[i] += ARM_DAMPING_FILTER_ALPHA * (raw_speed_rad_s - g_arm_damping_speed_rad_s[i]);
        g_arm_gravity_debug.damping_speed_rad_s[i] = g_arm_damping_speed_rad_s[i];

        if (ARM_DAMPING_ENABLE == 0U || config->enable == 0U)
        {
            torque_nm[i]                             = 0.0f;
            g_arm_gravity_debug.damping_torque_nm[i] = 0.0f;
            continue;
        }

        float effective_speed_rad_s = arm_damping_apply_deadband(g_arm_damping_speed_rad_s[i], config->deadband_rad_s);
        float damping_torque_nm     = -ARM_DAMPING_GLOBAL_SCALE * config->coefficient * effective_speed_rad_s;

        torque_nm[i]                             = arm_damping_limit_torque(damping_torque_nm, config->torque_limit_nm);
        g_arm_gravity_debug.damping_torque_nm[i] = torque_nm[i];
    }
}

/**
 * @brief 使用同一反馈快照计算七轴 DH 重力保持力矩。
 * @param result 输出，保存 URDF 角和两种坐标系的理论力矩。
 * @return uint8_t 计算有效返回 1，非法参数或结果返回 0。
 * @note 调用关系：仅由 arm_gravity_update() 在安全条件全部通过后调用，每 tick 最多一次。
 * @note 安全说明：本函数只计算，不访问电机驱动、不改变使能状态。
 */
static uint8_t arm_gravity_calculate(Arm_Dh_Model_Result_t *result)
{
    const volatile Arm_Feedback_Snapshot_t *feedback = arm_motor_feedback_get();
    float                                   joint_q_rad[ARM_MOTOR_COUNT];
    for (size_t i = 0U; i < ARM_MOTOR_COUNT; ++i)
    {
        joint_q_rad[i] = feedback->joint[i].joint_angle_rad;
        if (!isfinite(feedback->joint[i].speed_rad_s)) return 0U;
    }
    return arm_dh_model_calculate(joint_q_rad, result);
}

/**
 * @brief 清零重力补偿命令调试值。
 * @param 无。
 * @retval 无。
 * @note 调用关系：由初始化及所有安全拒绝路径调用；只清零 APP 快照，不直接发送命令。
 */
static void arm_gravity_clear_debug_torque(void)
{
    g_arm_gravity_debug.tau2_cmd_nm = 0.0f;
    g_arm_gravity_debug.tau3_cmd_nm = 0.0f;
    g_arm_gravity_debug.tau4_cmd_nm = 0.0f;
    g_arm_gravity_debug.tau5_cmd_nm = 0.0f;
    memset((void *)g_arm_gravity_debug.urdf_q_rad, 0, sizeof(g_arm_gravity_debug.urdf_q_rad));
    memset((void *)g_arm_gravity_debug.urdf_torque_nm, 0, sizeof(g_arm_gravity_debug.urdf_torque_nm));
    memset((void *)g_arm_gravity_debug.gravity_motor_torque_nm, 0, sizeof(g_arm_gravity_debug.gravity_motor_torque_nm));
    memset((void *)g_arm_gravity_debug.command_torque_nm, 0, sizeof(g_arm_gravity_debug.command_torque_nm));
    g_arm_gravity_debug.model_valid = 0U;
}

/**
 * @brief 初始化重力补偿、阻尼及安全输出状态。
 * @param 无。
 * @retval 无。
 * @note 调用关系：由 robot_control_init() 在线程启动前调用。
 */
void arm_gravity_init(void)
{
    memset((void *)&g_arm_gravity_debug, 0, sizeof(g_arm_gravity_debug));
    g_last_reported_stop_reason = ARM_GRAVITY_STOP_NONE;
    g_stop_report_active        = 0U;
    arm_damping_reset();
    arm_motor_stop_all();
}

/**
 * @brief 完成一次安全门检查、重力/阻尼计算和电机输出提交。
 * @param 无。
 * @retval 无。
 * @note 安全说明：遥控安全门或任一反馈不满足时立即清零并失能全部关节。
 */
void arm_gravity_update(void)
{
    uint8_t remote_enable  = arm_remote_gravity_enabled();
    uint8_t feedback_ready = arm_motor_all_feedback_ready();

    g_arm_gravity_debug.remote_enable  = remote_enable;
    g_arm_gravity_debug.remote_online  = g_arm_remote_debug.online;
    g_arm_gravity_debug.remote_ch7_raw = g_arm_remote_debug.ch7_raw;
    g_arm_gravity_debug.feedback_ready = feedback_ready;

    if (remote_enable == 0U || feedback_ready == 0U)
    {
        Arm_Gravity_Stop_Reason_t reason = (g_arm_remote_debug.online == 0U) ? ARM_GRAVITY_STOP_REMOTE_OFFLINE
                                           : (remote_enable == 0U)           ? ARM_GRAVITY_STOP_REMOTE_SWITCH_OFF
                                                                             : ARM_GRAVITY_STOP_FEEDBACK_NOT_READY;
        arm_gravity_stop(reason);
        return;
    }

    Arm_Dh_Model_Result_t gravity = {0};
    if (!isfinite(ARM_DH_GRAVITY_SCALE) || ARM_DH_GRAVITY_SCALE < 0.0f || ARM_DH_GRAVITY_SCALE > 1.0f || !isfinite(ARM_J6_GRAVITY_OUTPUT_SCALE) ||
        ARM_J6_GRAVITY_OUTPUT_SCALE < 0.0f || ARM_J6_GRAVITY_OUTPUT_SCALE > 1.0f || !isfinite(ARM_TEMP_OUTPUT_TORQUE_LIMIT_NM) ||
        ARM_TEMP_OUTPUT_TORQUE_LIMIT_NM <= 0.0f || arm_gravity_calculate(&gravity) == 0U)
    {
        arm_gravity_stop(ARM_GRAVITY_STOP_MODEL_INVALID);
        return;
    }

    float torque_nm[ARM_MOTOR_COUNT] = {
        (ARM_J1_GRAVITY_OUTPUT_ENABLE != 0U) ? ARM_DH_GRAVITY_SCALE * gravity.motor_torque_nm[ARM_JOINT_J1] : 0.0f,
        (ARM_J2_GRAVITY_OUTPUT_ENABLE != 0U) ? ARM_DH_GRAVITY_SCALE * gravity.motor_torque_nm[ARM_JOINT_J2] : 0.0f,
        (ARM_J3_GRAVITY_OUTPUT_ENABLE != 0U) ? ARM_DH_GRAVITY_SCALE * gravity.motor_torque_nm[ARM_JOINT_J3] : 0.0f,
        (ARM_J4_GRAVITY_OUTPUT_ENABLE != 0U) ? ARM_DH_GRAVITY_SCALE * gravity.motor_torque_nm[ARM_JOINT_J4] : 0.0f,
        (ARM_J5_GRAVITY_OUTPUT_ENABLE != 0U) ? ARM_DH_GRAVITY_SCALE * gravity.motor_torque_nm[ARM_JOINT_J5] : 0.0f,
        (ARM_J6_GRAVITY_OUTPUT_ENABLE != 0U) ? ARM_DH_GRAVITY_SCALE * ARM_J6_GRAVITY_OUTPUT_SCALE * gravity.motor_torque_nm[ARM_JOINT_J6] : 0.0f,
        (ARM_J7_GRAVITY_OUTPUT_ENABLE != 0U) ? ARM_DH_GRAVITY_SCALE * gravity.motor_torque_nm[ARM_JOINT_J7] : 0.0f,
    };
    float damping_torque_nm[ARM_MOTOR_COUNT] = {0};
    arm_damping_calculate(damping_torque_nm);
    for (size_t i = 0U; i < ARM_MOTOR_COUNT; ++i)
    {
        torque_nm[i] += damping_torque_nm[i];
        if (!isfinite(torque_nm[i]))
        {
            arm_gravity_stop(ARM_GRAVITY_STOP_NONFINITE_TORQUE);
            return;
        }
        torque_nm[i] = arm_damping_limit_torque(torque_nm[i], ARM_TEMP_OUTPUT_TORQUE_LIMIT_NM);
    }

    const uint8_t enable[ARM_MOTOR_COUNT] = {
        (ARM_J1_GRAVITY_OUTPUT_ENABLE != 0U) || (ARM_J1_ZERO_TORQUE_ENABLE != 0U) || (ARM_DAMPING_ENABLE != 0U && ARM_J1_DAMPING_ENABLE != 0U),
        (ARM_J2_GRAVITY_OUTPUT_ENABLE != 0U) || (ARM_DAMPING_ENABLE != 0U && ARM_J2_DAMPING_ENABLE != 0U),
        (ARM_J3_GRAVITY_OUTPUT_ENABLE != 0U) || (ARM_DAMPING_ENABLE != 0U && ARM_J3_DAMPING_ENABLE != 0U),
        (ARM_J4_GRAVITY_OUTPUT_ENABLE != 0U) || (ARM_DAMPING_ENABLE != 0U && ARM_J4_DAMPING_ENABLE != 0U),
        (ARM_J5_GRAVITY_OUTPUT_ENABLE != 0U) || (ARM_DAMPING_ENABLE != 0U && ARM_J5_DAMPING_ENABLE != 0U),
        (ARM_J6_GRAVITY_OUTPUT_ENABLE != 0U) || (ARM_J6_ZERO_TORQUE_ENABLE != 0U) || (ARM_DAMPING_ENABLE != 0U && ARM_J6_DAMPING_ENABLE != 0U),
        (ARM_J7_GRAVITY_OUTPUT_ENABLE != 0U) || (ARM_J7_ZERO_TORQUE_ENABLE != 0U) || (ARM_DAMPING_ENABLE != 0U && ARM_J7_DAMPING_ENABLE != 0U),
    };

    g_arm_gravity_debug.tau2_cmd_nm = torque_nm[ARM_JOINT_J2];
    g_arm_gravity_debug.tau3_cmd_nm = torque_nm[ARM_JOINT_J3];
    g_arm_gravity_debug.tau4_cmd_nm = torque_nm[ARM_JOINT_J4];
    g_arm_gravity_debug.tau5_cmd_nm = torque_nm[ARM_JOINT_J5];
    for (size_t i = 0U; i < ARM_MOTOR_COUNT; ++i)
    {
        g_arm_gravity_debug.urdf_q_rad[i]              = gravity.urdf_q_rad[i];
        g_arm_gravity_debug.urdf_torque_nm[i]          = gravity.urdf_torque_nm[i];
        g_arm_gravity_debug.gravity_motor_torque_nm[i] = gravity.motor_torque_nm[i];
        g_arm_gravity_debug.command_torque_nm[i]       = (enable[i] != 0U) ? torque_nm[i] : 0.0f;
    }
    g_arm_gravity_debug.model_valid = 1U;

    arm_motor_apply_outputs(torque_nm, enable);
    g_arm_gravity_debug.output_active = 1U;
    arm_gravity_report_recovery();
}

/**
 * @brief 返回最近一次控制周期是否已提交有效输出。
 * @return uint8_t 已提交返回 1，否则返回 0。
 */
uint8_t arm_gravity_output_active(void) { return g_arm_gravity_debug.output_active; }
