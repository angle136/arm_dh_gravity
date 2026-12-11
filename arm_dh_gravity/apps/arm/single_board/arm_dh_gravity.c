#include "arm_dh_gravity.h"
#include "arm_dh_params.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/** 一节 MDH 几何、现场零位及电机方向；质心使用本节 DH frame。 */
typedef struct
{
    float alpha_rad;         /**< 前一节 X 轴扭转角。 */
    float a_m;               /**< 前一节 X 轴平移。 */
    float theta_zero_rad;    /**< MDH 表固有零位偏角。 */
    float d_m;               /**< 当前 Z 轴平移。 */
    float urdf_zero_rad;     /**< 实物标定姿态对应的 URDF 角。 */
    float joint_to_urdf_dir; /**< 本机关节角到 URDF 的符号，必须为 ±1。 */
    float raw_to_joint_dir;  /**< 编码器到本机关节角的符号，用于反向转换力矩。 */
    float mass_kg;           /**< 本运动刚体质量，包含随该刚体运动的零件。 */
    float com_m[3];          /**< 本节旋转后 DH frame 内质心，单位 m。 */
} Arm_Dh_Link_t;

static const Arm_Dh_Link_t g_arm_dh_links[ARM_MOTOR_COUNT] = {
    {ARM_DH_J1_ALPHA_RAD,
     ARM_DH_J1_A_M,
     ARM_DH_J1_THETA_ZERO_RAD,
     ARM_DH_J1_D_M,
     ARM_DH_J1_URDF_ZERO_RAD,
     ARM_DH_J1_JOINT_TO_URDF_DIR,
     ARM_J1_JOINT_DIR,
     ARM_DH_J1_MASS_KG,
     {ARM_DH_J1_COM_X_M, ARM_DH_J1_COM_Y_M, ARM_DH_J1_COM_Z_M}},
    {ARM_DH_J2_ALPHA_RAD,
     ARM_DH_J2_A_M,
     ARM_DH_J2_THETA_ZERO_RAD,
     ARM_DH_J2_D_M,
     ARM_DH_J2_URDF_ZERO_RAD,
     ARM_DH_J2_JOINT_TO_URDF_DIR,
     ARM_J2_JOINT_DIR,
     ARM_DH_J2_MASS_KG,
     {ARM_DH_J2_COM_X_M, ARM_DH_J2_COM_Y_M, ARM_DH_J2_COM_Z_M}},
    {ARM_DH_J3_ALPHA_RAD,
     ARM_DH_J3_A_M,
     ARM_DH_J3_THETA_ZERO_RAD,
     ARM_DH_J3_D_M,
     ARM_DH_J3_URDF_ZERO_RAD,
     ARM_DH_J3_JOINT_TO_URDF_DIR,
     ARM_J3_JOINT_DIR,
     ARM_DH_J3_MASS_KG,
     {ARM_DH_J3_COM_X_M, ARM_DH_J3_COM_Y_M, ARM_DH_J3_COM_Z_M}},
    {ARM_DH_J4_ALPHA_RAD,
     ARM_DH_J4_A_M,
     ARM_DH_J4_THETA_ZERO_RAD,
     ARM_DH_J4_D_M,
     ARM_DH_J4_URDF_ZERO_RAD,
     ARM_DH_J4_JOINT_TO_URDF_DIR,
     ARM_J4_JOINT_DIR,
     ARM_DH_J4_MASS_KG,
     {ARM_DH_J4_COM_X_M, ARM_DH_J4_COM_Y_M, ARM_DH_J4_COM_Z_M}},
    {ARM_DH_J5_ALPHA_RAD,
     ARM_DH_J5_A_M,
     ARM_DH_J5_THETA_ZERO_RAD,
     ARM_DH_J5_D_M,
     ARM_DH_J5_URDF_ZERO_RAD,
     ARM_DH_J5_JOINT_TO_URDF_DIR,
     ARM_J5_JOINT_DIR,
     ARM_DH_J5_MASS_KG,
     {ARM_DH_J5_COM_X_M, ARM_DH_J5_COM_Y_M, ARM_DH_J5_COM_Z_M}},
    {ARM_DH_J6_ALPHA_RAD,
     ARM_DH_J6_A_M,
     ARM_DH_J6_THETA_ZERO_RAD,
     ARM_DH_J6_D_M,
     ARM_DH_J6_URDF_ZERO_RAD,
     ARM_DH_J6_JOINT_TO_URDF_DIR,
     ARM_J6_JOINT_DIR,
     ARM_DH_J6_MASS_KG,
     {ARM_DH_J6_COM_X_M, ARM_DH_J6_COM_Y_M, ARM_DH_J6_COM_Z_M}},
    {ARM_DH_J7_ALPHA_RAD,
     ARM_DH_J7_A_M,
     ARM_DH_J7_THETA_ZERO_RAD,
     ARM_DH_J7_D_M,
     ARM_DH_J7_URDF_ZERO_RAD,
     ARM_DH_J7_JOINT_TO_URDF_DIR,
     ARM_J7_JOINT_DIR,
     ARM_DH_J7_MASS_KG,
     {ARM_DH_J7_COM_X_M, ARM_DH_J7_COM_Y_M, ARM_DH_J7_COM_Z_M}},
};

/**
 * @brief 检查一个质点的质量和局部坐标是否可用。
 * @param mass_kg 输入质量，允许为零，禁止负质量。
 * @param com_m 输入三维质心，单位 m。
 * @return uint8_t 所有值有限且质量非负返回 1。
 */
static uint8_t arm_dh_body_valid(float mass_kg, const float com_m[3])
{
    return isfinite(mass_kg) && mass_kg >= 0.0f && isfinite(com_m[0]) && isfinite(com_m[1]) && isfinite(com_m[2]);
}

/**
 * @brief 将一个刚体的重力保持力矩累加到所有上游关节。
 * @param last_joint 输入，该刚体最后一个上游关节索引（含自身）。
 * @param mass_kg 输入质量 kg；为零时无贡献。
 * @param com_m 输入，刚体 DH frame 内质心 m。
 * @param rotation 输入，刚体 DH frame 到基座的旋转矩阵。
 * @param position 输入，刚体 DH frame 原点在基座中的坐标 m。
 * @param axes 输入，各关节正轴在基座中的单位向量。
 * @param origins 输入，各关节轴上一点在基座中的坐标 m。
 * @param torque_nm 输入/输出，累加 URDF 坐标保持力矩。
 * @note tau_j = -z_j dot ((p_com-o_j) cross (mass*g))；负号抵消重力矩。
 */
static void arm_dh_add_body(size_t last_joint, float mass_kg, const float com_m[3], const float rotation[3][3], const float position[3],
                            const float axes[ARM_MOTOR_COUNT][3], const float origins[ARM_MOTOR_COUNT][3], float torque_nm[ARM_MOTOR_COUNT])
{
    float com_base[3];
    for (size_t k = 0U; k < 3U; ++k) com_base[k] = position[k] + rotation[k][0] * com_m[0] + rotation[k][1] * com_m[1] + rotation[k][2] * com_m[2];

    const float force[3] = {mass_kg * ARM_DH_GRAVITY_X_M_S2, mass_kg * ARM_DH_GRAVITY_Y_M_S2, mass_kg * ARM_DH_GRAVITY_Z_M_S2};
    for (size_t j = 0U; j <= last_joint; ++j)
    {
        const float r[3]      = {com_base[0] - origins[j][0], com_base[1] - origins[j][1], com_base[2] - origins[j][2]};
        const float moment[3] = {r[1] * force[2] - r[2] * force[1], r[2] * force[0] - r[0] * force[2], r[0] * force[1] - r[1] * force[0]};
        torque_nm[j] -= axes[j][0] * moment[0] + axes[j][1] * moment[1] + axes[j][2] * moment[2];
    }
}

/**
 * @brief 沿 Craig MDH 链变换各质心并计算七轴保持力矩。
 * @note 每次调用只用一个传入的关节角数组；不访问电机或发送坐标。
 */
uint8_t arm_dh_gravity_calculate(const float joint_q_rad[ARM_MOTOR_COUNT], Arm_Dh_Gravity_Result_t *result)
{
    if (result == NULL) return 0U;
    memset(result, 0, sizeof(*result));
    if (joint_q_rad == NULL) return 0U;

    const float payload_com[3] = {ARM_DH_PAYLOAD_COM_X_M, ARM_DH_PAYLOAD_COM_Y_M, ARM_DH_PAYLOAD_COM_Z_M};
    if (!isfinite(ARM_DH_GRAVITY_X_M_S2) || !isfinite(ARM_DH_GRAVITY_Y_M_S2) || !isfinite(ARM_DH_GRAVITY_Z_M_S2) ||
        !arm_dh_body_valid(ARM_DH_PAYLOAD_MASS_KG, payload_com))
        return 0U;

    /* 先验证全部输入，避免中途留下可被误用的部分力矩。 */
    for (size_t i = 0U; i < ARM_MOTOR_COUNT; ++i)
    {
        const Arm_Dh_Link_t *link = &g_arm_dh_links[i];
        if (!isfinite(joint_q_rad[i]) || !isfinite(link->alpha_rad) || !isfinite(link->a_m) || !isfinite(link->theta_zero_rad) ||
            !isfinite(link->d_m) || !isfinite(link->urdf_zero_rad) || fabsf(link->joint_to_urdf_dir) != 1.0f ||
            fabsf(link->raw_to_joint_dir) != 1.0f || !arm_dh_body_valid(link->mass_kg, link->com_m))
            return 0U;
    }

    float rotation[3][3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    float position[3]    = {0.0f};
    float axes[ARM_MOTOR_COUNT][3];
    float origins[ARM_MOTOR_COUNT][3];

    for (size_t i = 0U; i < ARM_MOTOR_COUNT; ++i)
    {
        const Arm_Dh_Link_t *link = &g_arm_dh_links[i];
        result->urdf_q_rad[i]     = link->urdf_zero_rad + link->joint_to_urdf_dir * joint_q_rad[i];
        const float theta         = result->urdf_q_rad[i] + link->theta_zero_rad;
        const float ca = cosf(link->alpha_rad), sa = sinf(link->alpha_rad);
        const float ct = cosf(theta), st = sinf(theta);
        /* Rx/Tx 后先取关节轴及轴上一点，再应用 Rz/Tz；不能直接取前一 DH frame 的 Z。 */
        for (size_t k = 0U; k < 3U; ++k)
        {
            const float x  = rotation[k][0];
            const float y  = ca * rotation[k][1] + sa * rotation[k][2];
            const float z  = -sa * rotation[k][1] + ca * rotation[k][2];
            origins[i][k]  = position[k] + link->a_m * x;
            axes[i][k]     = z;
            position[k]    = origins[i][k] + link->d_m * z;
            rotation[k][0] = ct * x + st * y;
            rotation[k][1] = -st * x + ct * y;
            rotation[k][2] = z;
        }
        arm_dh_add_body(i, link->mass_kg, link->com_m, rotation, position, axes, origins, result->urdf_torque_nm);
    }
    arm_dh_add_body(ARM_MOTOR_COUNT - 1U, ARM_DH_PAYLOAD_MASS_KG, payload_com, rotation, position, axes, origins, result->urdf_torque_nm);

    for (size_t i = 0U; i < ARM_MOTOR_COUNT; ++i)
    {
        const Arm_Dh_Link_t *link = &g_arm_dh_links[i];
        /* 虚功：dq_urdf/draw = JOINT_TO_URDF_DIR * JOINT_DIR。DM 已是输出端 Nm，不再乘减速比。 */
        result->motor_torque_nm[i] = link->joint_to_urdf_dir * link->raw_to_joint_dir * result->urdf_torque_nm[i];
        if (!isfinite(result->urdf_q_rad[i]) || !isfinite(result->urdf_torque_nm[i]) || !isfinite(result->motor_torque_nm[i]))
        {
            memset(result, 0, sizeof(*result));
            return 0U;
        }
    }
    return 1U;
}
