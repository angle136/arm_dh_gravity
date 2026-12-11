# Arm APP 分层

## 运行入口

- `app_init.c`：应用初始化入口，只调用 `robot_control_init()`。
- `single_board/robot_control.*`：ThreadX 线程编排和周期顺序；不承载 DH 公式或电机驱动细节。

## 控制与计算

- `single_board/arm_gravity_controller.*`：重力补偿控制器。负责遥控安全门、反馈完整性检查、阻尼、缩放、最终限幅和电机输出提交。
- `single_board/arm_dh_model.*`：纯 DH/MDH 静态重力模型。只接收七轴关节角并返回理论力矩，不访问电机、遥控器或通信。
- `arm_dh_params.h`：DH 几何、零位、方向、质量、质心和重力常量；这是模型参数边界。
- `arm_def.h`：通信协议、零点、发送方向/偏置、限位和控制开关；发送坐标与模型坐标保持独立。

## 设备适配

- `single_board/arm_motor.*`：注册电机、读取反馈、转换软件关节角，以及统一停止/输出。
- `single_board/arm_remote.*`：SBUS 通道快照和遥控安全门；不直接控制电机。
- `single_board/board_link.*`：板间 UART/RTT 帧收发和链路状态；不参与重力计算。

## 固定周期顺序

`arm_motor_feedback_update()` -> `arm_remote_update()` -> `board_link_poll()` ->
`arm_gravity_update()` -> `arm_link_publish_feedback()`。

安全输出只有在遥控器允许、七个关节反馈有效、模型参数有限且最终力矩通过限幅时才提交；任一条件失败都会停止全部电机并停止主动链路发送。
