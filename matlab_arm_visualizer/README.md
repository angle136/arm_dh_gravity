# 新机械臂 MATLAB 实时跟踪与标定

双击 `start_new_arm_interactive.bat`，默认连接 J-Link RTT 并实时追踪机械臂；
`start_new_arm_offline.bat` 仅用于离线手动查看 URDF。两者都读取本目录的
`robot.urdf` 和 `meshes/`，需要 MATLAB Robotics System Toolbox。

## 三 IMU 七轴逆解跟踪

双击 `start_new_arm_imu.bat`，以 `new_arm_interactive('IMU')` 连接 IMU 板的
RTT Channel 1。固件使用三段连杆末端位置作为机器人 J7 旋转中心目标，完整手背
姿态作为朝向目标，由七个关节共同拟合；工具几何不计入目标点。

IMU 模式固定使用下面的映射，忽略并且不写入实物的 `new_arm_calibration.mat`：

```text
q_urdf = q_zero + direction .* q_rtt
q_zero = [-0.55690, 1.65077, 0.08600, -0.31717, -0.15131, -0.10472, -0.56549]
direction = [-1, +1, +1, -1, -1, +1, -1]
```

此模式禁止进入模型零位编辑，避免显示与固件 FK 失配；人体 IMU 标零仍由板子按键完成。
位置以标零时的 J7 中心为锚点，人体末端变化按米 1:1 映射，固定显示系为 X 前、Y 左、Z 上。
先三段伸直、传感器对应轴同向标零，再小幅动作验证。DH 参数和坐标变换说明见本目录的
`new_arm_dh_table.md`。

原 `start_new_arm_interactive.bat` 仍用于真实机械臂 J-Link 跟踪及标定，以下标定说明针对
该模式。两个实时入口共用探针读取器，使用时只开一个 RTT Logger。

## J-Link 数据

- SEGGER RTT Channel 1，设备 `STM32F407IG`、SWD、4000 kHz。
- 使用与旧机械臂显示器相同的 board_link 拆帧函数，兼容 36 字节旧帧和
  40 字节含状态位新帧；按 J1～J7 七个 little-endian `float32`（rad）映射，
  忽略 TOOL 和状态位。
- 读取采用 `JLinkRTTLogger` 二进制日志文件的增量读取，不占用文本日志通道。
  MATLAB 会以 `AutoReleaseProbe=false` 启动：若 J-Link 被 Ozone、RTT Logger
  或其他程序占用，会显示连接错误，不会擅自杀掉其他程序。请先手动关闭占用者，
  再点 `Reconnect J-Link`。
- 关闭图窗时只结束本次启动的 RTT Logger 并删除其临时文件，不复位、暂停或烧写芯片。

## 实时坐标映射与取反

默认进入实时跟踪，不修改固件下发的关节角。MATLAB 映射为：

```text
q_urdf = q_zero + direction .* (q_rtt - q_rtt_zero)
```

`q_zero` 是真实机械臂标定为 Q=0 时应显示的 URDF 关节姿态；
`q_rtt_zero` 是按下捕获时 J-Link 帧中的 J1～J7。当前默认方向为
`[-1, +1, +1, -1, -1, +1, -1]`，即 J1、J4、J5、J7 取反；仅 MATLAB 显示层生效。
实时姿态按该显示映射原样展示，不会按 URDF 关节限位裁剪；超限情况由右上角状态牌告警。

## 标定模式

正常实时跟踪时，滑块、角度输入、反向勾选和标零按钮均禁用。按
**Ctrl+Alt+Shift+Z** 进入/退出标定模式：

1. 进入后继续读取 RTT，但暂时冻结模型姿态，可用滑块手动调整模型；
2. 按真实机械臂的标定零位摆放模型，逐轴勾选 `Invert` 检查运动方向；
3. `Capture current as Q=0` 将当前显示关节姿态和最新 J-Link 角度配成零位；
4. `Save calibration` 保存零位、RTT 基准角及方向到 `new_arm_calibration.mat`；
5. 再按快捷键退出，恢复实时追踪。可随时再次进入调整。

方向勾选只在 MATLAB 显示层生效，不改串口、不改固件、不影响电机。捕获零位需要
先收到至少一帧合法 J-Link 数据。手动滑块与编辑框受 URDF 范围约束；实时跟踪则保留
收到的角度并显示其越限状态，避免把输入角裁剪后误认为传感器/逆解输出正确。

## 只读碰撞与限位告警

右上角状态牌使用 URDF 的 `<collision>` 网格做机械臂自碰撞检查，并按 URDF 关节
`PositionLimits` 检查显示角度。检测到自碰撞时显示红色 `X 检测到自碰撞`；角度超限
时显示橙红色关节名称；检测接口不可用时显示“碰撞检测不可用”，不会伪装成安全。
检查按不超过约 10 Hz 的频率执行，避免每个 RTT 帧都重复做网格碰撞计算。

此功能仅用于观察解算结果：实时 J-Link 角度不会按 URDF 限位裁剪，也不会因碰撞
被拦截、保持或改写；数值读数仍显示映射后的实际角度。滑块只用于手动操作时自身
受限位约束。检测仅覆盖 URDF 中建模的机械臂自碰撞，不含桌面、人体、线缆等外部
障碍物，也不向单片机反馈任何碰撞状态。实机防护仍需在执行电机命令的一侧另行设计，
本 MATLAB 告警不构成安全联锁。

快捷键不会在角度编辑框获得焦点时抢走键盘输入。相机控制保留：鼠标左键自由旋转、
中键绕竖直轴旋转、滚轮缩放；V/数字键切换预设视角，F 适配视图，H/Home 复位视角。

## 坐标约定

显示层固定安装变换保留 +X 并把 CAD 的 -Z 映射为视图 +Z；URDF 本身和 J-Link
数值都不会被改写。显示坐标为 +Z 向上、+X 向前。当前版本仅做姿态跟踪与零位/方向
核对，不向实物发送任何控制命令。
