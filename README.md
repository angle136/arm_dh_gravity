# 7 轴机械臂工程

本仓库同时保存机械臂嵌入式固件和 MATLAB 可视化/模型工具。克隆一次即可获得固件、
串口解析程序、URDF 以及运行所需的全部 STL 网格，不依赖原开发电脑上的绝对路径。

## 目录结构

```text
.
├─ arm_dh_gravity/          ThreadX 嵌入式固件
└─ matlab_arm_visualizer/   MATLAB 实时跟踪、DH 表、URDF 和 meshes
```

- [固件说明](arm_dh_gravity/README.md)
- [MATLAB 工具说明](matlab_arm_visualizer/README.md)

MATLAB 可视化程序使用新的机械臂 URDF、DH 表和网格资源，模型路径根据程序所在目录解析。

## 固件构建

依赖 CMake、Ninja 和 ARM GNU Toolchain。以下命令从总仓库根目录执行：

```bash
cmake -S arm_dh_gravity/board/dji_c \
  -B arm_dh_gravity/build/dji_c/Debug \
  --preset Debug -DROBOT=arm -DBOARD=single
cmake --build arm_dh_gravity/build/dji_c/Debug -j
```

输出文件为 `arm_dh_gravity/build/dji_c/Debug/base.elf`。烧录和 Ozone 调试前必须先支撑
机械臂；下载、复位或调试器停核期间，单片机无法持续发送重力补偿力矩。

## MATLAB 快速验证

安装 MATLAB、Robotics System Toolbox 和 Instrument Control Toolbox，然后运行
`matlab_arm_visualizer/start_new_arm_interactive.bat` 进入 J-Link 实时跟踪与标定，或运行
`matlab_arm_visualizer/start_new_arm_offline.bat` 离线查看 URDF。

主程序会根据自身位置加载 `robot.urdf`、`meshes/` 和 DH 表；板间帧解析器也随目录提供，
克隆到其他路径后无需修改脚本路径。详细操作见 [MATLAB 工具说明](matlab_arm_visualizer/README.md)。

## 板间串口协议

当前固件通过 USART6（115200 baud，约 10 ms 一帧）发送固定 40 字节二进制帧：

```text
0xAA | LEN=36 | SEQ | J1..J7, TOOL（8 个 little-endian float32）| STATUS（uint32）| 0xFF
```

`STATUS` 使用位掩码：`bit0=保持当前姿态`，`bit1=完全跟随`。MATLAB 解析器同时兼容旧的
`LEN=32`、36 字节无状态帧。

J1~J7 均为单位 `rad` 的绝对关节角，不是增量。发送方向和发送偏置分别由固件
`apps/arm/arm_def.h` 中的 `ARM_Jx_TX_DIR`、`ARM_Jx_TX_OFFSET_RAD` 定义；这些只影响板间帧，
不改变内部关节角或重力补偿坐标。MATLAB 端直接用最新一帧覆盖显示值，不做增量累加。

第 8 个 float 是夹爪绝对位置目标（rad），初始值和上下限由 `ARM_GRIPPER_POSITION_*` 宏定义。
遥控器数组下标 0 偏离中心超过死区时改变目标位置；越过上下限后会钳位。状态位由遥控器
数组下标 6 控制：下档发送 `bit1=完全跟随`，上档、中档、离线或异常发送 `bit0=保持当前姿态`。

## 两部分的职责

- 固件负责电机反馈解码、零点和方向换算、重力补偿、安全门以及串口发送。
- MATLAB 负责协议解析、原始关节值显示及固件坐标到 URDF/CAD 坐标的可视化映射。
- MATLAB 中的 URDF 惯性参数可用于离线分析，但不会自动改写固件中的重力补偿参数。
- 修改角度协议、零点或方向时，应同时验证固件发送向量和 MATLAB 映射，避免把模型修正
  混入对外通信协议。
