# 轮腿英雄底盘电控

深圳大学 RobotPilots 战队 RoboMaster 轮腿英雄。**我在 2026 年 5 月底至 2026 年 8 月初负责轮腿英雄电控。** 底盘代码从队内轮腿步兵迁移过来。跳跃、上台阶沿用原有框架，我改了参数和状态机。我独立完成了 LQR 的英雄平台适配，包括弹丸载荷变化下的质心拟合，也独立写了滚转与高度 MPC。实车调试和验证由我负责。

## 实车演示

### 跳跃

![跳跃频闪合成：接近、越过平台边缘、进入平台](assets/media/jump/strobe.jpg)

[跳跃视频（MP4）](assets/media/jump/demo.mp4)

### 上两级台阶

![上两级台阶：第一级频闪合成，第二级按时间分帧](assets/media/stair/sequence.jpg)

[上台阶视频（MP4）](assets/media/stair/demo.mp4)

图中时间从各段视频开头计。频闪图按场地标线做了近似对齐。

两段实车演示均关闭滚转与高度 MPC。MPC 代码已实现，实车效果没有达到预期。

## 工程

用 Keil µVision 打开 [`Wheel_Leg_Hero.uvprojx`](MDK-ARM/Wheel_Leg_Hero.uvprojx)。下板是 STM32H723，原工程使用 ARM Compiler 5。工程包含底盘应用层及 STM32CubeH7 v1.12.1 的通用 CMSIS、HAL 和 FreeRTOS 源文件。

原板 `.ioc`、`main.c` 与外设初始化、FreeRTOS 配置、电机和 IMU 接口及实车参数在队内工程。公开版可以在 Keil 中浏览源码，编译烧录需要这些文件。

- [`Chassis.c`](Application/ModuleLayer/Chassis.c) 处理控制模式、跳跃和台阶状态机。
- [`Straight_Leg_Calc.c`](Application/SolvingLayer/Straight_Leg_Calc.c) 计算 LQR 的轮扭矩和虚拟腿力矩，近似质心随弹丸余量变化。[`Straight_Instance.c`](Application/ParameterLayer/Straight_Instance.c) 切换增益档，[`Link_Calc.c`](Application/SolvingLayer/Link_Calc.c) 将虚拟腿力矩和支撑力换算成关节扭矩。
- [`LaserRanging_kalman.c`](Application/DeviceLayer/LaserRanging_kalman.c) 用左右测距和车速做线性 KF，给自动跳跃提供距离估计。姿态 EKF 在原 IMU 模块里。
- [`Chassis_Roll_Height_MPC.c`](Application/SolvingLayer/Chassis_Roll_Height_MPC.c) 是默认关闭的支撑力求解器。下图画的是常用闭环，支撑力来自腿长与滚转 PID 和前馈。

[![底盘控制闭环](assets/closed-loop.svg)](assets/closed-loop.svg)

## 署名

`Chassis.c` 和 MPC 模块采用 [MIT](LICENSE-MIT.txt)。STMicroelectronics 启动文件采用 [Apache 2.0](LICENSE-APACHE.txt)。直腿模型和连杆解算沿用战队代码，原署名见源码。视频和实车图用于项目展示。

STM32CubeH7 文件的许可见 [CMSIS Core / DSP](Drivers/CMSIS/LICENSE.txt)、[CMSIS Device](Drivers/CMSIS/Device/ST/STM32H7xx/LICENSE.md)、[STM32H7 HAL](Drivers/STM32H7xx_HAL_Driver/LICENSE.md) 和 [FreeRTOS](Middlewares/Third_Party/FreeRTOS/Source/LICENSE)。
