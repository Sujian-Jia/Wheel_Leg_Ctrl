# 轮腿英雄底盘电控

深圳大学 RobotPilots 战队 RoboMaster 轮腿英雄。**我在 2026 年 5 月底至 2026 年 8 月初负责轮腿英雄电控。** 底盘代码从队内轮腿步兵迁移过来。跳跃、上台阶沿用原有框架，我改了参数和状态机。我独立完成了 LQR 的英雄平台适配，包括弹丸载荷变化下的质心拟合，也独立写了滚转与高度 MPC。实车调试和验证由我负责。

## 实车演示

| 跳跃 | 上两级台阶 |
| --- | --- |
| [![跳跃](assets/media/jump/cover.jpg)](assets/media/jump/demo.mp4) | [![上两级台阶](assets/media/stair/cover.jpg)](assets/media/stair/demo.mp4) |

两段实车演示均关闭滚转与高度 MPC。MPC 代码已实现，实车效果没有达到预期。

## 工程

用 Keil µVision 打开 [`Wheel_Leg_Hero.uvprojx`](MDK-ARM/Wheel_Leg_Hero.uvprojx)。下板是 STM32H723，原工程使用 ARM Compiler 5。这里保留了底盘应用层源码和 Keil 工程文件，板级初始化、电机和 IMU 驱动及报文、实车参数留在队内工程，当前版本无法编译烧录。

- [`Chassis.c`](Application/ModuleLayer/Chassis.c) 处理控制模式、跳跃和台阶状态机。
- [`Straight_Leg_Calc.c`](Application/SolvingLayer/Straight_Leg_Calc.c) 计算 LQR 的轮扭矩和虚拟腿力矩，近似质心随弹丸余量变化。[`Straight_Instance.c`](Application/ParameterLayer/Straight_Instance.c) 切换增益档，[`Link_Calc.c`](Application/SolvingLayer/Link_Calc.c) 将虚拟腿力矩和支撑力换算成关节扭矩。
- [`LaserRanging_kalman.c`](Application/DeviceLayer/LaserRanging_kalman.c) 用左右测距和车速做线性 KF，给自动跳跃提供距离估计。姿态 EKF 在原 IMU 模块里。
- [`Chassis_Roll_Height_MPC.c`](Application/SolvingLayer/Chassis_Roll_Height_MPC.c) 是默认关闭的支撑力求解器。下图画的是常用闭环，支撑力来自腿长与滚转 PID 和前馈。

[![底盘控制闭环](assets/closed-loop.svg)](assets/closed-loop.svg)

## 署名

`Chassis.c` 和 MPC 模块采用 [MIT](LICENSE-MIT.txt)。STMicroelectronics 启动文件采用 [Apache 2.0](LICENSE-APACHE.txt)。直腿模型和连杆解算沿用战队代码，原署名见源码。视频和封面用于项目展示。
