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
- [`Chassis_Roll_Height_MPC.c`](Application/SolvingLayer/Chassis_Roll_Height_MPC.c) 是默认关闭的支撑力求解器。启用且结果有效时，MPC 替代滚转和腿长的 PID 反馈，沿用同一套前馈与 VMC。

### 底盘控制闭环

[![底盘控制闭环](assets/closed-loop.svg)](assets/closed-loop.svg)

转向反馈修正轮扭矩，双腿同步修正虚拟腿力矩。LQR 的增益随腿长 $L$、归一化弹丸余量 $q$ 和当前增益档 $m$ 调整。图中采用默认 PID 路径。滚转 PID 修正左右腿长参考，腿长和腿速两级 PID 产生轴向力。常用接地分支中，轴向力还加上重力、侧向惯性和弹簧前馈，再与虚拟腿力矩一起送入 VMC。模式和离地状态会改变力矩分配及前馈叠加。

### 氮气弹簧前馈

我为氮气弹簧设计了两条三次拟合曲线，左右腿分别拟合。输入是当前腿长 $L_i$ 对应的归一化压缩量 $r_i$。

$$
r_i = \operatorname{clip}\!\left(\frac{L_{\max}-L_i}{L_{\max}-L_{\min}},\,0,\,1\right), \qquad i\in\{\mathrm{L},\mathrm{R}\}.
$$

$$
\begin{aligned}
F_{s,i}(r_i) &= a_{F,i}r_i^3+b_{F,i}r_i^2+c_{F,i}r_i+d_{F,i},\\
\Delta T_{f,i}(r_i) &= a_{T,i}r_i^3+b_{T,i}r_i^2+c_{T,i}r_i+d_{T,i}.
\end{aligned}
$$

$F_{s,i}$ 加在 VMC 前的腿轴向力上。$\Delta T_{f,i}$ 是前关节几何补偿的修正项，后关节使用几何补偿。关节补偿在 VMC 解算之后按电机方向叠加。弹簧模型也用于修正关节扭矩反馈，再由连杆反解估算轴向力，供离地判断使用。左右腿使用各自的拟合系数，实车标定值留在队内工程。实现见 [`Chassis_Spring_Former_Input_Calc`](Application/ModuleLayer/Chassis.c#L1109) 和 [`Chassis_Torque_Cal`](Application/ModuleLayer/Chassis.c#L3387)。

## 署名

`Chassis.c` 和 MPC 模块采用 [MIT](LICENSE-MIT.txt)。STMicroelectronics 启动文件采用 [Apache 2.0](LICENSE-APACHE.txt)。直腿模型和连杆解算沿用战队代码，原署名见源码。视频和实车图用于项目展示。

STM32CubeH7 文件的许可见 [CMSIS Core / DSP](Drivers/CMSIS/LICENSE.txt)、[CMSIS Device](Drivers/CMSIS/Device/ST/STM32H7xx/LICENSE.md)、[STM32H7 HAL](Drivers/STM32H7xx_HAL_Driver/LICENSE.md) 和 [FreeRTOS](Middlewares/Third_Party/FreeRTOS/Source/LICENSE)。
