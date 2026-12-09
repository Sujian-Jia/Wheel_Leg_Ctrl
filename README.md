# 轮腿英雄底盘电控

深圳大学 RobotPilots 战队 RoboMaster 轮腿英雄。**我在 2026 年 5 月底至 2026 年 8 月初负责轮腿英雄电控。** 底盘代码从队内轮腿步兵迁移过来。跳跃、上台阶沿用原有框架，我改了参数和状态机。我独立完成了 LQR 的英雄平台适配，包括弹丸载荷变化下的质心拟合，也独立写了 roll 与高度 MPC。实车调试和验证由我负责。

## 实车演示

<table>
  <tr>
    <td align="center" width="50%"><img src="assets/media/jump/demo.gif" width="430" alt="跳上 300 mm 高台"></td>
    <td align="center" width="50%"><img src="assets/media/stair/demo.gif" width="430" alt="连续上两级台阶"></td>
  </tr>
  <tr>
    <td align="center"><strong>跳上 300 mm 高台</strong></td>
    <td align="center"><strong>连续上两级台阶</strong></td>
  </tr>
  <tr>
    <td align="center" width="50%"><img src="assets/media/ramp/demo.gif" width="430" alt="飞坡"></td>
    <td align="center" width="50%"><img src="assets/media/slope43/demo.gif" width="430" alt="跳上 43° 坡并下 100 mm 台阶"></td>
  </tr>
  <tr>
    <td align="center"><strong>飞坡</strong></td>
    <td align="center"><strong>跳上 43° 坡、下 100 mm 台阶</strong></td>
  </tr>
</table>

GIF 由实拍视频剪出，只保留动作区间（宽 560 px、10 fps）；完整长度的视频见各小节末尾的 MP4。

### 跳跃

![跳跃频闪合成：接近、越过平台边缘、进入平台](assets/media/jump/strobe.jpg)

[跳跃视频（MP4）](assets/media/jump/demo.mp4)

### 上两级台阶

![上两级台阶：第一级频闪合成，第二级按时间分帧](assets/media/stair/sequence.jpg)

[上台阶视频（MP4）](assets/media/stair/demo.mp4)

频闪图与分帧图的时间从各段视频开头计，按场地标线做了近似对齐。

### 飞坡

[飞坡视频（MP4）](assets/media/ramp/demo.mp4)

从斜面顶端冲出后腾空，落地后继续行驶。

### 跳 43° 坡、下 100 mm 台阶

[43° 坡与下台阶视频（MP4）](assets/media/slope43/demo.mp4)

跳上 43° 斜面，沿坡面行驶到顶端，再下 100 mm 台阶。

跳跃与上两级台阶两段演示均关闭 roll 与高度 MPC。MPC 代码已实现，实车效果没有达到预期。

## 工程

用 Keil µVision 打开 [`Wheel_Leg_Hero.uvprojx`](MDK-ARM/Wheel_Leg_Hero.uvprojx)。下板是 STM32H723，原工程使用 ARM Compiler 5。工程包含底盘应用层及 STM32CubeH7 v1.12.1 的通用 CMSIS、HAL 和 FreeRTOS 源文件。

原板 `.ioc`、`main.c` 与外设初始化、FreeRTOS 配置、电机和 IMU 接口及实车参数在队内工程。公开版可以在 Keil 中浏览源码，编译烧录需要这些文件。

- [`Chassis.c`](Application/ModuleLayer/Chassis.c) 处理控制模式、跳跃和台阶状态机。
- [`Straight_Leg_Calc.c`](Application/SolvingLayer/Straight_Leg_Calc.c) 计算 LQR 的轮扭矩和虚拟腿力矩，按腿长和弹丸余量求增益，见[质心与载荷拟合](#质心与载荷拟合)。[`Straight_Instance.c`](Application/ParameterLayer/Straight_Instance.c) 切换增益档，[`Link_Calc.c`](Application/SolvingLayer/Link_Calc.c) 将虚拟腿力矩和支撑力换算成关节扭矩。
- [`LaserRanging_kalman.c`](Application/DeviceLayer/LaserRanging_kalman.c) 用左右测距和车速做线性 KF，给自动跳跃提供距离估计。姿态 EKF 在原 IMU 模块里。
- [`Chassis_Roll_Height_MPC.c`](Application/SolvingLayer/Chassis_Roll_Height_MPC.c) 是默认关闭的支撑力求解器，见[roll 与腿长 MPC](#roll-与腿长-mpc)。启用且结果有效时，MPC 替代 roll 和腿长的 PID 反馈，沿用同一套前馈与 VMC。

### 底盘控制闭环

[![底盘控制闭环](assets/closed-loop.svg)](assets/closed-loop.svg)

转向反馈修正轮扭矩，双腿同步修正虚拟腿力矩。LQR 的增益随腿长 $L$、归一化弹丸余量 $q$ 和当前增益档 $m$ 调整。图中采用默认 PID 路径。roll PID 修正左右腿长参考，腿长和腿速两级 PID 产生轴向力。常用接地分支中，轴向力还加上重力、侧向惯性和弹簧前馈，再与虚拟腿力矩一起送入 VMC。模式和离地状态会改变力矩分配及前馈叠加。

### 质心与载荷拟合

弹丸装载量变化会同时改变机体质量和质心位置，而 LQR 的增益与静态平衡点都按「机体质量集中在质心」建模。载荷比例因此和腿长一样，成为需要显式调度的变量。

[![质心与载荷拟合：静态平衡受力图，以及增益拟合从离线采样到板上求值的流程](assets/centroid-fit.svg)](assets/centroid-fit.svg)

设单发弹丸质量 $m_p$、满载数量 $N_{\max}$、当前余弹 $n$、空仓机体质量 $M_0$，归一化余弹与机体总质量为

$$
q=\min\left(1,\max\left(0,\frac{n}{N_{\max}}\right)\right),\qquad M(q)=M_0+n\cdot m_p
$$

质心相对髋关节转轴的偏移在空仓与满仓两点之间按 $q$ 插值：纵向偏移 $c_x$ 向前为正，竖向偏移 $c_z$ 向上为正。

$$
\begin{aligned}
c_x(q)&=c_{x,0}+q\left(c_{x,1}-c_{x,0}\right)\\
c_z(q)&=c_{z,0}+q\left(c_{z,1}-c_{z,0}\right)
\end{aligned}
$$

两点插值对应弹丸在弹仓内沿纵向依次消耗的假设，两个端点的质心由 SolidWorks 质量属性给出。

#### 静态平衡点

机体 pitch 参考为 0。取轮地接触点为矩心，接触力过矩心，不产生力矩。腿的等效质量 $m_l$ 按质心位于腿长中点处理。腿相对竖直方向的倾角为 $\theta$（顺时针为正）时，重力对接触点的合力矩为零：

$$
M(q) g \left(L\sin\theta+c_x\right)+\frac{1}{2}m_l g L\sin\theta=0
$$

整理得到平衡角以及工作点处的髋关节静态力矩

$$
\sin\theta_{eq}=-\frac{M(q) c_x(q)}{\left(M(q)+\frac{1}{2}m_l\right)L},\qquad T_{p,eq}=M(q) g c_x(q)
$$

$c_z$ 与重力的力臂正交，只改变竖直方向的载荷，不进入俯仰力矩平衡，所以上式只用到 $c_x$。同一腿长下 $c_x$ 随 $q$ 变化，平衡角和静态补偿都不再是常数。

这两个量同时是离线模型的线性化中心：在每个 $(L,q)$ 采样点上，模型在 $(\theta_{eq},0,\theta_b=0)$ 处求状态矩阵 $A$ 和输入矩阵 $B$，再由 Riccati 方程解出该点的增益。静态补偿是否叠加到控制目标由编译开关决定，默认只作为线性化工作点使用。

#### 增益拟合

把每个采样点的增益写成腿长与余弹的函数，每一项取 8 项基函数：

$$
K_{ij}(L,q)=\sum_{k=0}^{3}a_{ij,k}L^k+q\sum_{k=0}^{3}b_{ij,k}L^k,\qquad
\Phi(L,q)=\left[1, L, L^2, L^3, q, qL, qL^2, qL^3\right]^{T}
$$

即 $K_{ij}=\Phi^{T}c_{ij}$，系数由离线增益样本做最小二乘得到：

$$
c_{ij}=\Phi^{+}y_{ij}
$$

$K$ 是 2 行 6 列，行对应轮端力矩 $T_w$ 和髋关节力矩 $T_p$，列对应 6 个状态量，共 12 项、每项 8 个系数。基函数里 $q$ 的一次项对应质量和质心随载荷线性变化，对 $L$ 取到三次是为了覆盖整个腿长行程上增益的弯曲。板上每个控制周期按当前腿长和余弹重算这 12 项，共 96 次乘加，不查表也不插值。

状态机还会整档切换系数：正常平衡、自动跳跃判断和落地缓冲各有一组 8 项系数，切换时整表复制，拟合形式不变，见 [`Chassis_K_Profile_Update`](Application/ModuleLayer/Chassis.c#L1317) 和 [`Straight_Leg_Set_K_Profile`](Application/ParameterLayer/Straight_Instance.c#L95)。

#### 运行时的调用顺序

[`Chassis_Data_Update`](Application/ModuleLayer/Chassis.c#L842) 每周期先用裁判系统余弹更新载荷，再切换增益档，最后按当前腿长重算 $K$：

- [`Straight_Leg_Body_Param_Update`](Application/SolvingLayer/Straight_Leg_Calc.c#L176) 更新载荷比例、机体质量和质心偏移。
- [`Straight_Leg_Equilibrium_Update`](Application/SolvingLayer/Straight_Leg_Calc.c#L251) 按力矩平衡求平衡角和髋关节静态力矩。
- [`K_Matrix_Fitting_Update`](Application/SolvingLayer/Straight_Leg_Calc.c#L414) 按 8 项基函数重算 12 项增益。

载荷质量还进入支撑力的重力前馈，每条腿分到 $0.5\left(m_{all}+n\cdot m_p\right)$。基数取整车质量而不是机体质量，是实车调试后的取舍，见 [`Chassis_Link_Feedforward_Cal`](Application/ModuleLayer/Chassis.c#L5240)。

### roll 与腿长 MPC

roll 和腿长的默认反馈是两路 PID。roll PID 比较 roll 角与目标，输出按腿方向系数叠加到左右腿长目标上，形成差动；腿长目标经位置环（带积分分离）转成速度目标，再由速度环转成沿腿方向的力。这个力与重力、侧向惯性和氮气弹簧前馈相加，才构成两条腿的轴向支撑力 `F_bl`。

roll 与高度 MPC 是替换这两路反馈的可选分支，默认关闭（`ROLL_HEIGHT_MPC_ENABLE = 0`）。它不经过腿长目标，直接解出左右腿的支撑力。状态取平均腿长、差动腿长、roll 以及它们的变化率，输入取同向力和差动力：

$$
h=\frac{l_L+l_R}{2},\qquad \delta=\frac{l_L-l_R}{2},\qquad u_c=\frac{F_L+F_R}{2},\qquad u_d=\frac{F_L-F_R}{2}
$$

三个通道各自是一个带阻尼的二阶环节：

$$
\begin{aligned}
\ddot{h}&=\frac{2}{M}u_c-d_h\dot{h}\\
\ddot{\varphi}&=\frac{2r}{I_{xx}}u_d-d_\varphi\dot{\varphi}\\
\ddot{\delta}&=k_\delta u_d-d_\delta\dot{\delta}
\end{aligned}
$$

这里的 $M$ 是整车支撑质量，半轮距 $r$ 与绕车体纵轴的转动惯量 $I_{xx}$ 由车体参数给定。离散化前先按各自的量程把状态和输入归一化，让 $Q$ 与 $R$ 落在同一数量级。代价函数在 $N$ 步预测上累加状态、输入和输入变化率，末端再补一个终端项：

$$
J=\sum_{k=0}^{N-1}\left(x_k^{T}Qx_k+\left(u_k-u_{ref}\right)^{T}R\left(u_k-u_{ref}\right)+\Delta u_k^{T}R_d\Delta u_k\right)+x_N^{T}Q_fx_N
$$

腿长的上下限不写成硬约束，而是在逼近边界时加二次罚函数，避免接触冲击时无解；力上限和每步坡度在迭代中投影处理，单腿反馈力上限在输出前按比例缩放。

求解器是带回溯线搜索的投影梯度法：以上一拍解平移后的序列作初值，每步沿代价梯度走一步再投影回约束集，代价不降就折半步长。预测步数最多 20 步，并按 `call_divider` 降频调用，两次求解之间保持上一拍的力。

MPC 有效时写入与 PID 相同的 `force->F`，并把 `F_roll` 清零，前馈和 VMC 完全不变；输入非有限、求解失败或未使能时返回无效，调用方退回 PID。roll 角速度优先用 IMU 测量，符号按姿态模块「左倾为正」的约定取反，没有测量时用差分加低通。

这一段仍是原型：使能条件直接返回 1，模式、接地和卡滞判断留在注释里；roll 转动惯量是临时估计；pitch 角速度到差动力的前馈系数为 0，等串轴辨识后再改。实车上 MPC 没有调到优于 PID 的效果，两段演示都关掉了它。

### 氮气弹簧前馈

我为氮气弹簧设计了两条三次拟合曲线，左右腿分别拟合。输入是当前腿长 $L_i$ 对应的归一化压缩量 $r_i$，下标 $i$ 表示左腿或右腿。

$$
r_i = \min\left(1,\max\left(0,\frac{L_{\max}-L_i}{L_{\max}-L_{\min}}\right)\right)
$$

$$
\begin{aligned}
F_{s,i}(r_i) &= a_{F,i}r_i^3+b_{F,i}r_i^2+c_{F,i}r_i+d_{F,i},\\
\Delta T_{f,i}(r_i) &= a_{T,i}r_i^3+b_{T,i}r_i^2+c_{T,i}r_i+d_{T,i}.
\end{aligned}
$$

两条拟合曲线分别给出加在 VMC 前的弹簧轴向力和前关节几何补偿的修正量。后关节使用几何补偿。关节补偿在 VMC 解算之后按电机方向叠加。弹簧模型也用于修正关节扭矩反馈，再由连杆反解估算轴向力，供离地判断使用。左右腿使用各自的拟合系数，实车标定值留在队内工程。实现见 [`Chassis_Spring_Former_Input_Calc`](Application/ModuleLayer/Chassis.c#L1109) 和 [`Chassis_Torque_Cal`](Application/ModuleLayer/Chassis.c#L3387)。

## 署名

`Chassis.c` 和 MPC 模块采用 [MIT](LICENSE-MIT.txt)。STMicroelectronics 启动文件采用 [Apache 2.0](LICENSE-APACHE.txt)。直腿模型和连杆解算沿用战队代码，原署名见源码。视频和实车图用于项目展示。

STM32CubeH7 文件的许可见 [CMSIS Core / DSP](Drivers/CMSIS/LICENSE.txt)、[CMSIS Device](Drivers/CMSIS/Device/ST/STM32H7xx/LICENSE.md)、[STM32H7 HAL](Drivers/STM32H7xx_HAL_Driver/LICENSE.md) 和 [FreeRTOS](Middlewares/Third_Party/FreeRTOS/Source/LICENSE)。
