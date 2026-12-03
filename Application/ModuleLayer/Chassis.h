#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "RM_motor.h"
#include "DM_motor.h"
#include "Link_Calc.h"
#include "PID_Instance.h"
#include "chassis_motor.h"
#include "Chassis_Posture.h"
#include "Straight_Leg_Calc.h"

// 底盘模式枚举
typedef enum {
    C_Sleep = 0,

    C_Follow,                   // 1 跟随
    C_Boss,                     // 2 控制底盘
    C_Rescue,                   // 3 自救
    C_Manual_Rescue,            // 4 手动自救
    C_Cycle,                    // 5 小陀螺
    C_Outpost,                  // 6 前哨站模式，坐下但腿长/腿角闭环控制

    C_Test,                     // 7 测试模式
    C_SitDown,                  // 8 底盘卸力

    C_Jump,                     // 9 跳跃
    C_KNEE_STRIKE,              // 10 磕膝上台阶
    C_JUMP_THEN_KNEE_STRIKE,    // 11 跳跃上一级、磕膝上二级
    C_JUMP_AND_MID,             // 12 跳+中腿长下台阶
    C_RTS                       // 13 收腿下二级台阶

} Chassis_Mode_e;

// 设备状态结构体
typedef struct Chassis_state_struct_t {
    dev_work_state_t sd_state;      // 关节状态，枚举变量
    dev_work_state_t wheel_state;   // 轮毂状态，枚举变量
} Chassis_state_t;

// 遥控器输入结构体
typedef struct Chassis_Rc_Input_struct_t {
    int16_t ch3_now; // 前后
    int16_t ch3_last;
    int16_t ch2_now; // 腿长
    int16_t ch2_last;
    int16_t ch1_now; // 头pitch
    int16_t ch1_last;
    int16_t ch0_now; // 偏航
    int16_t ch0_last;

    float w_now;
    float w_last;
    float a_now;
    float a_last;
    float s_now;
    float s_last;
    float d_now;
    float d_last;

} Chassis_Rc_Input_t;

// 键盘输入结构体
typedef struct Chassis_Key_Input_struct_t {
    int16_t w_now;
    int16_t w_last;
    int16_t s_now;
    int16_t s_last;

    int16_t keyboard_forward_speed;         // 键盘控制时的前进/后退基础移速目标值 (基于W键与S键的差值算得)
    int16_t keyboard_forward_speed_last;    // 上一时刻的键盘前进移速，用于步进限幅滤波（减缓速度突变）
    int16_t keyboard_lateral_speed;         // 键盘控制时的左/右侧横移基础速度目标值 (基于A键与D键的差值算得)
    int16_t keyboard_lateral_speed_last;    // 上一时刻的键盘侧向移速
} Chassis_Key_Input_t;

// 底盘目标值结构体
typedef struct Chassis_Target_struct_t {

    float thetal_l;
    float thetal_r;
    float thetal_by_length;     // 平均腿长到thetal目标值的线性映射结果

    float vir_phi0_l;          // 弧度制
    float vir_phi0_r;          // 弧度制
    float vir_phi0d1_l;        // 弧度制
    float vir_phi0d1_r;        // 弧度制
    float vir_phi0_l_degree;   // 度数制
    float vir_phi0_r_degree;   // 度数制
    float vir_phi0d1_l_degree; // 度数制
    float vir_phi0d1_r_degree; // 度数制

    float thetald1;
    float s;
    float sd1;
    float thetab;
    float thetabd1;

    float velocity_y; // 小陀螺时使用
    float limit_v;
    float yaw_v_degree;
    float yaw_degree; // 参考量可能是imu角度，也可能是机械角度
    float roll;
    float leg_length_r;
    float leg_length_l;

    float leg_length_r_before; // 离地前腿长
    float leg_length_l_before; // 离地前腿长

} Chassis_Target_t;

typedef struct
{
    /*竖直力begin*/
    float F_gravity;       // 腿部、机体重力补偿力
    float F_inertial;      // 侧向惯性补偿力
    float F_roll;          // roll轴补偿力
    float F;               // 保持腿长力，pid，伸腿为正
    float F_support;       // 支持力
    float F_Manual_Rescue; // 手动自救竖直力
    float F_bl_target;     // 目标竖直方向力，外部目标值获取API
    float F_spring_feedforward; // 竖直方向弹簧前馈力
    /*竖直力end*/

    /*关节力begin*/
    float Tp_sync;              // 双腿协调
    float Tp_LQR;               // LQR输出转矩
    float Leg_Gravity_Torque;   // 自救时腿部重力力矩补偿
    float Tp_rescue;            // 自救虚拟关节力
    float Tp_target;            // 目标转矩，外部目标值获取API

    float Tp_vir_phi0;          // 测试或自救用
    float Tp_vir_phi0_d1;       // 测试或自救用
    /*关节力end*/

    /*氮气弹簧前馈*/
    float T_Spring_Compensation_Front;
    float T_Spring_Compensation_Back;

    /*关节电机实际输出力矩*/
    float Sd_F_Torque;
    float Sd_B_Torque;

    /*驱动轮力矩begin*/
    float Tw_turn;
    float Tw_LQR;
    float Tw_target;
    /*驱动轮力矩end*/

} Leg_force_t;

typedef struct
{
    Link_t          *Link;               // 五连杆解算、VMC，定义见 Link_Calc.h
    Straight_Leg_t  *Straight;  // 直腿模型，包含状态信息、控制量等，定义见 Straight_Leg_Calc.h
    Leg_force_t     *force;     // 直腿模型的力，包含竖直力、关节力等

    uint8_t off_ground_cnt; // 连续低支持力计数
    uint8_t on_ground_cnt; // 连续高支持力计数
		bool off_ground;      // 离地锁存状态

    float K_Leg_Gravity_Torque; // 自救时腿部重力力矩补偿系数

} Leg_Unit_t;

// 氮气弹簧补偿信息结构体
typedef struct
{
    float springForce;                   // 氮气弹簧力 N 
    float d_BigLeg;                      // 中轴 到 大腿与氮气弹簧连接点 的距离
    float angle_cauchy;                  // 中轴 到 大腿与氮气弹簧连接线 与 氮气弹簧力方向 的夹角（单位°）
    // float degree_cauchy;                 // 中轴 到 大腿与氮气弹簧连接线 与 氮气弹簧力方向 的夹角（弧度制）
    float m_length;                      // 大腿中间的那根传导力到小腿的杆的上段长度
    float n_length;                      // 大腿中间的那根传导力到小腿的杆的下段长度
    float k_length;                      // 大腿与小腿连接点 与 氮气弹簧连接到小腿的点的距离
    float j_length;                      // 大腿与小腿连接点 与 顺着小腿方向往上那根连杆的终点的距离
    float Knee_joint_leg_length;         // 膝关节腿长度、小加工件长度(单位:m)
    float k_compensation_knee_joint_leg; // 用于补偿氮气弹簧增压比
} Spring_compensation_info_t;

typedef struct
{
    float l0_length_kp;
    float l0_length_speed_kp;
    float l0_length_outmax;
    float l0_length_speed_outmax;
} Chassis_pid_init_parament_t; // 存储最开始的pid参数


/*==================== 小陀螺配置 begin ====================*/
typedef struct
{
    /* ====== 通用参数 ====== */
    float target_yaw_v_degree; // 小陀螺目标角速度 (deg/s)，由Cycle_Target_Process计算

    /* ====== 匀速小陀螺配置 ====== */
    float high_cap_constant_speed; // 匀速小陀螺目标速度 (deg/s)
    float low_cap_constant_speed;

} Chassis_cycle_info_t;
/*==================== 小陀螺配置 end ====================*/

/*==================== 跳跃配置 begin ====================*/
typedef enum {
    J_IDLE,

    J_AUTO_CHECK, // 1 自动跳跃条件判断
    J_AUTO_EXIT,  // 2 距离不足，退出自动跳跃模式

    J_COMPRESS,    // 3 压缩
    J_EXTEND,      // 4 伸腿
    J_RETRACT,     // 5 收腿
    J_PRE_LANDING, // 6 伸腿准备落地
    J_LANDING,     // 7 缓冲

    Jump_Step_Num,

} Jump_Step_e;

typedef struct
{
    Jump_Step_e jump_step;

	bool jump_land_flag;        // 跳跃着陆标志，用于切换 K 矩阵
    
    float auto_jump_distance;          // 测距模块测得的距离
    float auto_jump_speed;             // 由轮毂转速得到的车速，建议用绝对值
		
    uint16_t AUTO_EXIT_tick;
    uint16_t COMPRESS_tick;
    uint16_t EXTEND_tick;
    uint16_t RETRACT_tick;
    uint16_t PRE_LANDING_tick;
    uint16_t LANDING_tick;
		
    bool r_offground;
    bool l_offground;

    float l0_average;
    float Minimum_l0_range; // 收腿阶段完成判断容差阈值
    float Max_l0_range;     // 伸腿阶段完成判断容差阈值
    float Landing_l0_range;

    //自动跳跃相关
    bool auto_jump_enable;              // 自动跳跃模式使能
    float auto_jump_distance_start_th;  // 起跳距离阈值：距离小于等于该值才允许起跳
    float auto_jump_distance_end_th;    // 起跳距离阈值：距离大于等于该值才允许起跳
    float auto_jump_distance_exit_th;   // 退出距离阈值：距离小于该值立即退出自动跳跃
    float auto_jump_speed_start_th;     // 起跳速度阈值：速度大于等于该值才允许起跳

    
    uint16_t Max_AUTO_EXIT_tick;
    uint16_t Max_COMPRESS_tick;
    uint16_t Max_EXTEND_tick;
    uint16_t Max_RETRACT_tick;
    uint16_t Max_PRE_LANDING_tick;
    uint16_t Max_LANDING_tick;

    float J_COMPRESS_length_target; // TAR_LEG_LENGTH_INITIAL 到目标腿长
    float J_EXTEND_length_target;
    float J_RETRACT_length_target;
    float J_PRE_LANDING_length_target;
    float J_LANDING_length_target;
    

    float IDLE_length_kp;
    float IDLE_length_speed_kp;
    float IDLE_length_outmax;
    float IDLE_length_speed_outmax;

    float COMPRESS_length_kp;
    float EXTEND_length_kp;
    float RETRACT_length_kp;
    float PRE_LANDING_length_kp;
    float LANDING_length_kp;
    float LANDING_length_speed_kp;

} Chassis_Jump_t;
/*==================== 跳跃配置 end ====================*/

/*==================== Knee_Strike Config Begin ====================*/
typedef enum {
    Knee_IDLE,
    Knee_Stand_High,
    Knee_RETRACT,
    Knee_Strike_Num,
} KNEE_STRIKE_Step_e;

typedef enum {
    JK_IDLE,
    JK_COMPRESS,    // 压缩
    JK_EXTEND,      // 伸腿
    JK_RETRACT_1,   // 收腿
    JK_PRE_LANDING, // 伸腿准备落地
    JK_LANDING,     // 缓冲

    JK_Stand_High,
    JK_RETRACT_2,
    JK_Strike_Num,
} JUMP_THEN_KNEE_STRIKE_Step_e;

typedef struct
{
    

    float Minimum_l0_range;
    float Max_l0_range;
    float Idle_tick;
    float Max_Stand_High_tick;
    float Max_RETRACT_tick;

    float l0_average;
    float thetal_average;
    float Stand_High_tick;
    float RETRACT_tick;
    float thetal_threshold;
    float thetal_diff_max;          // 两腿thetal差值上限，超过则不触发收腿
    float speed_threshold;          // 速度下限，低于此阈值不触发收腿
    float IDLE_length_kp;
    float RETRACT_length_kp;
    
    uint16_t knee_strike_exit_tick;    // 退出KNEE_STRIKE后的计时器
    bool knee_strike_exit_flag;     // 收腿限轮毂扭矩

    KNEE_STRIKE_Step_e KNEE_STRIKE_step;
    JUMP_THEN_KNEE_STRIKE_Step_e JUMP_THEN_KNEE_STRIKE_Step;
} Chassis_Knee_Strike_t;
/*==================== Knee_Strike Config End ====================*/

/*==================== JUMP_AND_MID Config Begin ====================*/
typedef enum {
    JAM_IDLE,
    JAM_COMPRESS,    // 压缩
    JAM_EXTEND,      // 伸腿（跳）
    JAM_RETRACT,     // 收腿滞空
    JAM_PRE_LANDING, // 伸腿准备落地
    JAM_LANDING,     // 缓冲
    JAM_Step_Num,
} JUMP_AND_MID_Step_e;

typedef struct
{
    bool r_offground;
    bool l_offground;
    float l0_average;
    float Minimum_l0_range; // 收腿完成判断容差阈值
    float Max_l0_range;     // 伸腿完成判断容差阈值
    float Landing_l0_range; // 落地完成判断容差阈值

    float JAM_COMPRESS_target_length;    // 压缩腿阶段目标腿长
    float JAM_EXTEND_target_length;      // 伸腿阶段目标腿长
    float JAM_RETRACT_target_length;     // 收腿滞空阶段目标腿长
    float JAM_PRE_LANDING_target_length; // 伸腿准备落地阶段目标腿长
    float JAM_LANDING_target_length;     // 落地阶段目标腿长

    uint16_t jump_tick;
    uint16_t COMPRESS_tick;
    uint16_t EXTEND_tick;
    uint16_t RETRACT_tick;
    uint16_t PRE_LANDING_tick;
    uint16_t LANDING_tick;

    uint16_t Max_COMPRESS_tick;
    uint16_t Max_EXTEND_tick;
    uint16_t Max_RETRACT_tick;
    uint16_t Max_PRE_LANDING_tick;
    uint16_t Max_LANDING_tick;
    uint16_t Max_Both_Onground_tick; // 两腿同时在地面(不离地)的最长容忍时间，超过则进入下一阶段
    float IDLE_length_kp;
    float IDLE_length_speed_kp;
    float IDLE_length_outmax;
    float IDLE_length_speed_outmax;

    float COMPRESS_length_kp;
    float EXTEND_length_kp;
    float RETRACT_length_kp;
    float PRE_LANDING_length_kp;
    float LANDING_length_kp;

    JUMP_AND_MID_Step_e JUMP_AND_MID_step; // 跳+中腿长状态机步
    uint16_t JUMP_AND_MID_tick;            // 跳+中腿长总计时
    uint16_t Max_JUMP_AND_MID_tick;        // 最大计时
} Chassis_Jump_And_Mid_t;
/*==================== JUMP_AND_MID Config End ====================*/

/*==================== RTS Config Begin ====================*/
typedef enum {
    RTS_IDLE,
    RTS_Rising,         // 抬腿递增阶段
    RTS_Front_Swing,    // 撞台阶，机体前摆
    RTS_Retract,        // 收腿
    RTS_Landing,        // 着陆缓冲
    RTS_Step_Num
} RTS_Step_e;

typedef struct {
    float front_swing_leg_length;  // 前摆状态，目标腿长
    float retract_leg_length;      // 收腿腿长
    float landing_leg_length;      // 着陆状态，目标腿长
    float swing_pitch_threshold;    // 前摆 pitch 判断阈值
		

    uint16_t max_rising_time;       // 伸腿最大时间
    uint16_t max_front_swing_time;  // 最大检测撞台阶时间
    uint16_t max_retract_time;      // 收腿最大时间
    uint16_t max_landing_time;      // 落地缓冲最大时间

    float RTS_retract_length_kp;            // 收腿阶段腿长kp
    float RTS_landing_length_kp;            // 着陆阶段腿长kp

    // float front_angle;             // 前摆角度（云台朝前时使用）
    // float behind_angle;            // 后摆角度（云台朝后时使用）
    // float front_threshold;         // 前摆检测阈值
    // float behind_threshold;        // 后摆检测阈值
    // float sd1_speed_reduced;       // sd1目标速度折扣系数
    // float theta_offset;            // 前摆状态theta目标偏移量
    // uint16_t front_swing_timeout;  // 前摆状态超时时间（ms）
    // uint16_t min_front_swing_time; // 前摆状态最短持续时间，让腿有时间前摆
    
    // float encoder_speed_threshold; // 两轮encoder速度绝对值判断阈值
    // float theta_threshold_offset;  // theta角度超出初始值的偏移阈值
} RTS_Config_t;

// RTS_Var_t 中间变量结构体（新增）
typedef struct {
    RTS_Step_e rts_step;        // 当前RTS状态机步
    // uint32_t rts_tick;          // RTS总计时

    uint16_t rising_tick;       // 抬腿递增计时
    uint16_t front_swing_tick;  // 前摆状态计时
    uint16_t retract_tick;      // 收腿状态时间
    uint16_t landing_tick;      // 着陆状态计时
		
		float debug_pitch;

    // float initial_theta_target; // 初始目标摆杆角度
    // float initial_leg_length;   // 初始腿长
} RTS_Var_t;

// Chassis_Retract_to_Second_Step_Info_t 完整结构体（新增）
typedef struct {
    RTS_Config_t config;
    RTS_Var_t var;
} Chassis_Retract_to_Second_Step_Info_t;
/*==================== RTS Config End ====================*/

/*==================== Rescue Config Begin ====================*/
// 自救步骤
typedef enum {
    Reset = 0,                   // 收腿后、调LQR、清标志位、屏蔽一会自救
    ForwardFlip_and_L_Rollover,  // 前翻，左翻，仅左腿前摆，右腿不动，机体Roll回正后进`ForwardFlip`
    ForwardFlip_and_R_Rollover,  // 前翻，右翻，仅右腿前摆，左腿不动，机体Roll回正后进`ForwardFlip`
    BackwardFlip_and_L_Rollover, // 后翻，左翻，仅左腿后摆，右腿不动，机体Roll回正后进`BackwardFlip`
    BackwardFlip_and_R_Rollover, // 后翻，右翻，仅右腿后摆，左腿不动，机体Roll回正后进`BackwardFlip`
    L_Rollover,                  // Pitch正常，左翻，仅左腿后摆，右腿不动，机体Roll回正后进`PRNormalBackwardLeg`
    R_Rollover,                  // Pitch正常，右翻，仅右腿后摆，左腿不动，机体Roll回正后进`PRNormalBackwardLeg`
    ForwardFlip,                 // 前翻，腿前摆 ，机体回正后进`PRNormalBackwardLeg`
    BackwardFlip,                // 后翻，腿后摆
    PRNormalBackwardLeg,         // 机体Pitch、Roll正常，腿后摆头归正
    CorrectGimbalDirection,      // 等待云台yaw归正到0°
    RetractLegs,                 // 平躺、腿后摆偏上一点位置、收腿

} Rescue_state_machine_e;

typedef struct
{
    float pitchForwardFlipThreshold;              // 前翻pitch判断阈值
    float pitchBackwardFlipThreshold;             // 后翻pitch判断阈值
    float pitchNormalThreshold;                   // pitch正常判断阈值，主要用于前翻时从前摆腿切换到后摆腿 以及头归位
    float rollRightRolloverThreshold;             // 右侧翻roll判断阈值，左腿腾空
    float rollLeftRolloverThreshold;              // 左侧翻roll判断阈值，右腿腾空
    float thetalForwardThreshold;                 // 腿前伸theta角度自救判断阈值
    float thetalBackwardThreshold;                // 腿后伸theta角度自救判断阈值
    float thetaBackwardRetractLegThreshold;       // 腿后摆 收腿theta角度判断阈值
    float phi0PRNormalBackwardSpeed;              // 自救最后一步腿phi0后摆速度，单位：°/s
    float phi0ForwardFlipSpeed;                   // 前翻自救腿phi0前摆速度，单位：°/s
    float phi0BackwardFlipSpeed;                  // 后翻自救腿phi0后摆速度，单位：°/s
    float retractLegLengthTolerance;              // 收腿成功判断容忍度
    uint16_t RetractLegsTimeoutPeriod;            // *** 平躺收腿超时时间
    uint16_t PRNormalBackwardLegTimeoutPeriod;    // *** Pitch正常，腿后摆，头归正超时时间
    uint16_t CorrectGimbalDirectionTimeoutPeriod; // *** 等待云台yaw归正超时时间
    uint16_t RolloverTimeoutPeriod;               // roll侧翻超时时间
    uint16_t ForwardFlipTimeoutPeriod;            // 前翻到pitch正常超时时间
    uint16_t BackwardFlipTimeoutPeriod;           // 后翻到pitch正常超时时间

} Chassis_Rescue_config_t; // 自救动作阈值配置结构体

// 自救动作信息结构体
typedef struct
{
    uint32_t unknown_posture_cnt;           // 进入未知姿态计数
    uint32_t stateMacineTimelineTick;       // 状态机时间戳，用于超时退出

    Rescue_state_machine_e rescue_state_mac;
    Chassis_Rescue_config_t rescue_config;
} Chassis_Rescue_info_t;
/*==================== Rescue Config End ====================*/

/*==================== Manual Rescue Config Begin ====================*/
// 手动自救模式配置参数
typedef struct {
    float phi0d1_speed_abs; // 两腿摆角目标速度绝对值
    float F_change_speed;   // 目标腿竖直力增加速度，默认50N/s
    float F_max;            // 腿部竖直力限幅最大值
    float F_min;            // 腿部竖直力限幅最小值
} Manual_Rescue_Config_t;

// 手动自救模式中间变量
typedef struct {
    float F_target_r;          // 右腿目标腿部竖直力
    float F_target_l;          // 左腿目标腿部竖直力

    uint8_t z_key_count;       // Z键连续按下计数
    uint32_t z_key_last_time;  // 上次Z键按下时间
    uint8_t ctrl_pressed_last; // 上次Ctrl键状态（用于检测跳变）
} Manual_Rescue_Var_t;

// 手动自救模式完整结构体
typedef struct {
    Manual_Rescue_Config_t config;
    Manual_Rescue_Var_t var;
} Chassis_manual_rescue_info_t;
/*==================== Manual Rescue Config End ====================*/

/*==================== Power Limit Config Begin ====================*/
typedef struct
{
    bool mid_offground_low_speed_flag;      //  飞坡或下台阶时sd1给0防止过冲，落地后限制目标速度

    float a;
    float Nf;
    float kk;
    float power_limit;
    float Tw_Enable;
    float Tp_Big;
    float turn_limit_high_buffer_threshold; // 转向力矩比例限制缓冲能量阈值
    float turn_limit_mid_buffer_threshold;  // 转向力矩平方限制缓冲能量阈值
    float turn_limit_low_buffer_threshold;  // 转向力矩立方限制缓冲能量阈值
    float k_buffer_limit;                   // 根据缓冲能量算出来的系数
    float k_cap_capacity_scale_limit;       // 此系数乘以超电容量比例=k_cap_limit
    float k_cap_limit;                      // 缓冲能量算出的系数
    float k_turn_power_limit;               // 根据剩余缓冲能量、超电容量比例算出来的转向力矩限制系数
} Chassis_Power_Limit_t;

typedef struct {
    float k_i2;
    float k_iw;
    float k_w2;
    float a;               // 常数
    float k_torque_to_LSB; // Nm转化为电流命令数值单位的系数
} Model_Power_Limit_config_t;

typedef struct {
    float measure_i;
    float measure_w;
    float tx_i;      // 要发送的原始电流
    float max_power; // 最大允许功率
} Model_Power_Limit_input_var_t;

typedef struct {
    float limited_i; // 最大功率限制后的电流
    float limited_torque;
    float predicted_power; // 预测功率
} Model_Power_Limit_output_var_t;

typedef struct {
    float term_i2; // i2项输出
    float term_iw;
    float term_w2;

} Model_Power_Limit_Mid_var_t;

typedef struct {
    Model_Power_Limit_input_var_t input_var;
    Model_Power_Limit_output_var_t output_var;
    Model_Power_Limit_Mid_var_t mid_var;
} Model_Power_Limit_var_t;

typedef struct {
    Model_Power_Limit_config_t config;
    Model_Power_Limit_var_t var;
} Chassis_Model_Power_Limit_Info_t;
/*==================== Power Limit Config End ====================*/

/*==================== 卡腿检测和处理 begin ====================*/
typedef struct
{
    /* 配置 */
    float torque_th;        // 判断堵转力矩
    float speed_th;         // 车速阈值
    float theta_th;         // 腿角阈值

    uint16_t cnt_max;       // 持续时间

    /* 状态 */
    uint16_t cnt_l;
    uint16_t cnt_r;

    bool stuck_l;  
    bool stuck_r;

    /* 处理量 */
    float length_offset;    // 卡腿时额外增加腿长
    float length_add_speed; // 腿长增加速度

} Chassis_Stuck_Info_t;
/*==================== 卡腿检测和处理 end ====================*/

typedef struct
{
    uint16_t time_stop_sd1_after_landing; // 中腿长离地触地后禁止给速度时间配置，防止前冲
    float thetal_length_linear_k;         // 平均腿长到thetal目标值的线性斜率
    float thetal_length_linear_b;         // 平均腿长到thetal目标值的线性截距
    float cycle_thetal_l_target;          // 左腿小陀螺摆杆角度目标值
    float cycle_thetal_r_target;          // 右腿小陀螺摆杆角度目标值

    // float cycle_length_l_target;          // 小陀螺低腿长目标值
    // float cycle_length_h_target;          // 小陀螺高腿长目标值
    float cycle_length_l_offset;          // 小陀螺左腿长偏移量
    float cycle_length_r_offset;          // 小陀螺右腿长偏移量

    float cycle_thetab_target;            // 小陀螺thetab目标值
//    float Mid_Leg_Max_Speed;              // 中腿长时最大直行速度
    float max_thetab_err;                 // thetab状态误差限幅处理

    float sd1_acc_limit_short_leg;   // 短腿时，目标速度允许偏离测量速度的最大值
    float sd1_acc_limit_long_leg;    // 长腿时，目标速度允许偏离测量速度的最大值
	float pitch_err_max_low_speed;     // 低速时pitch误差限幅，单位°
    float pitch_err_max_high_speed;    // 高速时pitch误差限幅，单位°
    float pitch_err_limit_speed;       // 到达该速度后使用最小err_max，单位m/s

    float pitch_speed_limit_start_degree; // pitch小于该角度不限制速度，单位°
    float pitch_speed_limit_end_degree;   // pitch达到该角度时使用最小速度比例，单位°
    float pitch_speed_limit_min_rate;     // pitch过大时的最小目标速度比例

    float pitch_err_threshold_deg;   // 误差阈值（°）
    float pitch_err_max_deg;         // 误差饱和值（°）
    float leg_reduction_ratio;       // 最大缩减比例

    float speed_ratio;

} Chassis_etc_config_t; // 杂项配置结构体

/*底盘结构体*/
typedef struct Chassis_struct_t {
    uint16_t damping_delay_cnt;

    Chassis_Mode_e mode;                // 底盘模式
    Chassis_Mode_e last_mode;           // 上一时刻底盘模式
    Chassis_state_t *state;              // 底盘设备状态

    Motor_RM_Group_t            *Wheel;             // 轮毂电机
    Motor_DM_Group_t            *Sd;                // 关节电机
    Leg_Unit_t                  *Leg_Unit[Leg_Num]; // 五连杆和直腿模型等信息
    Chassis_Posture_t           *Posture;           // 底盘（机体）姿态信息
    Spring_compensation_info_t  *spring_c_info;     // 氮气弹簧补偿信息

    Chassis_Rc_Input_t          *rc_input;          // 遥控器输入
    Chassis_Key_Input_t         *key_input;         // 键盘输入
    Chassis_Target_t            *target;            // 底盘目标值
    Chassis_Pid_t               *chassis_PID;       // 底盘相关PID参数，定义见 PID_Instance.h
    Chassis_pid_init_parament_t *pid_init_parament;

    Chassis_cycle_info_t    *cycle_info;
    Chassis_Jump_t          *jump_info;
    Chassis_Knee_Strike_t   *knee_strike_info;
    Chassis_Jump_And_Mid_t  *jump_and_mid_info;
    Chassis_Retract_to_Second_Step_Info_t *rts_info;

    Chassis_Rescue_info_t               *rescue_info;           // 自救相关信息
    Chassis_manual_rescue_info_t        *manual_rescue_info;
    Chassis_Power_Limit_t               *Power_Limit_info;
    Chassis_Model_Power_Limit_Info_t    *Model_PL[Leg_Num];     // 模型功率限制
    Chassis_Stuck_Info_t                *stuck_info;
    Chassis_etc_config_t                *etc_config;            // 杂项配置

    void (*Init)(struct Chassis_struct_t *chassis);
    void (*HeartBeat)(struct Chassis_struct_t *chassis);
    void (*Status_React)(struct Chassis_struct_t *chassis);
    void (*Data_Update)(struct Chassis_struct_t *chassis);
    void (*Ctrl)(struct Chassis_struct_t *chassis);
    void (*Work)(struct Chassis_struct_t *chassis);

} Chassis_t;

extern Chassis_t Chassis;

// Chassis_State_t

#endif
