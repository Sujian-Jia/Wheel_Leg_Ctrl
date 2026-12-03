/**
  ******************************************************************************
  * File Name          : Chassis.c
  * Description        : Code for Chassis applications
  * License            : MIT
  ******************************************************************************
  * @attention
  * Copyright (c) 2026 SZU RobotPilots.
  * @version
  * @author
  * Liang 
  ******************************************************************************
  *
  ==============================================================================
                       ##### How To Use #####
  ==============================================================================
  (#) 调用软件层初始化函数 Chassis_Init
  (#) 调用底盘电机心跳函数 Chassis_HeartBeat
  (#) 调用 Chassis_Status_React ，根据车模式来响应底盘状态，依赖Balance文件
  (#) 调用 Chassis_Data_Update ，包含整车状态更新和获取遥控器数据的更新
  (#) 调用 Chassis_Ctrl ，根据底盘状态来进行相应控制

  ==============================================================================
                      ##### How To Input Data #####
  ==============================================================================
  (#)   车体方向定义：从车的前进方向的右边来观测连杆；无论是左腿和右腿，观测方向都不变。
        例如有一个人站在你面前，你走到他的右手边来观测他的手的运动。
  (#)   以下为正方向：
  (#)	基于HGC模型:
        ①https://zhuanlan.zhihu.com/p/563048952
        ②https://zhuanlan.zhihu.com/p/613007726

  (#) Chassis_Posture 里输出的数据方向应该：
        以你的头为本体，来示意方向
        pitch	方向：抬头为正
        roll	方向：头往右边歪为正
        yaw 	方向：头往左扭为正

  (#) Chassis_Data_Update 里需要保证以下数据输入正确：
        phi1 		            单位：rad  ，方向：逆时针,零点：水平向左
        phi4 		            单位：rad  ，方向：逆时针，零点：水平向左
        phi1_d1 		            单位：rad/s  ，方向：逆时针
        phi4_d1 		            单位：rad/s  ，方向：逆时针
        torque_phi1_mea	            单位：N*m ，方向逆时针
        torque_phi4_mea	            单位：N*m ，方向逆时针

  (#) Chassis_State_Var_Update 里需要保证以下数据输入正确：
        vir_phi0                                单位：rad  ，方向：逆时针 ，零点：竖直向下
        pitch                                   单位：rad  ，方向：逆时针 ，零点：水平向右
        vir_phi0_d1                             单位：rad/s  ，方向：逆时针
        pitch_d1                                单位：rad/s  ，方向：逆时针
        L_Wheel.rx_info->speed                  单位：rad/s  ，方向：顺时针
        R_Wheel.rx_info->speed                  单位：rad/s  ，方向：顺时针
        L_Wheel.rx_info->motor_angle_sum        单位：rad  ，方向：顺时针
        R_Wheel.rx_info->motor_angle_sum        单位：rad  ，方向：顺时针
        l0                                      单位：m  ，方向：伸腿增大
        α							 -vir_phi0

        计算出来的变量方向：
        thetal                                  单位：rad ，方向:顺时针，零点：水平向下
        thetal_d1                               单位：rad/s ，方向:顺时针
        stator_bias                             伸腿时相当于轮子后退（逆时针），具体请看Stator_Correction_Cal
        L_Wheel_speed_Transformed               单位：rad 方向：车前进时为正（顺时针）
        R_Wheel_speed_Transformed               单位：rad 方向：车前进时为正（顺时针）
        L_Wheel_anglesum_Transformed            单位：rad 方向：车前进时为正（顺时针）
        R_Wheel_anglesum_Transformed            单位：rad 方向：车前进时为正（顺时针）

    (#) Chassis_Target_Update 这里的方向自己定

    ==============================================================================
                                ##### Quick Start #####
    ==============================================================================
  (#)	更改car_info的参数，使其符合车体建模
  (#)	连上关节电机，检查五连杆解算，l0，vir_phi0，及其导数是否正确
  (#) 连上轮毂电机，检查speed，anglesum是否正确
  (#) 连上板子，检查姿态输入是否正确
  (#) 自救时腿部Tp重力补偿
  (#) 氮气弹簧前馈
  (#) 检查s，sd1状态变量是否正确，检查状态变量误差是否正确，检查LQR能否正常输出Tp,Tw
  (#) 在Balance文件定义的 LEG_TEST_Mode 下检查 l0，phi0控制
  (#)	检查离地检测，检查仅保持thetal时的表现
  (#)	检查前进后退，旋转；需要测试双腿协调sync
  (#)	检查roll轴控制
  (#)	检查是否能防打滑
  (#)	根据腿长拟合k矩阵，实现平衡
  (#) 自救
  (#)	磕膝上台阶
  (#)	功率限制
  (#)	跳跃

    ==============================================================================
                                ##### Complete not yet #####
    ==============================================================================
      (#)

  */


// To do list


#include "Chassis.h"
#include "Hero_Private_Chassis_Config.h"

#include "PID.h"
#include "RP_LOG.h"
#include "Filter.h"

#include "gimbal.h"
#include "Balance.h"
#include "rp_math.h"
#include "arm_math.h"
#include "rc_sensor.h"
#include "rp_config.h"
#include "gimbal_motor.h"
#include "PID_Instance.h"
#include "chassis_motor.h"
#include "Link_Instance.h"
#include "Chassis_Posture.h"
#include "Straight_Instance.h"

#if ROLL_HEIGHT_MPC_ENABLE
#include "Chassis_Roll_Height_MPC.h"
RH_MPC_t Chassis_Roll_Height_MPC;
RH_MPC_Output_t Chassis_Roll_Height_MPC_Debug;
static bool Chassis_Roll_Height_MPC_Enable(const Chassis_t *p_chassis);
static bool Chassis_Roll_Height_MPC_Control(Chassis_t *p_chassis);
#endif

extern float fused_distance, fused_speed;   // 自动跳跃用

// Chassis_t 相关函数
void Chassis_Init(Chassis_t* p_chassis);                                // 底盘初始化函数，主要是函数指针和结构体成员的初始化
static void Chassis_Work(Chassis_t* p_chassis);                         // 底盘工作函数，包含状态响应、数据更新、控制等
static void Chassis_HeartBeat(Chassis_t* p_chassis);                    // 底盘电机心跳函数，保持电机在线

// Chassis_HeartBeat 心跳函数相关
static void Chassis_Motor_Group_Offline_Check(Chassis_t *p_chassis);    // 检查电机组离线          

// ---- Chassis_Work 相关函数实现 begin ---- //             
static void Chassis_Status_React(Chassis_t* p_chassis);                 // 底盘状态响应函数，根据底盘模式来响应底盘状态
static void Chassis_Data_Update(Chassis_t* p_chassis);                  // 底盘数据更新函数，包含整车状态更新和获取遥控器数据的更新
static void Chassis_Ctrl(Chassis_t* p_chassis);                         // 底盘控制函数，根据底盘状态来进行相应控制
// ---- Chassis_Work 相关函数实现 end ---- //

// ---- Chassis_Data_Update 相关函数实现 begin ---- //
static float Chassis_Phi1_Transform(Leg_e p_Leg, Motor_DM_t *p_motor);  
static float Chassis_Phi4_Transform(Leg_e p_Leg, Motor_DM_t *p_motor);  
static void Chassis_Spring_Former_Input_Calc(Chassis_t* p_chassis);     // 氮气弹簧前馈输入计算，输入底盘结构体指针，输出更新底盘结构体里氮气弹簧补偿信息的成员
static void Chassis_State_Var_Update(Chassis_t* p_chassis);             // 状态量更新，对 straight 结构体操作
static void Chassis_Target_Update(Chassis_t* p_chassis);
static void Chassis_K_Profile_Update(Chassis_t *p_chassis);              // 目标值更新

// Chassis_State_Var_Update 相关函数
static void Chassis_Stator_Correction_Cal(Chassis_t* p_chassis);         // 定子补偿计算，在 Chassis_State_Var_Update 里被调用

// Chassis_Target_Update 相关函数
static void Chassis_Rc_Input_Update(Chassis_t* p_chassis);                    // a. 遥控器输入值步进限幅滤波
static void Chassis_Key_Input_Update(Chassis_t* p_chassis);                   // b. 键盘输入
static void Chassis_sd1_Target_Update(Chassis_t* p_chassis);                  
static void Chassis_Yaw_Target_Process_All(Chassis_t* p_chassis);             
static void Chassis_Leg_Length_Target_Process(Chassis_t* p_chassis);          
static void Chassis_Thetal_Target_Update(Chassis_t* p_chassis);               
static void Chassis_Thetab_Target_Update(Chassis_t* p_chassis);               
static void Chassis_Speed_Limit(Chassis_t* p_chassis);                        
static void Chassis_Model_Power_Limit_Update(Chassis_t* p_chassis);            
static void Chassis_Pitch_Target_Update(Chassis_t* p_chassis);                

// Chassis_Model_Power_Limit_Update 相关函数 begin
// static void Chassis_Power_Predict(Chassis_t* p_chassis);
// static void Chassis_Wheel_Torque_Limit_Calc(Chassis_t* p_chassis);
// Chassis_Model_Power_Limit_Update 相关函数 end

static void Chassis_Power_Limit(void);                                        
// ---- Chassis_Data_Update 相关函数实现 end ---- //

// ---- Chassis_Ctrl 相关函数实现 begin ---- //
static void Chassis_Restore_PID(Chassis_t *p_chassis);                      // 恢复 PID 参数
static void Chassis_Clean_Process(Chassis_t *p_chassis);                      // 清除标志位和数据
static void Chassis_Takeoff_Detect(Chassis_t *p_chassis);                     // 离地检测
static void Chassis_Stuck_Detect(Chassis_t *p_chassis);                       // 卡腿检测
static void Chassis_Damping_Sleep(Chassis_t *p_chassis);                      // 阻尼卸力
static void Chassis_Offline_Process(Chassis_t *p_chassis);                    // 离线处理，清除数据恢复标志位等
static void Chassis_Torque_Cal(Chassis_t *p_chassis);                         // 力矩计算
static void Chassis_Set_Torque(Chassis_t *p_chassis);                         // 设置力矩
static void Chassis_Cycle_Target_Process(Chassis_t *p_chassis);               // 设置小陀螺目标转速
static void Chassis_Test_Basic_Control(Chassis_t *p_chassis);                 // 测试基本控制

// 特殊模式处理函数
static void Chassis_Rescue_State_Process(Chassis_t *p_chassis);               // 自救
static void Chassis_Manual_Rescue_Process(Chassis_t *p_chassis);              // 手动自救
static void Chassis_Outpost_Process(Chassis_t *p_chassis);                   // 前哨站模式，坐下但腿长/腿角闭环控制
static void Chassis_Jump_Target_Process(Chassis_t *p_chassis);
static void Chassis_KNEE_STRIKE_Target_Process(Chassis_t *p_chassis);
static void Chassis_JUMP_THEN_KNEE_STRIKE_Target_Process(Chassis_t *p_chassis);
static void Chassis_JUMP_AND_MID_Target_Process(Chassis_t *p_chassis);
static void Chassis_Retract_down_Two_Step_Process(Chassis_t *p_chassis);

static void Chassis_Stop_Damping(Chassis_t *p_chassis);                       // 阻尼卸力，Chassis_Damping_Sleep 中调用

// Chassis_Torque_Cal 相关函数 begin
static void Chassis_Tp_target_Cal(Chassis_t *p_chassis);                      // Tp 计算
static void Chassis_Fbl_target_Cal(Chassis_t *p_chassis);                     // Fbl 计算
static void Chassis_Tw_target_Cal(Chassis_t *p_chassis);                      // Tw 计算

/*-------- Tp 相关力 begin --------*/
static void Chassis_Leg_Sync_Cal(Chassis_t *p_chassis);                       // 双腿协调 Tp
static void Chassis_Cal_Leg_Gravity_Torque(Chassis_t *p_chassis);             // 自救时腿部重力补偿 Tp
/*-------- Tp 相关力 end --------*/

/*-------- Fbl 相关力 begin --------*/
static void Chassis_Roll_Control(Chassis_t *p_chassis);                       // roll 控制力计算，含离地处理
static void Chassis_Leg_Length_Strength_Cal(Chassis_t *p_chassis);            // 腿长控制力计算
static void Chassis_Link_Feedforward_Cal(Chassis_t *p_chassis);               // 前馈计算，重力前馈和侧向力前馈，含离地处理
static void Chassis_Leg_Fbl_Cal(Chassis_t *p_chassis);                        // 含跳跃和离地处理
/*-------- Fbl 相关力 end --------*/

/* -------- Tw 相关力 begin --------*/
static void Chassis_Wheel_Turn_Cal(Chassis_t *p_chassis);                     // 轮子转向力 Tw_turn 计算
/* -------- Tw 相关力 end --------*/
// Chassis_Torque_Cal 相关函数 end

// 腿角控制函数
static void Chassis_Leg_vir_phi0_Cal(Chassis_t *p_chassis);                   // 测试控制腿角，在 Chassis_Test_Basic_Control 调用
static void Chassis_Leg_vir_phi0_d1_Cal(Chassis_t *p_chassis);                // 自救控速，自救时候调用
// ---- Chassis_Ctrl 相关函数实现 end ---- //


// 结构体实例
// wheel 和 sd 的实例在 chassis_motor.c
// Leg_Unit 的实例在 Leg_Unit.c
// Chassis_Posture 的实例在 Chassis_Posture.c
// chassis_pid 的实例在 PID_Instance.c
Chassis_state_t Chassis_State;
Leg_force_t Leg_force[Leg_Num];
Leg_Unit_t Leg_Unit[Leg_Num] = {
      [R_Leg].Link = &Link[R_Leg],
      [L_Leg].Link = &Link[L_Leg],
      [R_Leg].force = &Leg_force[R_Leg],
      [L_Leg].force = &Leg_force[L_Leg],
      [R_Leg].Straight = &Straight_Leg[R_Leg],
      [L_Leg].Straight = &Straight_Leg[L_Leg],

      [R_Leg].K_Leg_Gravity_Torque = HERO_CHASSIS_VALUE_245_38,
      [L_Leg].K_Leg_Gravity_Torque = HERO_CHASSIS_VALUE_246_38,
};
Spring_compensation_info_t spring_c_info = {
    .springForce  = HERO_CHASSIS_VALUE_249_21,
    .d_BigLeg     = HERO_CHASSIS_VALUE_250_21,
    .angle_cauchy = HERO_CHASSIS_VALUE_251_21,
    .m_length     = HERO_CHASSIS_VALUE_252_21,
    .n_length     = HERO_CHASSIS_VALUE_253_21,
    .j_length     = HERO_CHASSIS_VALUE_254_21,
    .k_length     = HERO_CHASSIS_VALUE_255_21,
    .Knee_joint_leg_length = HERO_CHASSIS_VALUE_256_30,
    .k_compensation_knee_joint_leg = 0.0f,
};
Chassis_Rc_Input_t Chassis_Rc_Input;
Chassis_Key_Input_t Chassis_Key_Input;
Chassis_Target_t Chassis_Target ={
        .s = 0.f,
        .sd1 = 0.f,
        .yaw_v_degree = 0.f,
        .yaw_degree = 0.f,
        .roll = 0.f,
        .thetal_r = 0.f,
        .thetal_l = 0.f,
        .leg_length_l = TAR_LEG_LENGTH_INITIAL,
        .leg_length_r = TAR_LEG_LENGTH_INITIAL,
        .leg_length_r_before = TAR_LEG_LENGTH_INITIAL,
        .leg_length_l_before = TAR_LEG_LENGTH_INITIAL,

        .thetab = -0.0f,
        .thetabd1 = 0.f,
        .limit_v = 0.f,
};
Chassis_pid_init_parament_t Chassis_pid_init_parament;
Chassis_cycle_info_t Chassis_cycle_info;
Chassis_Jump_t Chassis_Jump;
Chassis_Knee_Strike_t Chassis_Knee_Strike;
Chassis_Jump_And_Mid_t Chassis_Jump_And_Mid;
Chassis_Retract_to_Second_Step_Info_t Chassis_RTS_Info;
Chassis_Rescue_info_t rescue_info = {
    .rescue_state_mac = Reset,
    .rescue_config = {
        .pitchBackwardFlipThreshold = HERO_CHASSIS_VALUE_287_39, // 后翻pitch判断阈值
        .pitchForwardFlipThreshold = -HERO_CHASSIS_VALUE_288_39, // 前翻pitch判断阈值
        .pitchNormalThreshold = HERO_CHASSIS_VALUE_289_33,       // pitch正常判断阈值，主要用于前翻时从前摆腿切换到后摆腿 以及头归位
        .rollRightRolloverThreshold = HERO_CHASSIS_VALUE_290_39, // 右侧翻roll判断阈值，左腿腾空
        .rollLeftRolloverThreshold = -HERO_CHASSIS_VALUE_291_39, // 左侧翻roll判断阈值，右腿腾空

        .thetalForwardThreshold = -HERO_CHASSIS_VALUE_293_36, // 腿前伸theta角度自救判断阈值
        .thetalBackwardThreshold = HERO_CHASSIS_VALUE_294_36, // 腿后伸theta角度自救判断阈值

        // 腿后摆 收腿theta角度判断阈值，不用堵转判断的原因是这个可以控制收腿位置，比较灵活，其实都有利有弊
        .thetaBackwardRetractLegThreshold = HERO_CHASSIS_VALUE_297_45,

        .phi0PRNormalBackwardSpeed = HERO_CHASSIS_VALUE_299_38,            
        .phi0ForwardFlipSpeed = -HERO_CHASSIS_VALUE_300_34,                
        .phi0BackwardFlipSpeed = HERO_CHASSIS_VALUE_301_34,                
        .retractLegLengthTolerance = HERO_CHASSIS_VALUE_302_38,            // 收腿成功判断容忍度，单位 m（感觉不收腿效果更好
        .RetractLegsTimeoutPeriod = HERO_CHASSIS_VALUE_303_37,            // *** 平躺收腿超时时间 (ms)
        .PRNormalBackwardLegTimeoutPeriod = HERO_CHASSIS_VALUE_304_45,    // *** Pitch正常，腿后摆，头归正超时时间 (ms)
        .CorrectGimbalDirectionTimeoutPeriod = HERO_CHASSIS_VALUE_305_48, // *** 等待云台yaw归正超时时间 (ms)，gimbal内部也有超时
        .RolloverTimeoutPeriod = HERO_CHASSIS_VALUE_306_34,               // roll翻超时时间 (ms)
        .ForwardFlipTimeoutPeriod = HERO_CHASSIS_VALUE_307_37,            // 前翻到pitch正常超时时间 (ms)
        .BackwardFlipTimeoutPeriod = HERO_CHASSIS_VALUE_308_38,           // 后翻到pitch正常超时时间 (ms)
    }};
Chassis_manual_rescue_info_t manual_rescue_info = {
      .config = {
      .phi0d1_speed_abs = HERO_CHASSIS_VALUE_312_27, // °/s
      .F_change_speed = HERO_CHASSIS_VALUE_313_25,   // N/s
      .F_max = HERO_CHASSIS_VALUE_314_16,
      .F_min = -HERO_CHASSIS_VALUE_315_17,
    },
    .var = {0},
};
Chassis_Power_Limit_t Power_Limit;
Chassis_Model_Power_Limit_Info_t Model_PL[Leg_Num] = {
    [R_Leg].config.a = HERO_CHASSIS_VALUE_321_24,
    [R_Leg].config.k_i2 = HERO_CHASSIS_VALUE_322_27,
    [R_Leg].config.k_iw = HERO_CHASSIS_VALUE_323_27,
    [R_Leg].config.k_w2 = HERO_CHASSIS_VALUE_324_27,
    [R_Leg].config.k_torque_to_LSB = HERO_CHASSIS_VALUE_325_38 / _3508_REDUCT_TORQUE_COEFFICIENT / _3508_VALUE_TO_CURRENT_COEFFICIENT,

    [L_Leg].config.a = HERO_CHASSIS_VALUE_327_24,
    [L_Leg].config.k_i2 = HERO_CHASSIS_VALUE_328_27,
    [L_Leg].config.k_iw = HERO_CHASSIS_VALUE_329_27,
    [L_Leg].config.k_w2 = HERO_CHASSIS_VALUE_330_27,
    [L_Leg].config.k_torque_to_LSB = HERO_CHASSIS_VALUE_331_38 / _3508_REDUCT_TORQUE_COEFFICIENT / _3508_VALUE_TO_CURRENT_COEFFICIENT,
};
Chassis_Stuck_Info_t Chassis_Stuck_Info;
Chassis_etc_config_t Chassis_etc_config ={
        .thetal_length_linear_k = -HERO_CHASSIS_VALUE_335_36 * Degree_to_rad,
        .thetal_length_linear_b = HERO_CHASSIS_VALUE_336_35 * Degree_to_rad,
				
        .cycle_thetal_l_target = -0.f,      // 单位：°，小陀螺模式下的thetal_l目标值
        .cycle_thetal_r_target = 0.f,       // 单位：°，小陀螺模式下的thetal_r目标值
        .cycle_length_l_offset = 0.f,
        .cycle_length_r_offset = 0.f,
        .cycle_thetab_target = HERO_CHASSIS_VALUE_342_32,        // 单位：°，小陀螺模式下的thetab目标值
        .max_thetab_err = HERO_CHASSIS_VALUE_343_27 * Degree_to_rad,

        .sd1_acc_limit_short_leg = HERO_CHASSIS_VALUE_345_36,
        .sd1_acc_limit_long_leg  = HERO_CHASSIS_VALUE_346_36,

		.pitch_err_max_low_speed  = HERO_CHASSIS_VALUE_348_31,
		.pitch_err_max_high_speed = HERO_CHASSIS_VALUE_349_31,
		.pitch_err_limit_speed    = HERO_CHASSIS_VALUE_350_31,   // 到达该速度后使用最小err_max，单位m/s，其他线性拟合

		.pitch_speed_limit_start_degree = HERO_CHASSIS_VALUE_352_37,
		.pitch_speed_limit_end_degree   = HERO_CHASSIS_VALUE_353_37,
		.pitch_speed_limit_min_rate     = HERO_CHASSIS_VALUE_354_37,    // 速度限制比例

        .pitch_err_threshold_deg = HERO_CHASSIS_VALUE_356_36,				
        .pitch_err_max_deg       = HERO_CHASSIS_VALUE_357_36,				
        .leg_reduction_ratio     = HERO_CHASSIS_VALUE_358_36,
};
Chassis_t Chassis = {
    .Init = Chassis_Init,
};

/******************以下为函数实现******************/
/**
 * @brief  底盘初始化函数，主要是函数指针和结构体成员的初始化
 * @param  Chassis_t* p_chassis 底盘结构体指针
 * @retval None
*/
void Chassis_Init(Chassis_t* p_chassis)
{
    // --------- 结构体成员初始化 begin --------- //
    p_chassis->state              = &Chassis_State;
    p_chassis->Wheel              = &Wheel_Group;
    p_chassis->Sd                 = &Sd_Group;
    p_chassis->Leg_Unit[R_Leg]    = &Leg_Unit[R_Leg];
    p_chassis->Leg_Unit[L_Leg]    = &Leg_Unit[L_Leg];
    p_chassis->Posture            = &Chassis_Posture;
    p_chassis->spring_c_info      = &spring_c_info;
    p_chassis->rc_input           = &Chassis_Rc_Input;
    p_chassis->key_input          = &Chassis_Key_Input;
    p_chassis->target             = &Chassis_Target;
    p_chassis->chassis_PID        = &chassis_PID;
    p_chassis->pid_init_parament  = &Chassis_pid_init_parament;
    p_chassis->cycle_info         = &Chassis_cycle_info;
    p_chassis->jump_info          = &Chassis_Jump;
    p_chassis->knee_strike_info   = &Chassis_Knee_Strike;
    p_chassis->jump_and_mid_info  = &Chassis_Jump_And_Mid;
    p_chassis->rts_info           = &Chassis_RTS_Info;
    p_chassis->rescue_info        = &rescue_info;
    p_chassis->manual_rescue_info = &manual_rescue_info;
    p_chassis->Power_Limit_info   = &Power_Limit;
    p_chassis->Model_PL[R_Leg]    = &Model_PL[R_Leg];
    p_chassis->Model_PL[L_Leg]    = &Model_PL[L_Leg];
    p_chassis->stuck_info         = &Chassis_Stuck_Info;
    p_chassis->etc_config         = &Chassis_etc_config;
    // ---------- 结构体成员初始化 end --------- //

    // --------- 底盘函数指针初始化 begin --------- //
    p_chassis->Work         = Chassis_Work;
    p_chassis->HeartBeat    = Chassis_HeartBeat;
    p_chassis->Status_React = Chassis_Status_React;
    p_chassis->Data_Update  = Chassis_Data_Update;
    p_chassis->Ctrl         = Chassis_Ctrl;
    // --------- 底盘函数指针初始化 end --------- //


    /*参数初始化*/
    p_chassis->key_input->w_now = 0;
    p_chassis->key_input->s_now = 0;
    p_chassis->key_input->w_last = 0;
    p_chassis->key_input->s_last = 0;
    p_chassis->key_input->keyboard_forward_speed = 0;
    p_chassis->key_input->keyboard_forward_speed_last = 0;
    p_chassis->key_input->keyboard_lateral_speed = 0;
    p_chassis->key_input->keyboard_lateral_speed_last = 0;

    // 小陀螺配置
   Chassis_cycle_info.high_cap_constant_speed = HERO_CHASSIS_VALUE_419_49;  // 匀速小陀螺目标速度 (deg/s)
   Chassis_cycle_info.low_cap_constant_speed = HERO_CHASSIS_VALUE_420_48;

    
    Chassis_Jump.jump_land_flag = false;

    Chassis_Jump.auto_jump_enable = true;              // 是否使用自动跳跃
    Chassis_Jump.auto_jump_distance_start_th = HERO_CHASSIS_VALUE_426_48;    // 起跳距离阈值：距离小于等于该值才允许起跳
    Chassis_Jump.auto_jump_distance_end_th = HERO_CHASSIS_VALUE_427_46;      // 起跳距离阈值：距离大于等于该值才允许起跳
    Chassis_Jump.auto_jump_distance_exit_th = HERO_CHASSIS_VALUE_428_47;     // 退出距离阈值：距离小于该值立即退出自动跳跃
    Chassis_Jump.auto_jump_speed_start_th = HERO_CHASSIS_VALUE_429_45;        // 起跳速度阈值可以根据距离动态设置！！
    
    Chassis_Jump.Minimum_l0_range = HERO_CHASSIS_VALUE_431_37;                // 收腿阶段完成判断容差阈值
    Chassis_Jump.Max_l0_range = HERO_CHASSIS_VALUE_432_33;                    // 伸腿阶段完成判断容差阈值
    Chassis_Jump.Landing_l0_range = HERO_CHASSIS_VALUE_433_37;                 // 落地阶段完成判断容差阈值

    Chassis_Jump.Max_AUTO_EXIT_tick = HERO_CHASSIS_VALUE_435_39;
    Chassis_Jump.Max_COMPRESS_tick = HERO_CHASSIS_VALUE_436_38;
    Chassis_Jump.Max_EXTEND_tick = HERO_CHASSIS_VALUE_437_36;                 // 伸腿时间
    Chassis_Jump.Max_RETRACT_tick = HERO_CHASSIS_VALUE_438_37;                
    Chassis_Jump.Max_PRE_LANDING_tick = HERO_CHASSIS_VALUE_439_41;            // 这个状态应该没用到，越短越好？不去了，放在这吧，影响的原地跳
    Chassis_Jump.Max_LANDING_tick = HERO_CHASSIS_VALUE_440_37;

    // 各阶段目标腿长
    Chassis_Jump.J_COMPRESS_length_target = MIN_LEG_LENGTH;             // 压缩阶段目标：最大腿长
    Chassis_Jump.J_EXTEND_length_target = MAX_LEG_LENGTH;                       // 伸腿阶段目标：最大腿长
    Chassis_Jump.J_RETRACT_length_target = MIN_LEG_LENGTH;                      // 收腿阶段目标：最小腿长
    Chassis_Jump.J_PRE_LANDING_length_target = TAR_LEG_LENGTH_INITIAL + HERO_CHASSIS_VALUE_446_73; 
    Chassis_Jump.J_LANDING_length_target = TAR_LEG_LENGTH_INITIAL;              // 落地目标：初始腿长

    Chassis_Jump.COMPRESS_length_kp = HERO_CHASSIS_VALUE_449_39;
    Chassis_Jump.EXTEND_length_kp = HERO_CHASSIS_VALUE_450_37;
    Chassis_Jump.RETRACT_length_kp = HERO_CHASSIS_VALUE_451_38;
    Chassis_Jump.PRE_LANDING_length_kp = HERO_CHASSIS_VALUE_452_42;
    Chassis_Jump.LANDING_length_kp = HERO_CHASSIS_VALUE_453_38;
    Chassis_Jump.LANDING_length_speed_kp = HERO_CHASSIS_VALUE_454_44;

    // 跳+中腿长
    Chassis_Jump_And_Mid.Minimum_l0_range = HERO_CHASSIS_VALUE_457_45;
    Chassis_Jump_And_Mid.Max_l0_range = HERO_CHASSIS_VALUE_458_41;
    Chassis_Jump_And_Mid.Landing_l0_range = HERO_CHASSIS_VALUE_459_45;
    Chassis_Jump_And_Mid.JAM_COMPRESS_target_length = MIN_LEG_LENGTH;
    Chassis_Jump_And_Mid.JAM_EXTEND_target_length = HERO_CHASSIS_VALUE_461_53;
    Chassis_Jump_And_Mid.Max_EXTEND_tick = HERO_CHASSIS_VALUE_462_44;
    Chassis_Jump_And_Mid.JAM_RETRACT_target_length = MIN_LEG_LENGTH + HERO_CHASSIS_VALUE_463_71;
    Chassis_Jump_And_Mid.Max_RETRACT_tick = HERO_CHASSIS_VALUE_464_45;
    Chassis_Jump_And_Mid.JAM_PRE_LANDING_target_length = MID_LEG_LENGTH - HERO_CHASSIS_VALUE_465_75;
    Chassis_Jump_And_Mid.Max_PRE_LANDING_tick = HERO_CHASSIS_VALUE_466_49;
    Chassis_Jump_And_Mid.JAM_LANDING_target_length = TAR_LEG_LENGTH_INITIAL;
    Chassis_Jump_And_Mid.Max_COMPRESS_tick = HERO_CHASSIS_VALUE_468_46;
    Chassis_Jump_And_Mid.Max_LANDING_tick = HERO_CHASSIS_VALUE_469_45;
    Chassis_Jump_And_Mid.Max_Both_Onground_tick = HERO_CHASSIS_VALUE_470_51; // 两腿同时在地面(不离地)的最长容忍时间
    Chassis_Jump_And_Mid.COMPRESS_length_kp = HERO_CHASSIS_VALUE_471_47;
    Chassis_Jump_And_Mid.EXTEND_length_kp = HERO_CHASSIS_VALUE_472_45;
    Chassis_Jump_And_Mid.RETRACT_length_kp = HERO_CHASSIS_VALUE_473_46;
    Chassis_Jump_And_Mid.PRE_LANDING_length_kp = HERO_CHASSIS_VALUE_474_50;
    Chassis_Jump_And_Mid.LANDING_length_kp = HERO_CHASSIS_VALUE_475_46;
    Chassis_Jump_And_Mid.JUMP_AND_MID_step = JAM_IDLE;
    Chassis_Jump_And_Mid.JUMP_AND_MID_tick = 0;
    Chassis_Jump_And_Mid.Max_JUMP_AND_MID_tick = HERO_CHASSIS_VALUE_478_50;

    // 收腿下二级台阶RTS
    Chassis_RTS_Info.config.front_swing_leg_length = HERO_CHASSIS_VALUE_481_54;
    Chassis_RTS_Info.config.retract_leg_length = HERO_CHASSIS_VALUE_482_50;
    Chassis_RTS_Info.config.landing_leg_length = HERO_CHASSIS_VALUE_483_50;
    Chassis_RTS_Info.config.swing_pitch_threshold = HERO_CHASSIS_VALUE_484_53;   // pitch 检测阈值，单位°
    Chassis_RTS_Info.config.max_rising_time = HERO_CHASSIS_VALUE_485_47;          // ms 可能要调小
    Chassis_RTS_Info.config.max_front_swing_time = HERO_CHASSIS_VALUE_486_52;    // 检测撞台阶时间 ms
    Chassis_RTS_Info.config.max_retract_time = HERO_CHASSIS_VALUE_487_48;        // 收腿时间
    Chassis_RTS_Info.config.max_landing_time = HERO_CHASSIS_VALUE_488_48;         // 收腿时间

    Chassis_RTS_Info.config.RTS_retract_length_kp = HERO_CHASSIS_VALUE_490_53;          // 收腿腿长 kp
    Chassis_RTS_Info.config.RTS_landing_length_kp = HERO_CHASSIS_VALUE_491_53;          // 着陆腿长 kp

    
    
    
    
    
    
    
    
    
    
    
    Chassis_RTS_Info.var.rts_step = RTS_IDLE;
    
    Chassis_RTS_Info.var.rising_tick = 0;
    Chassis_RTS_Info.var.front_swing_tick = 0;
    Chassis_RTS_Info.var.landing_tick = 0;

    // 撞膝上台阶
    Chassis_Knee_Strike.Max_Stand_High_tick = HERO_CHASSIS_VALUE_511_47; // 最长站高时间
    Chassis_Knee_Strike.thetal_threshold = HERO_CHASSIS_VALUE_512_44;     // 收腿摆脚阈值
    Chassis_Knee_Strike.thetal_diff_max = HERO_CHASSIS_VALUE_513_43;       // 两腿thetal差值上限(°)，超过则不触发收腿
    Chassis_Knee_Strike.speed_threshold = HERO_CHASSIS_VALUE_514_43;     // 速度下限，低于此阈值不触发收腿 m/s
    Chassis_Knee_Strike.RETRACT_length_kp = HERO_CHASSIS_VALUE_515_45;
    Chassis_Knee_Strike.Minimum_l0_range = HERO_CHASSIS_VALUE_516_44;
    Chassis_Knee_Strike.Max_l0_range = HERO_CHASSIS_VALUE_517_40;
    Chassis_Knee_Strike.Max_RETRACT_tick = HERO_CHASSIS_VALUE_518_44;

    // 卡腿检测
    Chassis_Stuck_Info.torque_th = HERO_CHASSIS_VALUE_521_36;
    Chassis_Stuck_Info.speed_th = HERO_CHASSIS_VALUE_522_35;
    Chassis_Stuck_Info.theta_th = HERO_CHASSIS_VALUE_523_35;
    Chassis_Stuck_Info.cnt_max = HERO_CHASSIS_VALUE_524_34;
    Chassis_Stuck_Info.length_add_speed = HERO_CHASSIS_VALUE_525_43;

    // 功率限制相关参数
    Power_Limit.a = 0.f;
    Power_Limit.kk = 0.f;
    Power_Limit.Nf = 0.f;
    Power_Limit.power_limit = HERO_CHASSIS_VALUE_531_31;
    Power_Limit.Tp_Big = 0.f;
    Power_Limit.Tw_Enable = HERO_CHASSIS_VALUE_533_29;
    Power_Limit.turn_limit_high_buffer_threshold = HERO_CHASSIS_VALUE_534_52;
    Power_Limit.turn_limit_mid_buffer_threshold = HERO_CHASSIS_VALUE_535_51;
    Power_Limit.turn_limit_low_buffer_threshold = HERO_CHASSIS_VALUE_536_51;
    Power_Limit.k_cap_capacity_scale_limit = HERO_CHASSIS_VALUE_537_46;

    // pid初始参数
    p_chassis->pid_init_parament->l0_length_kp            = p_chassis->chassis_PID->length_cal[R_Leg]->kp;
    p_chassis->pid_init_parament->l0_length_speed_kp      = p_chassis->chassis_PID->length_speed_cal[R_Leg]->kp;
    p_chassis->pid_init_parament->l0_length_outmax        = p_chassis->chassis_PID->length_cal[R_Leg]->out_max;
    p_chassis->pid_init_parament->l0_length_speed_outmax  = p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max;

    /*电机初始化*/
    p_chassis->Wheel->group_init(p_chassis->Wheel);
    p_chassis->Sd->group_init(p_chassis->Sd);

    /*五连杆初始化*/
    p_chassis->Leg_Unit[R_Leg]->Link->init(p_chassis->Leg_Unit[R_Leg]->Link);
    p_chassis->Leg_Unit[L_Leg]->Link->init(p_chassis->Leg_Unit[L_Leg]->Link);
    p_chassis->Leg_Unit[R_Leg]->Straight->init(p_chassis->Leg_Unit[R_Leg]->Straight);
    p_chassis->Leg_Unit[L_Leg]->Straight->init(p_chassis->Leg_Unit[L_Leg]->Straight);

    /*卡尔曼滤波器初始化*/
    xvEstimateKF_Init(&vaEstimateKF);
    XEstimateKF_Init(&XEstimateKF);

    #if ROLL_HEIGHT_MPC_ENABLE
    {
        RH_MPC_Config_t cfg;
        RH_MPC_Default_Config(&cfg);

        cfg.control_period_s = HERO_CHASSIS_VALUE_564_32;
        cfg.sample_time_s = HERO_CHASSIS_VALUE_565_29;
        cfg.call_divider = HERO_CHASSIS_VALUE_566_28;          
        cfg.horizon = HERO_CHASSIS_VALUE_567_23;              
        cfg.solver_iterations = HERO_CHASSIS_VALUE_568_33;

        cfg.supported_mass_kg = m_all;
        cfg.half_track_m = Rl;

        /*
         * 临时估计值，只用于第一次低增益上车。
         * 最终必须替换为 CAD 绕车体 x 轴的转动惯量，或用 roll 自由响应辨识。
         */ 
        cfg.roll_inertia_kgm2 = HERO_CHASSIS_VALUE_577_33;

        cfg.leg_length_min_m = MIN_LEG_LENGTH;
        cfg.leg_length_max_m = MAX_LEG_LENGTH;

        /* 第一次上车建议保守；稳定后再逐步提高。 */
        cfg.common_force_max_N = HERO_CHASSIS_VALUE_583_34;
        cfg.diff_force_max_N = HERO_CHASSIS_VALUE_584_32;
        cfg.per_leg_feedback_force_max_N = HERO_CHASSIS_VALUE_585_44;
        cfg.common_force_slew_N_per_step = HERO_CHASSIS_VALUE_586_44;
        cfg.diff_force_slew_N_per_step = HERO_CHASSIS_VALUE_587_42;
        /*
         * pitch_rate 不是 roll 的天然前馈量。
         * 必须完成串轴辨识后再改成非零值。
         */
        cfg.pitch_rate_to_diff_force_N_per_radps = 0.0f;
        cfg.pitch_rate_ff_limit_N = HERO_CHASSIS_VALUE_593_37;

        (void)RH_MPC_Init(&Chassis_Roll_Height_MPC, &cfg);
    }
    #endif
}

/**
 * @brief  底盘工作函数，包含状态响应、数据更新、控制等
 * @param  Chassis_t* p_chassis 底盘结构体指针
 * @retval None
 */
static void Chassis_Work(Chassis_t* p_chassis)
{
		// 实际任务中没调用！！！
    p_chassis->Status_React(p_chassis);
    p_chassis->Data_Update(p_chassis);      // 数据更新，包括电机数据、五连杆数据、卡尔曼滤波数据等 包括目标值更新
    p_chassis->Ctrl(p_chassis);

//    p_chassis->last_mode = p_chassis->mode;
}
      
/**
 * @brief  底盘电机心跳函数，保持电机在线
 * @param  Chassis_t* p_chassis 底盘结构体指针
 * @retval None
 */
static void Chassis_HeartBeat(Chassis_t* p_chassis)
{
			static bool last_chassis_online_flag;
      p_chassis->Wheel->group_heartbeat(p_chassis->Wheel);
      p_chassis->Sd->group_heartbeat(p_chassis->Sd);

      Chassis_Motor_Group_Offline_Check(p_chassis);

			last_chassis_online_flag = Balance.Flag->Chassis_Online_Flag;
      if (p_chassis->state->sd_state == DEV_ONLINE && p_chassis->state->wheel_state == DEV_ONLINE)
            Balance.Flag->Chassis_Online_Flag = true;
      else
            Balance.Flag->Chassis_Online_Flag = false;
    // 电管 chassis 有输出，但电机离线。日志保存各个电机状态
    if(Judge.org_info->game_robot_status.power_management_chassis_output == 1 && \
				Balance.Flag->Chassis_Online_Flag == false && last_chassis_online_flag != Balance.Flag->Chassis_Online_Flag)
        RP_LOG_WARN("wheel_r_status:%d, wheel_l_status:%d, sd_rf_status:%d, sd_rb_status:%d, sd_lf_status:%d, sd_lb_status:%d",
                    p_chassis->Wheel->motor[R_Leg]->state->status, p_chassis->Wheel->motor[L_Leg]->state->status,
                    p_chassis->Sd->motor[R_F_Sd_M]->state->status, p_chassis->Sd->motor[R_B_Sd_M]->state->status,
                    p_chassis->Sd->motor[L_F_Sd_M]->state->status, p_chassis->Sd->motor[L_B_Sd_M]->state->status);
}

/**
 * @brief  底盘电机组离线检测
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
static void Chassis_Motor_Group_Offline_Check(Chassis_t *p_chassis)
{
    if (p_chassis->Sd->motor[0]->state->status == DEV_OFFLINE ||
        p_chassis->Sd->motor[2]->state->status == DEV_OFFLINE ||
        p_chassis->Sd->motor[3]->state->status == DEV_OFFLINE ||
        p_chassis->Sd->motor[1]->state->status == DEV_OFFLINE)
        p_chassis->state->sd_state = DEV_OFFLINE;
    else
        p_chassis->state->sd_state = DEV_ONLINE;

    if (p_chassis->Wheel->motor[0]->state->status == DEV_OFFLINE ||
        p_chassis->Wheel->motor[1]->state->status == DEV_OFFLINE)
        p_chassis->state->wheel_state = DEV_OFFLINE;
    else
        p_chassis->state->wheel_state = DEV_ONLINE;
}

/**
 * @brief  底盘状态响应函数，根据底盘模式来响应底盘状态
 * @param  Chassis_t* p_chassis 底盘结构体指针
 * @retval None
 */
static void Chassis_Status_React(Chassis_t* p_chassis)
{
    switch (Balance.mode)
    {
    case Sleep_Mode:
        p_chassis->mode = C_Sleep;
        break;

    case Imu_Mode:
        
        if(Balance.vision_flag.Auto_Catch_Outpost_Flag == 1)
            p_chassis->mode = C_Outpost;
        else if (Balance.Flag->KNEE_STRIKE_Flag == 1)
            p_chassis->mode = C_KNEE_STRIKE;
        else if (Balance.Flag->JUMP_AND_MID_Flag == 1)
            p_chassis->mode = C_JUMP_AND_MID;
        else if (Balance.Flag->RTS_Flag == 1)
            p_chassis->mode = C_RTS;
        
        //     p_chassis->mode = C_Jump;
        else if(Balance.Flag->Jump_to_slope == 1 || Balance.Flag->Jump_to_land == 1)
            p_chassis->mode = C_Jump;
        else
            p_chassis->mode = C_Follow;
        break;

    case Mec_Mode:
        p_chassis->mode = C_Boss;
        if (Balance.Flag->KNEE_STRIKE_Flag == 1)
            p_chassis->mode = C_KNEE_STRIKE;
        break;

    case Cycle_Mode:
        p_chassis->mode = C_Cycle;
        break;

    case LEG_TEST_Mode:
        p_chassis->mode = C_Test;
        break;

    case Rescue_Mode:
    case Init_Mode:
        p_chassis->mode = C_Rescue;
        break;

    case Manual_Rescue_Mode:
        p_chassis->mode = C_Manual_Rescue;
        break;

    case SitDown_Mode:
        p_chassis->mode = C_SitDown;
        break;

    default:
        p_chassis->mode = C_Sleep;
        break;
    }

    
    bool GIMBAL_180_current_flag = Balance.Flag->GIMBAL_180_Flag;
    if (GIMBAL_180_current_flag == true)
    {
        switch (p_chassis->mode)
        {
        case C_Cycle:
            p_chassis->mode = C_Cycle;
            break;

        case C_Follow:
        case C_Boss:
            p_chassis->mode = C_Boss;
            break;

        default:
            break;
        }
    }

    /*---- 超功率模拟底盘断电(感觉比赛也可以开，自己睡觉比底盘断电好) ---*/
    #ifdef TEST_POWER_LIMIT
    static uint16_t power_limit_sleep_cnt;
    static uint8_t power_limit_sleep_flag;           // 标志位：锁定sleep状态
    const uint16_t power_limit_sleep_max_cnt = HERO_CHASSIS_VALUE_751_48; // 模拟底盘断电时间

    
    if (Judge.info->chassis_power_buffer <= HERO_POWER_BUFFER_MIN && power_limit_sleep_flag == 0)
    {
        power_limit_sleep_flag = 1;
        power_limit_sleep_cnt = 0;
    }

    // sleep锁定状态下，持续sleep直到计时结束
    if (power_limit_sleep_flag == 1)
    {
        p_chassis->mode = C_Sleep;
        if (power_limit_sleep_cnt < power_limit_sleep_max_cnt)
        {
            power_limit_sleep_cnt++;
        }
        else
        {
            
            power_limit_sleep_flag = 0;
        }
    }
    #endif

    /*-------- 坐下测试 -------*/
    #ifdef TEST_SITDOWN_MODE
    p_chassis->mode = C_SitDown;
    #endif

    /*-------- 离线保护 -------*/
    {
        if (p_chassis->state->sd_state == DEV_OFFLINE ||
            p_chassis->state->wheel_state == DEV_OFFLINE)
            p_chassis->mode = C_Sleep;
    }
}

/**
      * @brief  底盘数据更新函数，包含整车状态更新和获取遥控器数据的更新
      * @param  Chassis_t* p_chassis 底盘结构体指针
      * @retval None
*/
static void Chassis_Data_Update(Chassis_t* p_chassis)
{
      float phi1, phi4, phi1_d1, phi4_d1, torque_phi1_mea, torque_phi4_mea;

      Leg_Unit_t *R_Leg_Unit = p_chassis->Leg_Unit[R_Leg];
      Leg_Unit_t *L_Leg_Unit = p_chassis->Leg_Unit[L_Leg];

      // 更新机体数据
      p_chassis->Posture->data_update(p_chassis->Posture);

      // 更新五连杆测量数据
      phi1 = Chassis_Phi1_Transform(R_Leg, p_chassis->Sd->motor[R_F_Sd_M]);
      phi4 = Chassis_Phi4_Transform(R_Leg, p_chassis->Sd->motor[R_B_Sd_M]);
      phi1_d1 = p_chassis->Sd->motor[R_F_Sd_M]->rx_info->speed;
      phi4_d1 = p_chassis->Sd->motor[R_B_Sd_M]->rx_info->speed;
      torque_phi1_mea = p_chassis->Sd->motor[R_F_Sd_M]->rx_info->torque;
      torque_phi4_mea = p_chassis->Sd->motor[R_B_Sd_M]->rx_info->torque;
      p_chassis->Leg_Unit[R_Leg]->Link->mea_data_update(p_chassis->Leg_Unit[R_Leg]->Link, phi1, phi1_d1, phi4, phi4_d1, torque_phi1_mea, torque_phi4_mea);

      phi1 = Chassis_Phi1_Transform(L_Leg, p_chassis->Sd->motor[L_F_Sd_M]);
      phi4 = Chassis_Phi4_Transform(L_Leg, p_chassis->Sd->motor[L_B_Sd_M]);
      phi1_d1 = -p_chassis->Sd->motor[L_F_Sd_M]->rx_info->speed;
      phi4_d1 = -p_chassis->Sd->motor[L_B_Sd_M]->rx_info->speed;
      torque_phi1_mea = -p_chassis->Sd->motor[L_F_Sd_M]->rx_info->torque;
      torque_phi4_mea = -p_chassis->Sd->motor[L_B_Sd_M]->rx_info->torque;
      p_chassis->Leg_Unit[L_Leg]->Link->mea_data_update(p_chassis->Leg_Unit[L_Leg]->Link, phi1, phi1_d1, phi4, phi4_d1, torque_phi1_mea, torque_phi4_mea);

      // 更新五连杆数据
      p_chassis->Leg_Unit[R_Leg]->Link->link_update(p_chassis->Leg_Unit[R_Leg]->Link);
      p_chassis->Leg_Unit[L_Leg]->Link->link_update(p_chassis->Leg_Unit[L_Leg]->Link);

      // 更新氮气弹簧前馈输入
      Chassis_Spring_Former_Input_Calc(p_chassis);

      // VMC 逆解算
      float spring_T1, spring_T2;
      Link_Spring_Feedback_Cal(R_Leg_Unit->Link, R_Leg_Unit->force->F_spring_feedforward, &spring_T1, &spring_T2);
      R_Leg_Unit->Link->Fb1_Tp_cal(R_Leg_Unit->Link, 
                         p_chassis->Sd->motor[R_F_Sd_M]->rx_info->torque - R_Leg_Unit->force->T_Spring_Compensation_Front + spring_T1, 
                         p_chassis->Sd->motor[R_B_Sd_M]->rx_info->torque + R_Leg_Unit->force->T_Spring_Compensation_Back  + spring_T2);
    Link_Spring_Feedback_Cal(L_Leg_Unit->Link, L_Leg_Unit->force->F_spring_feedforward, &spring_T1, &spring_T2);
      L_Leg_Unit->Link->Fb1_Tp_cal(L_Leg_Unit->Link, 
                         -(p_chassis->Sd->motor[L_F_Sd_M]->rx_info->torque + L_Leg_Unit->force->T_Spring_Compensation_Front)+ spring_T1, 
                         -(p_chassis->Sd->motor[L_B_Sd_M]->rx_info->torque - L_Leg_Unit->force->T_Spring_Compensation_Back  )+ spring_T2);
      
      // 输出到直腿模型
      R_Leg_Unit->Straight->ex_data_update(R_Leg_Unit->Straight, R_Leg_Unit->Link->info->length->l0);
      L_Leg_Unit->Straight->ex_data_update(L_Leg_Unit->Straight, L_Leg_Unit->Link->info->length->l0);

    float remain_bullet = HERO_CHASSIS_VALUE_843_27 - Hero_ReadConsumedPayloadCount();
    if(remain_bullet <= HERO_CHASSIS_VALUE_844_25) remain_bullet =HERO_CHASSIS_VALUE_844_45;
    R_Leg_Unit->Straight->bullet_num_update(R_Leg_Unit->Straight, remain_bullet);
    L_Leg_Unit->Straight->bullet_num_update(L_Leg_Unit->Straight, remain_bullet);



   Chassis_K_Profile_Update(p_chassis);    /* 必须先切换K拟合系数，再根据当前腿长计算最终K。 */

      // K 矩阵更新
      #ifndef NO_K_Fitting
      R_Leg_Unit->Straight->K_fitting(R_Leg_Unit->Straight);
      L_Leg_Unit->Straight->K_fitting(L_Leg_Unit->Straight);
      #endif

      // 状态量更新，对 straight 结构体操作
      Chassis_State_Var_Update(p_chassis);

      // 目标值更新，在 Var_Update 后便于处理离地
      Chassis_Target_Update(p_chassis);

      
      // middle_flag cap_state measure_sd target_sd pitch length_avg
			
			
			
			// length_tar = p_chassis->target->leg_length_r;
			// pitch = p_chassis->Posture->info->pitch_degree;
			// offground = (p_chassis->Leg_Unit[R_Leg]->off_ground && p_chassis->Leg_Unit[L_Leg]->off_ground);
    
    
    //  {
    
       
       
       //             Balance.Flag->Middle_Flag, cap.info.rx.bit_state.ability, measure_sd, target_sd, pitch, length_avg, length_tar, offground);

    
    //                Balance.Flag->Middle_Flag, measure_sd, length_avg, length_tar, \
    //                (int)p_chassis->Leg_Unit[R_Leg]->off_ground, (int)p_chassis->Leg_Unit[L_Leg]->off_ground, (int)offground);

    // RP_LOG_INFO("r_offground: %d, l_offground: %d, r_support: %f, l_support: %f",
    //                 p_chassis->Leg_Unit[R_Leg]->off_ground, p_chassis->Leg_Unit[L_Leg]->off_ground,
    //                 p_chassis->Leg_Unit[R_Leg]->force->F_support, p_chassis->Leg_Unit[L_Leg]->force->F_support);

    //  }

    
    
    //  {
    //     // cap ability cap_voltage
    
    
    //  }

     // 两轮轮速与机体合速度

//     {

//        p_chassis->Sd->motor[R_F_Sd_M]->rx_info->speed, p_chassis->Sd->motor[L_F_Sd_M]->rx_info->speed,

//     }

    
    // bool both_off_ground = p_chassis->Leg_Unit[R_Leg]->off_ground == true && p_chassis->Leg_Unit[L_Leg]->off_ground == true;
    
    // {
    

    //     // // 离地标志位 超电电压 超电电流 剩余buffer 超电当前ability 测量速度
    
    
    
    

    //     // 功率上限 离地标志位 超电电压 超电电流 剩余buffer 超电当前ability
    
    //                 Judge.info->chassis_power_limit ,cap.info.cap_u, cap.info.cap_i, Judge.info->chassis_power_buffer, cap.info.rx.bit_state.ability);
    // }

    
}

/**
 * @brief 底盘控制函数，根据底盘模式来控制底盘
 * @param  Chassis_t* p_chassis 底盘结构体指针
 * @retval None
 */
static void Chassis_Ctrl(Chassis_t* p_chassis)
{
    Chassis_Clean_Process(p_chassis);
    // 屏蔽离地检测计时
    static uint16_t no_takeoff_cnt = 0;
    static bool no_takeoff_flag = false;
    if( (p_chassis->last_mode == C_Sleep && p_chassis->mode != C_Sleep) || \
        (p_chassis->last_mode == C_Rescue&& p_chassis->mode != C_Rescue))
        {
            no_takeoff_cnt = 0;
            no_takeoff_flag = true;
        }
    if(no_takeoff_flag)
        no_takeoff_cnt++;
    if (no_takeoff_cnt > HERO_CHASSIS_VALUE_945_26)
    {
        no_takeoff_cnt = 0;
        no_takeoff_flag = false;
    }
    

    switch (p_chassis->mode)
    {
    case C_Sleep:
        Chassis_Takeoff_Detect(p_chassis);            // 离地检测
        Chassis_Damping_Sleep(p_chassis);             // 阻尼卸力
        /*离线处理*/
        Chassis_Offline_Process(p_chassis);           // 离线处理
        break;

    case C_Rescue:
        Chassis_Rescue_State_Process(p_chassis);
        Chassis_Torque_Cal(p_chassis);
        Chassis_Set_Torque(p_chassis);
        break;

    case C_Manual_Rescue:
        Chassis_Manual_Rescue_Process(p_chassis);
        Chassis_Torque_Cal(p_chassis);
        Chassis_Set_Torque(p_chassis);
        break;

    case C_Follow:
        // if(Balance.Flag->Middle_Flag == false)
        if(no_takeoff_flag == false)
            Chassis_Takeoff_Detect(p_chassis);            // 离地检测
//        Chassis_Stuck_Detect(p_chassis);              // 卡腿检测
        Chassis_Torque_Cal(p_chassis);                // 扭矩计算
        Chassis_Set_Torque(p_chassis);                // 扭矩设置
        break;

    case C_Boss:
        Chassis_Takeoff_Detect(p_chassis);            // 离地检测
//        Chassis_Stuck_Detect(p_chassis);              // 卡腿检测
        Chassis_Torque_Cal(p_chassis);                // 扭矩计算
        Chassis_Set_Torque(p_chassis);                // 扭矩设置
        break;

    case C_Cycle:
        Chassis_Takeoff_Detect(p_chassis);            // 离地检测
//        Chassis_Stuck_Detect(p_chassis);              // 卡腿检测
        Chassis_Cycle_Target_Process(p_chassis);
        Chassis_Torque_Cal(p_chassis);                // 扭矩计算
        Chassis_Set_Torque(p_chassis);                // 扭矩设置
        break;

    case C_Outpost:
        Chassis_Outpost_Process(p_chassis);
        Chassis_Torque_Cal(p_chassis);                // 扭矩计算
        Chassis_Set_Torque(p_chassis);                // 扭矩设置
        break;

    case C_Test:
        Chassis_Takeoff_Detect(p_chassis);            // 离地检测
        Chassis_Test_Basic_Control(p_chassis);        // 测试基本控制
        Chassis_Set_Torque(p_chassis);                // 扭矩设置
        break;

    case C_SitDown:
        p_chassis->Leg_Unit[R_Leg]->force->Sd_F_Torque = 0;
        p_chassis->Leg_Unit[R_Leg]->force->Sd_B_Torque = 0;
        p_chassis->Leg_Unit[L_Leg]->force->Sd_F_Torque = 0;
        p_chassis->Leg_Unit[L_Leg]->force->Sd_B_Torque = 0;
        p_chassis->Leg_Unit[R_Leg]->force->Tw_target = 0;
        p_chassis->Leg_Unit[L_Leg]->force->Tw_target = 0;
        Chassis_Set_Torque(p_chassis);                // 扭矩设置
        break;

    case C_Jump:
        Chassis_Takeoff_Detect(p_chassis);            // 离地检测
        Chassis_Jump_Target_Process(p_chassis);
        Chassis_Torque_Cal(p_chassis);
        Chassis_Set_Torque(p_chassis);
        break;

    case C_KNEE_STRIKE:
        Chassis_Takeoff_Detect(p_chassis);
        Chassis_KNEE_STRIKE_Target_Process(p_chassis);
        Chassis_Torque_Cal(p_chassis);
        Chassis_Set_Torque(p_chassis);
        break;

    case C_JUMP_THEN_KNEE_STRIKE:
        Chassis_Takeoff_Detect(p_chassis);
        Chassis_JUMP_THEN_KNEE_STRIKE_Target_Process(p_chassis);
        Chassis_Torque_Cal(p_chassis);
        Chassis_Set_Torque(p_chassis);
        break;

    case C_JUMP_AND_MID:
        Chassis_Takeoff_Detect(p_chassis);
        Chassis_JUMP_AND_MID_Target_Process(p_chassis);
        Chassis_Torque_Cal(p_chassis);
        Chassis_Set_Torque(p_chassis);
        break;

    case C_RTS:
        // 下台阶模式不加离地检测
        Chassis_Retract_down_Two_Step_Process(p_chassis);
        Chassis_Torque_Cal(p_chassis);
        Chassis_Set_Torque(p_chassis);
        break;

    default:
        p_chassis->Sd->group_sleep(p_chassis->Sd); // 含发送
        p_chassis->Wheel->group_sleep(p_chassis->Wheel);
        Chassis_Offline_Process(p_chassis);
        break;
    }
		
		p_chassis->last_mode = p_chassis->mode;
}






static float Chassis_Phi1_Transform(Leg_e p_Leg, Motor_DM_t *p_motor)
{
      float phi1 = 0.f;

      if (p_Leg == R_Leg)
            phi1 = R_F_TIME * p_motor->rx_info->motor_angle + R_F_HORIZON_ANGLE_ORDER_CORRECT * R_F_HORIZON_ANGLE;
      else if (p_Leg == L_Leg)
            phi1 = L_F_TIME * p_motor->rx_info->motor_angle + L_F_HORIZON_ANGLE_ORDER_CORRECT * L_F_HORIZON_ANGLE;

      while (phi1 > PI)       phi1 -= 2 * PI;
      while (phi1 < -PI)      phi1 += 2 * PI;

      return phi1;
}






static float Chassis_Phi4_Transform(Leg_e p_Leg, Motor_DM_t *p_motor)
{
      float phi4 = 0.f;

      if (p_Leg == R_Leg)
            phi4 = R_B_TIME * p_motor->rx_info->motor_angle + R_B_HORIZON_ANGLE_ORDER_CORRECT * R_B_HORIZON_ANGLE;
      else if (p_Leg == L_Leg)
            phi4 = L_B_TIME * p_motor->rx_info->motor_angle + L_B_HORIZON_ANGLE_ORDER_CORRECT * L_B_HORIZON_ANGLE;

      while (phi4 > PI)       phi4 -= 2 * PI;
      while (phi4 < -PI)      phi4 += 2 * PI;

      return phi4;
}

/**
 * @brief  氮气弹簧前馈输入计算，输入底盘结构体指针，输出更新底盘结构体里氮气弹簧补偿信息的成员
 * @param  Chassis_t* p_chassis 底盘结构体指针
 * @retval None
 */
float spring_fit_trim_r, spring_fit_trim_l;
static void Chassis_Spring_Former_Input_Calc(Chassis_t* p_chassis)
{
      Spring_compensation_info_t *info = p_chassis->spring_c_info;

      // ------------ Right Leg 计算 begin ------------ //
      float angle_sigma_R = PI -
                            p_chassis->Leg_Unit[R_Leg]->Link->info->angle->phi1 +
                            p_chassis->Leg_Unit[R_Leg]->Link->info->angle->phi2;
      float angle_alpha_R = (p_chassis->Leg_Unit[R_Leg]->Link->info->angle->phi1 -
                             p_chassis->Leg_Unit[R_Leg]->Link->info->angle->phi4) / HERO_CHASSIS_VALUE_1119_85;
      float angle_beta_R = PI - angle_alpha_R - angle_sigma_R;
      float angle_theta_R = angle_alpha_R - angle_beta_R;
      
      float leg_length_ratio_R = constrain((MAX_LEG_LENGTH - p_chassis->Leg_Unit[R_Leg]->Link->info->length->l0) /
                                          (MAX_LEG_LENGTH - MIN_LEG_LENGTH),  0.0f, HERO_CHASSIS_VALUE_1124_85);

    // 三次拟合系数 (spring_trim = a*r³ + b*r² + c*r + d):
    
    
    
    
    float a, b, c, d;
    a = HERO_CHASSIS_VALUE_1132_9    ;
    b = HERO_CHASSIS_VALUE_1133_9    ;
    c = -HERO_CHASSIS_VALUE_1134_10   ;
    d = HERO_CHASSIS_VALUE_1135_9        ;

    spring_fit_trim_r = a*leg_length_ratio_R*leg_length_ratio_R*leg_length_ratio_R + \
                        b*leg_length_ratio_R*leg_length_ratio_R + c*leg_length_ratio_R + d;
    p_chassis->Leg_Unit[R_Leg]->force->T_Spring_Compensation_Front =  spring_fit_trim_r +
                                                                        info->springForce * info->Knee_joint_leg_length *
                                                                        (info->m_length / info->n_length) *
                                                                        (info->j_length / info->k_length) *
                                                                        arm_sin_f32(angle_sigma_R) * arm_cos_f32(angle_theta_R);
      p_chassis->Leg_Unit[R_Leg]->force->T_Spring_Compensation_Back =   info->d_BigLeg * info->springForce * \
                                                                        arm_sin_f32(info->angle_cauchy * ANGLE_TO_RAD);
    
    
      // ------------ Right Leg 计算 end ------------ //

      // ------------ Left Leg 计算 begin ------------ //
      float angle_sigma_L = PI -
                            p_chassis->Leg_Unit[L_Leg]->Link->info->angle->phi1 +
                            p_chassis->Leg_Unit[L_Leg]->Link->info->angle->phi2;
      float angle_alpha_L = (p_chassis->Leg_Unit[L_Leg]->Link->info->angle->phi1 -
                             p_chassis->Leg_Unit[L_Leg]->Link->info->angle->phi4) /
                            HERO_CHASSIS_VALUE_1156_29;
      float angle_beta_L = PI - angle_alpha_L - angle_sigma_L;
      float angle_theta_L = angle_alpha_L - angle_beta_L;
      
      float leg_length_ratio_L = constrain((MAX_LEG_LENGTH - p_chassis->Leg_Unit[L_Leg]->Link->info->length->l0) /
                                          (MAX_LEG_LENGTH - MIN_LEG_LENGTH),  0.0f, HERO_CHASSIS_VALUE_1161_85);

    a = HERO_CHASSIS_VALUE_1163_9    ;
    b = HERO_CHASSIS_VALUE_1164_9    ;
    c = -HERO_CHASSIS_VALUE_1165_10   ;
    d = HERO_CHASSIS_VALUE_1166_9    ;                  
    spring_fit_trim_l = a*leg_length_ratio_L*leg_length_ratio_L*leg_length_ratio_L + \
                        b*leg_length_ratio_L*leg_length_ratio_L + c*leg_length_ratio_L + d;
    p_chassis->Leg_Unit[L_Leg]->force->T_Spring_Compensation_Front =  spring_fit_trim_l +
                                                                        info->springForce * info->Knee_joint_leg_length *
                                                                        (info->m_length / info->n_length) *
                                                                        (info->j_length / info->k_length) *
                                                                        arm_sin_f32(angle_sigma_L) * arm_cos_f32(angle_theta_L);
      p_chassis->Leg_Unit[L_Leg]->force->T_Spring_Compensation_Back =   info->d_BigLeg * info->springForce * \
                                                                        arm_sin_f32(info->angle_cauchy * ANGLE_TO_RAD);
      // ------------ Left Leg 计算 end ------------ //


    a = HERO_CHASSIS_VALUE_1179_9;
    b = -HERO_CHASSIS_VALUE_1180_10  ;
    c = -HERO_CHASSIS_VALUE_1181_10   ;
    d = -HERO_CHASSIS_VALUE_1182_10   ;
    p_chassis->Leg_Unit[R_Leg]->force->F_spring_feedforward =   a*leg_length_ratio_R*leg_length_ratio_R*leg_length_ratio_R + \
                                                                b*leg_length_ratio_R*leg_length_ratio_R + c*leg_length_ratio_R + d;

    
    a = HERO_CHASSIS_VALUE_1187_9 ;
    b = HERO_CHASSIS_VALUE_1188_9  ;
    c = -HERO_CHASSIS_VALUE_1189_10   ;
    d = -HERO_CHASSIS_VALUE_1190_10   ;
    p_chassis->Leg_Unit[L_Leg]->force->F_spring_feedforward =   a*leg_length_ratio_L*leg_length_ratio_L*leg_length_ratio_L + \
                                                                b*leg_length_ratio_L*leg_length_ratio_L + c*leg_length_ratio_L + d;
    
    
    
}
    
/**
 * @brief  状态量更新，对 straight 结构体操作
 * @param  Chassis_t* p_chassis 底盘结构体指针
 * @retval None
 */
static void Chassis_State_Var_Update(Chassis_t* p_chassis)
{
      // 结构体输入
      State_info_t *R_Leg_State_Var = p_chassis->Leg_Unit[R_Leg]->Straight->info;
      State_info_t *L_Leg_State_Var = p_chassis->Leg_Unit[L_Leg]->Straight->info;
      Link_t *R_Leg_Link = p_chassis->Leg_Unit[R_Leg]->Link;
      Link_t *L_Leg_Link = p_chassis->Leg_Unit[L_Leg]->Link;
      Chassis_Posture_info_t *Posture = p_chassis->Posture->info;
      Motor_RM_t L_Wheel = *p_chassis->Wheel->motor[L_WHEEL_M];
      Motor_RM_t R_Wheel = *p_chassis->Wheel->motor[R_WHEEL_M];

      // ---------- 直腿模型：杆倾斜角度、机体角度 begin ---------- //
      R_Leg_State_Var->thetal_last = R_Leg_State_Var->thetal;
      R_Leg_State_Var->thetal = R_VIR_PHI0_ORDER_CORRECT * R_Leg_Link->info->angle->vir_phi0 - Posture->pitch;    // 连杆和竖直线的夹角
      R_Leg_State_Var->thetal_degree = R_Leg_State_Var->thetal / Degree_to_rad;
      R_Leg_State_Var->thetald1 = R_VIR_PHI0_ORDER_CORRECT * R_Leg_Link->info->angle->vir_phi0_d1 - Posture->pitch_v;
      R_Leg_State_Var->thetald1_l_now = R_Leg_State_Var->thetald1;
    
    R_Leg_State_Var->thetald2 = (R_Leg_State_Var->thetald1_l_now - R_Leg_State_Var->thetald1_l_last) / TIME_STEP;
      R_Leg_State_Var->thetald1_l_last = R_Leg_State_Var->thetald1_l_now;
      R_Leg_State_Var->thetab = Posture->pitch;
      R_Leg_State_Var->thetabd1 = Posture->pitch_v;

      L_Leg_State_Var->thetal_last = L_Leg_State_Var->thetal;
      L_Leg_State_Var->thetal = L_VIR_PHI0_ORDER_CORRECT * L_Leg_Link->info->angle->vir_phi0 - Posture->pitch;
      L_Leg_State_Var->thetal_degree = L_Leg_State_Var->thetal / Degree_to_rad;
      L_Leg_State_Var->thetald1 = L_VIR_PHI0_ORDER_CORRECT * L_Leg_Link->info->angle->vir_phi0_d1 - Posture->pitch_v;
      L_Leg_State_Var->thetald1_l_now = L_Leg_State_Var->thetald1;
    
    L_Leg_State_Var->thetald2 = (L_Leg_State_Var->thetald1_l_now - L_Leg_State_Var->thetald1_l_last) / TIME_STEP;
      L_Leg_State_Var->thetald1_l_last = L_Leg_State_Var->thetald1_l_now;
      L_Leg_State_Var->thetab = Posture->pitch;
      L_Leg_State_Var->thetabd1 = Posture->pitch_v;
      // ---------- 直腿模型：杆倾斜角度、机体角度 end ---------- //

      // 消除定子端角速度影响
      Chassis_Stator_Correction_Cal(p_chassis);

      // ---------- 直腿模型：路程与速度，卡尔曼更新且考虑定子转动影响 begin ---------- //
      float Wheel_Sb, Imu_Sb, filter_Sb, filter_S, filter_S_d1;

      float L_Wheel_speed_Transformed = L_W_SPEED_ORDER_CORRECT * L_Wheel.rx_info->speed;
      float R_Wheel_speed_Transformed = R_W_SPEED_ORDER_CORRECT * R_Wheel.rx_info->speed;
      float L_Wheel_anglesum_Transformed = L_Wheel.rx_info->motor_angle_sum;
      float R_Wheel_anglesum_Transformed = R_Wheel.rx_info->motor_angle_sum;
    //   // 轮速+腿速。这里的 cos 是 sin 求导后的结果，thetal是连杆和竖直线的夹角
    
    

    
    
    
    

    //   Imu_Sb = Posture->x_world; // 机体加速度
    //   xvEstimateKF_Update(&vaEstimateKF, Imu_Sb, Wheel_Sb);
    

    //   // 轮子位移（考虑定子转动）
    
    //                                       (float)R_Wheel_anglesum_Transformed - R_Leg_Link->info->stator_correction->stator_bias);
    //   // 轮速，减去腿速的影响
    

    // 轮速+腿速。这里的 cos 是 sin 求导后的结果，thetal是连杆和竖直线的夹角
      Wheel_Sb =  (WHEEL_RADIUS * (L_Wheel_speed_Transformed + R_Wheel_speed_Transformed) + \
                  (R_Leg_Link->info->length->l0 * arm_cos_f32(R_Leg_State_Var->thetal) * R_Leg_State_Var->thetald1) + \
                  (L_Leg_Link->info->length->l0 * arm_cos_f32(L_Leg_State_Var->thetal) * L_Leg_State_Var->thetald1)) / HERO_CHASSIS_VALUE_1270_120;
      Imu_Sb = Posture->x_world; // 机体加速度
      xvEstimateKF_Update(&vaEstimateKF, Imu_Sb, Wheel_Sb);
      filter_Sb = vaEstimateKF.FilteredValue[0]; // 轮速+腿速

      // 轮子位移（考虑定子转动）
      float s = 0.5f * WHEEL_RADIUS *     ((float)L_Wheel_anglesum_Transformed - L_Leg_Link->info->stator_correction->stator_bias + \
                                          (float)R_Wheel_anglesum_Transformed - R_Leg_Link->info->stator_correction->stator_bias);
      // 轮速，减去腿速的影响
      float sd1 = filter_Sb - (((L_Leg_Link->info->length->l0 * arm_cos_f32(L_Leg_State_Var->thetal) * L_Leg_State_Var->thetald1) + \
                                (R_Leg_Link->info->length->l0 * arm_cos_f32(R_Leg_State_Var->thetal) * R_Leg_State_Var->thetald1)) / HERO_CHASSIS_VALUE_1280_134);

      XEstimateKF_Update(&XEstimateKF, sd1, s);
      filter_S = XEstimateKF.FilteredValue[0];    // 位移
      filter_S_d1 = XEstimateKF.FilteredValue[1]; // 速度

      R_Leg_State_Var->s = filter_S;
      L_Leg_State_Var->s = filter_S;
      R_Leg_State_Var->sd1 = filter_S_d1;
      L_Leg_State_Var->sd1 = filter_S_d1;
      // ---------- 直腿模型：路程与速度，卡尔曼更新且考虑定子转动影响 end ---------- //
}

/**
 * @brief  目标值更新
 * @param  Chassis_t* p_chassis 底盘结构体指针
 * @retval None
 */
static void Chassis_Target_Update(Chassis_t* p_chassis)
{
      if(Balance.ctrl != KEY_CTRL)
            Chassis_Rc_Input_Update(p_chassis); // 遥控器输入值步进限幅滤波
      else
            Chassis_Key_Input_Update(p_chassis);

      Chassis_sd1_Target_Update(p_chassis);                  
      Chassis_Yaw_Target_Process_All(p_chassis);             
      Chassis_Thetab_Target_Update(p_chassis);               
      Chassis_Leg_Length_Target_Process(p_chassis);          
      Chassis_Thetal_Target_Update(p_chassis);               
      Chassis_Speed_Limit(p_chassis);                        
      
      Chassis_Pitch_Target_Update(p_chassis);                
}

/**
 * @brief 根据当前底盘模式和状态机步骤选择K矩阵
 */
static void Chassis_K_Profile_Update(Chassis_t *p_chassis)
{
    Straight_K_Profile_e profile = STRAIGHT_K_PROFILE_NORMAL;

    // ------------ JUMP 落地条件判断 begin ------------ //
    static bool last_jump_land;
    static uint16_t jump_land_count = 0;

    bool now_jump_land = p_chassis->mode == C_Jump && p_chassis->jump_info->jump_step == J_LANDING;
    if(now_jump_land != last_jump_land)
    {
        jump_land_count = 0;
        p_chassis->jump_info->jump_land_flag = true;
    }
    
    if(p_chassis->jump_info->jump_land_flag)
    {
        jump_land_count++;
        if(jump_land_count >= HERO_CHASSIS_VALUE_1336_31)      
        {
            jump_land_count = 0;
            p_chassis->jump_info->jump_land_flag = false;
        }
    }
    else
        jump_land_count = 0;
    last_jump_land = now_jump_land;
    // ------------ JUMP 落地条件判断 end ------------ //

    if(p_chassis->jump_info->jump_land_flag)        
        profile = STRAIGHT_K_PROFILE_JUMP_LAND;
    else if(p_chassis->mode == C_Jump && p_chassis->jump_info->jump_step == J_AUTO_CHECK)
        profile = STRAIGHT_K_PROFILE_JUMP_CHECK;
    else
        profile = STRAIGHT_K_PROFILE_NORMAL;

    Straight_Leg_Set_K_Profile(profile);
}


/**
 * @brief  定子补偿计算，在Chassis_Target_Update里被调用
 * @param  Chassis_t* p_chassis 底盘结构体指针
 * @retval None
 */
static void Chassis_Stator_Correction_Cal(Chassis_t* p_chassis)
{
      float thetal, phi0, phi3;
      Link_t *Link_Var;

      // ----------- Right Leg 计算 begin ----------- //
      thetal = p_chassis->Leg_Unit[R_Leg]->Straight->info->thetal;
      phi0 = p_chassis->Leg_Unit[R_Leg]->Link->info->angle->phi0;
      phi3 = p_chassis->Leg_Unit[R_Leg]->Link->info->angle->phi3;
      Link_Var = p_chassis->Leg_Unit[R_Leg]->Link;

      Link_Var->info->stator_correction->stator_angle_now = phi3 - phi0 - thetal;
      if (Link_Var->info->stator_correction->stator_angle_last == 0)    
            Link_Var->info->stator_correction->stator_angular_speed = 0;
      else
            Link_Var->info->stator_correction->stator_angular_speed =
            (Link_Var->info->stator_correction->stator_angle_now - Link_Var->info->stator_correction->stator_angle_last) / TIME_STEP;

      Link_Var->info->stator_correction->stator_angle_last = Link_Var->info->stator_correction->stator_angle_now;
      Link_Var->info->stator_correction->stator_bias =      R_STATOR_ORDER_CORRECT * Link_Var->info->stator_correction->stator_angular_speed * TIME_STEP + \
                                                            Link_Var->info->stator_correction->stator_bias;
      // ----------- Right Leg 计算 end ----------- //

      // ----------- Left Leg 计算 begin ----------- //
      thetal = p_chassis->Leg_Unit[L_Leg]->Straight->info->thetal;
      phi0 = p_chassis->Leg_Unit[L_Leg]->Link->info->angle->phi0;
      phi3 = p_chassis->Leg_Unit[L_Leg]->Link->info->angle->phi3;
      Link_Var = p_chassis->Leg_Unit[L_Leg]->Link;

      Link_Var->info->stator_correction->stator_angle_now = phi3 - phi0 - thetal;
      if (Link_Var->info->stator_correction->stator_angle_last == 0)
            Link_Var->info->stator_correction->stator_angular_speed = 0;
      else
            Link_Var->info->stator_correction->stator_angular_speed =
            (Link_Var->info->stator_correction->stator_angle_now - Link_Var->info->stator_correction->stator_angle_last) / TIME_STEP;

      Link_Var->info->stator_correction->stator_angle_last = Link_Var->info->stator_correction->stator_angle_now;
      Link_Var->info->stator_correction->stator_bias =      L_STATOR_ORDER_CORRECT * Link_Var->info->stator_correction->stator_angular_speed * TIME_STEP + \
                                                            Link_Var->info->stator_correction->stator_bias;
      // ----------- Left Leg 计算 end ----------- //
}







static void Chassis_Rc_Input_Update(Chassis_t* p_chassis)
{
      Chassis_Rc_Input_t *rc_input = p_chassis->rc_input;
      
      rc_input->ch0_now = rc_sensor.info->ch0;
      rc_input->ch0_now = step_limit_filter(rc_input->ch0_now, rc_input->ch0_last, HERO_RC_FORWARD_STEP);
      rc_input->ch0_last = rc_input->ch0_now;
      
      rc_input->ch1_now = rc_sensor.info->ch1;
      
      
      rc_input->ch2_now = rc_sensor.info->ch2;
      
      
      rc_input->ch3_now = rc_sensor.info->ch3;
      rc_input->ch3_now = step_limit_filter(rc_input->ch3_now, rc_input->ch3_last, HERO_RC_YAW_STEP);
      rc_input->ch3_last = rc_input->ch3_now;
}








static void Chassis_Key_Input_Update(Chassis_t *p_chassis)
{
      Chassis_Key_Input_t *key_input = p_chassis->key_input;
      // 前后向速度：W-S差值，步进限幅防止启动突变
      key_input->keyboard_forward_speed = rc_sensor.info->W.cnt - rc_sensor.info->S.cnt;
      key_input->keyboard_forward_speed = step_limit_filter(key_input->keyboard_forward_speed, key_input->keyboard_forward_speed_last, HERO_KEYBOARD_FORWARD_STEP);
      key_input->keyboard_forward_speed_last = key_input->keyboard_forward_speed;
      
      
      key_input->keyboard_lateral_speed = (rc_sensor.info->A.cnt - rc_sensor.info->D.cnt);
}





static void Chassis_sd1_Target_Update(Chassis_t *p_chassis)
{
    #define MAX_CYCLE_MOVE_SPEED HERO_CHASSIS_VALUE_1455_34         // 小陀螺模式下的最大斜向平移速度（m/s）
    static bool r_offground_prev = false;     // 上一次右腿离地状态
    static bool l_offground_prev = false;     // 上一次左腿离地状态

    if (p_chassis->mode == C_Cycle)
    {
        /*
        * yaw_motor_speed单位为rad/s：
        * 补偿角度 = yaw_motor_speed * CYCLE_MOVE_PREDICT_TIME
        */
        #define CYCLE_MOVE_PREDICT_TIME       HERO_CHASSIS_VALUE_1465_47                // 预测时间
        #define CYCLE_MOVE_COMP_MAX_RAD       (HERO_CHASSIS_VALUE_1466_48 * PI / HERO_CHASSIS_VALUE_1466_61) 
        #define CYCLE_YAW_SPEED_FILTER_ALPHA  HERO_CHASSIS_VALUE_1467_47                 // 角速度低通滤波系数

        float target_forward = 0.0f; // 云台坐标系前后速度，前进为正
        float target_lateral = 0.0f; // 云台坐标系左右速度，向右为正

        float angle_err;
        float angle_comp;
        float move_angle;

        float yaw_motor_speed = gimbal.base_info.yaw_motor_speed;
        static float yaw_motor_speed_filter = 0.0f;

        // 第一次进入小陀螺模式时直接初始化，避免历史滤波值造成突变
        if (p_chassis->last_mode != C_Cycle)
                yaw_motor_speed_filter = yaw_motor_speed;
        else
                yaw_motor_speed_filter += CYCLE_YAW_SPEED_FILTER_ALPHA * (yaw_motor_speed - yaw_motor_speed_filter);

        angle_err = gimbal.base_info.yaw_motor_angle;

        // 半圈处理
        // if (fabs(angle_err) >= PI)
        // {
        
        // }
        while (angle_err > PI)  angle_err -= HERO_CHASSIS_VALUE_1492_46 * PI;
        while (angle_err < -PI) angle_err += HERO_CHASSIS_VALUE_1493_46 * PI;

        angle_comp = yaw_motor_speed_filter * CYCLE_MOVE_PREDICT_TIME;
        angle_comp = constrain(angle_comp, -CYCLE_MOVE_COMP_MAX_RAD, CYCLE_MOVE_COMP_MAX_RAD);
        move_angle = angle_err - angle_comp;
//        move_angle = angle_err;

        while (move_angle > PI)     move_angle -= HERO_CHASSIS_VALUE_1500_51 * PI;
        while (move_angle < -PI)    move_angle += HERO_CHASSIS_VALUE_1501_51 * PI;


        if (Balance.ctrl == RC_CTRL)
        {
                
                target_forward = ((float)p_chassis->rc_input->ch3_now / HERO_CHASSIS_VALUE_1507_73) * MAX_CYCLE_MOVE_SPEED;
                target_lateral = ((float)p_chassis->rc_input->ch2_now / HERO_CHASSIS_VALUE_1508_73) * MAX_CYCLE_MOVE_SPEED;
        }
        else if (Balance.ctrl == KEY_CTRL)
        {
                // W/S：前后
                target_forward = ((float)p_chassis->key_input->keyboard_forward_speed / KEY_W_CNT_MAX) * MAX_CYCLE_MOVE_SPEED;
                target_lateral = -((float)p_chassis->key_input->keyboard_lateral_speed / KEY_A_CNT_MAX) * MAX_CYCLE_MOVE_SPEED;
        }

        p_chassis->target->sd1 = target_forward * arm_sin_f32(move_angle) + target_lateral * arm_cos_f32(move_angle);
    }
      /* -------------------- 普通模式下的直行速度 -------------------- */
      else
      {
            // 普通模式：直接根据操作手的前后输入和云台朝向计算直行速度目标
            
            if (Balance.ctrl != KEY_CTRL) // 遥控器控制
                  // 通道归一化后映射到最大直行速度，带方向修正系数
                  p_chassis->target->sd1 = RC_INPUT_SD1_ORDER_CORRECT * ((float)p_chassis->rc_input->ch3_now / HERO_CHASSIS_VALUE_1526_112) * MAX_SPEED_WITH_SHORT_LEG;
            else
            // 键盘控制
                  p_chassis->target->sd1 = RC_INPUT_SD1_ORDER_CORRECT * ((float)p_chassis->key_input->keyboard_forward_speed / KEY_W_CNT_MAX) * MAX_SPEED_WITH_SHORT_LEG;

            /* -------------------- 换头处理 -------------------- */
            // 例如：云台朝后，此时操作手"前进"实际上应该是车身后退
            if (fabsf(gimbal.base_info.yaw_motor_angle) >= PI / 2)
                  p_chassis->target->sd1 *= -1;
      }
      /* -------------------- 直行下的目标速度限制 begin -------------------- */

      /* -------------------- 功率限制 -------------------- */
      #ifdef POWER_LIMIT_SWITCH
        if (Balance.Flag->Middle_Flag == true || \
            (p_chassis->mode == C_Jump && p_chassis->jump_info->jump_step == J_AUTO_CHECK))    // 飞坡时不进行功率限制
        {
            p_chassis->target->sd1 *= HERO_CHASSIS_VALUE_1543_39;
        }
        else
        {
            Chassis_Power_Limit();
            p_chassis->target->sd1 *= (p_chassis->target->limit_v / MAX_SPEED_WITH_SHORT_LEG);
        }
            
      #endif

      
      static uint16_t mid_offground_low_speed_tick;
    
      if (  Balance.Flag->Middle_Flag == true &&
            p_chassis->Leg_Unit[R_Leg]->off_ground == true &&
            p_chassis->Leg_Unit[L_Leg]->off_ground == true)
      {
            p_chassis->target->sd1 = 0;
            p_chassis->Power_Limit_info->mid_offground_low_speed_flag = true;
      }

      if (  p_chassis->Power_Limit_info->mid_offground_low_speed_flag == true)
      {
            mid_offground_low_speed_tick++;
            if (mid_offground_low_speed_tick >= HERO_CHASSIS_VALUE_1567_49)    
            {
                  p_chassis->Power_Limit_info->mid_offground_low_speed_flag = false;
                  mid_offground_low_speed_tick = 0;
            }
            p_chassis->target->sd1 = constrain(p_chassis->target->sd1, 0.f, HERO_CHASSIS_VALUE_1572_77);
            
            
      }
      

      
      if (  p_chassis->mode == C_Jump)
      {
            if( p_chassis->jump_info->jump_step == J_RETRACT || \
                p_chassis->jump_info->jump_step == J_PRE_LANDING || \
                p_chassis->jump_info->jump_step == J_LANDING)
                p_chassis->target->sd1 = 0.f;
            else if(p_chassis->jump_info->jump_step == J_AUTO_EXIT)
                p_chassis->target->sd1 = 0.f;
      }
      
      /* -------------------- 直行下的目标速度限制 end -------------------- */

    /* ------------------------------ 重置位移 begin ------------------------------ */
    static uint32_t sd1_zero_start_tick = 0;
    static bool sd1_zero_s_reset_done = false;
    static float last_sd1 = 0.0f;

    
    if (p_chassis->target->sd1 == 0.0f && last_sd1 != 0.0f)
    {
        sd1_zero_start_tick = HAL_GetTick();
        sd1_zero_s_reset_done = false;
    }

    if (p_chassis->target->sd1 == 0.0f && sd1_zero_s_reset_done == false &&
        (HAL_GetTick() - sd1_zero_start_tick) > HERO_CHASSIS_VALUE_1604_49)
    {
        p_chassis->target->s = p_chassis->Leg_Unit[R_Leg]->Straight->info->s;
        sd1_zero_s_reset_done = true;
    }
    last_sd1 = p_chassis->target->sd1;

    
    // 条件C：任意一条腿从离地变为触地（下降沿）时，即飞坡落地、上台阶结束等
    // 条件D：小陀螺模式（C_Cycle）
    if ((float)fabsf(p_chassis->rc_input->ch3_now / HERO_CHASSIS_VALUE_1614_53) >= HERO_CHASSIS_VALUE_1614_63 ||
        (float)fabsf(p_chassis->key_input->keyboard_forward_speed / HERO_CHASSIS_VALUE_1615_69) >= HERO_CHASSIS_VALUE_1615_79 ||
        (r_offground_prev == true && p_chassis->Leg_Unit[R_Leg]->off_ground == false) ||
        (l_offground_prev == true && p_chassis->Leg_Unit[L_Leg]->off_ground == false) ||
        p_chassis->mode == C_Cycle)
    {
        p_chassis->target->s = p_chassis->Leg_Unit[L_Leg]->Straight->info->s;  // 重置为测量位移
    }
    // 更新离地状态，用于下一次下降沿检测
    r_offground_prev = p_chassis->Leg_Unit[R_Leg]->off_ground;
    l_offground_prev = p_chassis->Leg_Unit[L_Leg]->off_ground;
    /* ------------------------------ 重置位移 end ------------------------------ */
}

/**
 * @brief  底盘转向目标值控制，角速度积分成角度
 * @param  Chassis_t* p_chassis
 */
static void Chassis_Yaw_Target_Process_All(Chassis_t *p_chassis)
{
    static bool gimbal_180_holding = false;
    static float gimbal_180_hold_imu_yaw = 0.0f;

    if (Balance.Flag->GIMBAL_180_Flag == true)
    {
        if (gimbal_180_holding == false)
        {
            // flag 上升沿：只记录一次当前底盘实际朝向
            gimbal_180_hold_imu_yaw = p_chassis->Posture->info->yaw_degree;
            gimbal_180_holding = true;
        }

        if (p_chassis->mode == C_Follow || p_chassis->mode == C_Boss)
            p_chassis->mode = C_Boss;

        p_chassis->target->yaw_v_degree = 0.0f;     // 禁止遥控器或键盘改变 yaw 目标
        p_chassis->target->yaw_degree = gimbal_180_hold_imu_yaw; // 始终锁定按下 R 时的底盘实际朝向
        return;
    }
    gimbal_180_holding = false;     // flag 下降沿，允许下一次换头重新记录底盘朝向

    // 更新 yaw_degree
    switch (p_chassis->mode)
    {
    case C_Sleep:
        p_chassis->target->yaw_v_degree = 0;
        break;

    case C_Follow:
    case C_Jump:
    case C_KNEE_STRIKE:
    case C_JUMP_THEN_KNEE_STRIKE:
    case C_JUMP_AND_MID:
    case C_RTS:
        // 带超时保护的对准状态机
        static uint16_t Chassis_Alignment_tick;
        static bool last_chassis_alignment_flag = false;

        // Chassis_Alignment_Flag 底盘对位状态机
        // 上升沿检测： Chassis_Alignment_Flag 从 false 变为 true 时，重置 tick
        if (Balance.Flag->Chassis_Alignment_Flag == true && last_chassis_alignment_flag == false)
            Chassis_Alignment_tick = 0;
        last_chassis_alignment_flag = Balance.Flag->Chassis_Alignment_Flag;

        if (Balance.Flag->Chassis_Alignment_Flag == true)
        {
            Chassis_Alignment_tick++;
            p_chassis->target->yaw_degree = 0;
            if (my_abs(p_chassis->Posture->info->yaw_degree - p_chassis->target->yaw_degree) <= HERO_CHASSIS_VALUE_1682_97 ||
                Chassis_Alignment_tick >= HERO_CHASSIS_VALUE_1683_43)
            {
                Balance.Flag->Chassis_Alignment_Flag = false;
            }
        }
        else
        {
            if (my_abs(gimbal.base_info.yaw_motor_angle) >= PI / HERO_CHASSIS_VALUE_1690_66)
                p_chassis->target->yaw_degree = sgn(gimbal.base_info.yaw_motor_angle) * HERO_CHASSIS_VALUE_1691_89;
            else
                p_chassis->target->yaw_degree = 0;
        }
        break;

    case C_Boss:
        // 首次进来保证顺滑，主要转头时候用
        if (p_chassis->last_mode != C_Boss)
            p_chassis->target->yaw_degree = p_chassis->Posture->info->yaw_degree;

        if (Balance.ctrl != KEY_CTRL)
            p_chassis->target->yaw_v_degree = -((float)p_chassis->rc_input->ch0_now / HERO_CHASSIS_VALUE_1703_87) * MAX_SPIN_SPEED;
        else
            p_chassis->target->yaw_v_degree = -((float)p_chassis->key_input->keyboard_lateral_speed / HERO_CHASSIS_VALUE_1705_103) * MAX_SPIN_SPEED;
        break;

    case C_Test:
        p_chassis->target->yaw_v_degree = -((float)p_chassis->rc_input->ch0_now / HERO_CHASSIS_VALUE_1709_83) * MAX_SPIN_SPEED;
        break;

    default:
        break;
    }

		/* ===== 新增：根据当前腿长限制最大旋转速度 ===== */
		#define MAX_YAW_RATE_SHORT_LEG  HERO_CHASSIS_VALUE_1717_35   // 最短腿时允许的最大旋转速度（°/s）
		#define MAX_YAW_RATE_HIGH_LEG   HERO_CHASSIS_VALUE_1718_35   // 最长腿时允许的最大旋转速度（°/s）
		
    
    float l0_avg = 0.5f * (p_chassis->Leg_Unit[R_Leg]->Link->info->length->l0 + p_chassis->Leg_Unit[L_Leg]->Link->info->length->l0);
    
    float leg_ratio = (l0_avg - MIN_LEG_LENGTH) / (MAX_LEG_LENGTH - MIN_LEG_LENGTH);
    leg_ratio = constrain(leg_ratio, 0.0f, HERO_CHASSIS_VALUE_1724_44);
    
    float max_yaw_rate = MAX_YAW_RATE_SHORT_LEG + (MAX_YAW_RATE_HIGH_LEG - MAX_YAW_RATE_SHORT_LEG) * leg_ratio;
    
    p_chassis->target->yaw_v_degree = constrain( p_chassis->target->yaw_v_degree, -max_yaw_rate, max_yaw_rate );
    /* ===== 腿长限幅结束 ===== */

    // 死区处理，避免摇杆中位漂移导致底盘缓慢旋转
    if (fabsf(p_chassis->target->yaw_v_degree) >= MAX_SPIN_SPEED / HERO_CHASSIS_VALUE_1732_68 / HERO_CHASSIS_VALUE_1732_76)
    {
        p_chassis->target->yaw_degree += p_chassis->target->yaw_v_degree * TIME_STEP;
        p_chassis->target->yaw_degree = half_cycle(p_chassis->target->yaw_degree, HERO_CHASSIS_VALUE_1735_83);
    }
}

/**
 * @brief  主要限幅、恢复腿长用，腿长目标值在特殊命令/模式内部处理
 * @param  Chassis_t* p_chassis
 * @retval None
 */
bool last_r_offground = false;
bool last_l_offground = false;
// 右腿状态
bool r_off_ground_increment_active = false;
bool r_off_ground_decrement_active = false;
// 左腿状态
bool l_off_ground_increment_active = false;
bool l_off_ground_decrement_active = false;
float pitch_reduction_factor = HERO_CHASSIS_VALUE_1752_32;
static void Chassis_Leg_Length_Target_Process(Chassis_t *p_chassis)
{
    #define MID_LEG_LOWING_SPEED HERO_CHASSIS_VALUE_1755_34            // 中腿长模式下降沿时的腿长递减速度，单位m/s
    #define KNEE_STRIKE_EXIT_DECREMENT_SPEED HERO_CHASSIS_VALUE_1756_46 // 磕膝退出时的腿长递减速度，单位m/s
    #define MID_LEG_RISING_SPEED HERO_CHASSIS_VALUE_1757_34            // 中腿长模式上升沿时的腿长递增速度，单位m/s

    /* 高腿长打基地参数 */
    #define BASE_HIGH_RISING_SPEED HERO_BASE_HIGH_RISING_SPEED
    #define BASE_HIGH_LOWING_SPEED HERO_BASE_HIGH_LOWING_SPEED
    #define BASE_HIGH_TIMEOUT_MS HERO_BASE_HIGH_TIMEOUT_MS

    static bool knee_strike_exit_decrement_active = false;
    static bool cycle_exit_return_active = false;

    // -------------- pitch 限制 begin -------------- //
    /* pitch 限制只作用于最终输出，不能累乘到原始腿长目标上 */
    static float pitch_unlimited_leg_length_l = TAR_LEG_LENGTH_INITIAL;
    static float pitch_unlimited_leg_length_r = TAR_LEG_LENGTH_INITIAL;
    static bool pitch_limit_applied_last_cycle = false;

    /* 下一拍先恢复未经过 pitch 缩放的原始目标 */
    if (pitch_limit_applied_last_cycle == true)
    {
        p_chassis->target->leg_length_l = pitch_unlimited_leg_length_l;
        p_chassis->target->leg_length_r = pitch_unlimited_leg_length_r;

        pitch_limit_applied_last_cycle = false;
    }
    // -------------- pitch 限制 end -------------- //

    /* -------------- 高腿长打基地 begin -------------- */
    static uint32_t base_high_enter_tick = HERO_CHASSIS_VALUE_1784_44;
    static bool base_high_increment_active = false;
    static bool base_high_decrement_active = false;
    static bool last_base_high_flag = false;

    // 独立保存高腿长目标。不直接依赖p_chassis->target，防止被pitch等逻辑修改。
    static float base_high_target_length = TAR_LEG_LENGTH_INITIAL;

    








    #define CYCLE_LEG_RISING_SPEED HERO_CYCLE_LEG_RISING_SPEED
    #define CYCLE_LEG_LOWING_SPEED HERO_CYCLE_LEG_LOWING_SPEED
    #define CYCLE_EXIT_RETURN_SPEED HERO_CYCLE_EXIT_RETURN_SPEED

    static bool cycle_leg_rising = true;
    /* 用于检测整个小陀螺模式的上一次状态 */
    static bool last_is_cycle = false;
    /* 用于检测高低腿长标志位的上一次状态 */
    static bool last_vary_leg_cycle = false;

    /* 中腿长状态变量提前放到这里，供高低腿长切换时清理 */
    static uint32_t middle_flag_enter_tick = 0;
    static bool length_increment_active = false;
    static bool length_decrement_active = false;
    static bool last_both_off_ground = false;
    static bool last_middle_flag = false;

    bool now_is_cycle = (p_chassis->mode == C_Cycle);
    bool now_vary_leg_cycle = now_is_cycle && Balance.Flag->vary_leg_cycle_Flag;
    bool cycle_falling_edge = last_is_cycle == true && now_is_cycle == false;
    bool vary_rising_edge = last_vary_leg_cycle == false && now_vary_leg_cycle == true;
    bool vary_falling_edge = last_vary_leg_cycle == true && now_vary_leg_cycle == false;

    




    if (cycle_falling_edge == true || vary_falling_edge == true)
    {
        cycle_exit_return_active = true;
        cycle_leg_rising = false;
    }

    /*
     * 开启高低腿长时，清除F键中腿长的残余状态，
     * 防止关闭高低腿长后旧状态重新接管腿长。
     */
    if (vary_rising_edge == true)
    {
        Balance.Flag->Middle_Flag = false;

        length_increment_active = false;
        length_decrement_active = false;
        middle_flag_enter_tick = 0;
        last_middle_flag = false;

        /*
         * 如果此前正在执行其他腿长恢复，
         * 开启高低腿长后由高低腿长逻辑直接接管。
         */
        cycle_exit_return_active = false;
        cycle_leg_rising = true;
    }

    last_is_cycle = now_is_cycle;
    last_vary_leg_cycle = now_vary_leg_cycle;

    /*
     * 其他特殊模式切回正常模式时仍允许直接恢复，
     * 但从C_Cycle退出时必须交给cycle_exit_return_active渐变处理。
     */
    if (((p_chassis->mode == C_Sleep ||
          p_chassis->mode == C_Follow ||
          p_chassis->mode == C_Boss) &&
         p_chassis->last_mode != C_Sleep &&
         p_chassis->last_mode != C_Follow &&
         p_chassis->last_mode != C_Boss &&
         p_chassis->last_mode != C_Cycle) &&
        knee_strike_exit_decrement_active == false &&
        cycle_exit_return_active == false)
    {
        p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
        p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;
    }

    bool current_both_off_ground = p_chassis->Leg_Unit[L_Leg]->off_ground == true && p_chassis->Leg_Unit[R_Leg]->off_ground == true;

    /* ================================================================
    * 高腿长打基地处理
    * ================================================================ */
    bool current_base_high_flag = Balance.Flag->base_high_Flag;
    bool base_high_override_active = false;
    if (p_chassis->mode == C_Sleep)
    {
        Balance.Flag->base_high_Flag = false;

        current_base_high_flag = false;
        last_base_high_flag = false;
        base_high_increment_active = false;
        base_high_decrement_active = false;
        base_high_enter_tick = HERO_CHASSIS_VALUE_1892_32;
        base_high_target_length = TAR_LEG_LENGTH_INITIAL;
    }
    else
    {
        if (current_base_high_flag == true && last_base_high_flag == false)
        {
            base_high_enter_tick = HAL_GetTick();

            base_high_increment_active = true;
            base_high_decrement_active = false;

            base_high_target_length = 0.5f * (p_chassis->target->leg_length_l + p_chassis->target->leg_length_r);
            base_high_target_length = constrain(base_high_target_length, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
        }

        
        if (current_base_high_flag == true && (uint32_t)(HAL_GetTick() - base_high_enter_tick) >= BASE_HIGH_TIMEOUT_MS)
        {
            Balance.Flag->base_high_Flag = false;
            current_base_high_flag = false;
        }

        if (current_base_high_flag == false && last_base_high_flag == true)
        {
            base_high_increment_active = false;
            base_high_decrement_active = true;

            base_high_enter_tick = HERO_CHASSIS_VALUE_1920_36;
        }

        if (base_high_increment_active == true)
        {
            base_high_override_active = true;
            base_high_target_length += BASE_HIGH_RISING_SPEED * TIME_STEP;

            if (base_high_target_length >= MAX_LEG_LENGTH)
            {
                base_high_target_length = MAX_LEG_LENGTH;
                base_high_increment_active = false;
            }
        }
        else if (base_high_decrement_active == true)
        {
            base_high_override_active = true;

            if (current_both_off_ground == false)
            {
                base_high_target_length -= BASE_HIGH_LOWING_SPEED * TIME_STEP;

                if (base_high_target_length <= TAR_LEG_LENGTH_INITIAL)
                {
                    base_high_target_length = TAR_LEG_LENGTH_INITIAL;
                    base_high_decrement_active = false;
                }
            }
        }

        /*
        * 已经抬到最高腿长后持续保持。
        */
        else if (current_base_high_flag == true)
        {
            base_high_override_active = true;
            base_high_target_length = MAX_LEG_LENGTH;
        }
    }

    /*
     * ================================================================
     * 第一优先级：渐变恢复
     * ================================================================
     */
    if (cycle_exit_return_active == true)
    {
        /*
         * 恢复过程中禁止F键中腿长状态介入。
         */
        Balance.Flag->Middle_Flag = false;
        length_increment_active = false;
        length_decrement_active = false;
        middle_flag_enter_tick = 0;
        last_middle_flag = false;

        float return_target_l;
        float return_target_r;

        if (now_is_cycle == true)
        {
            /*
             * SHIFT关闭高低腿长：
             * 仍在C_Cycle中，恢复到固定小陀螺腿长。
             */
            return_target_l = TAR_LEG_LENGTH_INITIAL - p_chassis->etc_config->cycle_length_l_offset;
            return_target_r = TAR_LEG_LENGTH_INITIAL - p_chassis->etc_config->cycle_length_r_offset;
        }
        else
        {
            /*
             * CTRL退出整个小陀螺：
             * 恢复到普通模式初始腿长。
             */
            return_target_l = TAR_LEG_LENGTH_INITIAL;
            return_target_r = TAR_LEG_LENGTH_INITIAL;
        }

        float step = CYCLE_EXIT_RETURN_SPEED * TIME_STEP;
        bool l_done = false;
        bool r_done = false;

        float err_l = return_target_l - p_chassis->target->leg_length_l;

        if (fabsf(err_l) <= step)
        {
            p_chassis->target->leg_length_l = return_target_l;
            l_done = true;
        }
        else
        {
            p_chassis->target->leg_length_l += sgn(err_l) * step;
        }

        float err_r = return_target_r - p_chassis->target->leg_length_r;

        if (fabsf(err_r) <= step)
        {
            p_chassis->target->leg_length_r = return_target_r;
            r_done = true;
        }
        else
        {
            p_chassis->target->leg_length_r += sgn(err_r) * step;
        }

        if (l_done == true && r_done == true)
        {
            cycle_exit_return_active = false;
        }
    }

    /*
     * ================================================================
     * 第二优先级：高低腿长小陀螺
     * ================================================================
     */
    else if (now_vary_leg_cycle == true)
    {
        float cycle_leg_high = MID_LEG_LENGTH + (MAX_LEG_LENGTH - MID_LEG_LENGTH) / HERO_CHASSIS_VALUE_2039_85;
        float cycle_leg_low = TAR_LEG_LENGTH_INITIAL;

        /*
         * 保留原来的左右腿offset处理。
         */
        if (p_chassis->etc_config->cycle_length_l_offset > p_chassis->etc_config->cycle_length_r_offset)
        {
            cycle_leg_high -= p_chassis->etc_config->cycle_length_l_offset;
            cycle_leg_low += p_chassis->etc_config->cycle_length_l_offset;
        }
        else
        {
            cycle_leg_high -= p_chassis->etc_config->cycle_length_r_offset;
            cycle_leg_low += p_chassis->etc_config->cycle_length_r_offset;
        }

        if (cycle_leg_rising == true)
        {
            p_chassis->target->leg_length_l += TIME_STEP * CYCLE_LEG_RISING_SPEED;
            p_chassis->target->leg_length_r += TIME_STEP * CYCLE_LEG_RISING_SPEED;

            if (p_chassis->target->leg_length_r >= cycle_leg_high)
            {
                p_chassis->target->leg_length_l = cycle_leg_high - p_chassis->etc_config->cycle_length_l_offset;
                p_chassis->target->leg_length_r = cycle_leg_high - p_chassis->etc_config->cycle_length_r_offset;
                cycle_leg_rising = false;
            }
        }
        else
        {
            p_chassis->target->leg_length_l -= TIME_STEP * CYCLE_LEG_LOWING_SPEED;
            p_chassis->target->leg_length_r -= TIME_STEP * CYCLE_LEG_LOWING_SPEED;

            if (p_chassis->target->leg_length_r <= cycle_leg_low)
            {
                p_chassis->target->leg_length_l = cycle_leg_low - p_chassis->etc_config->cycle_length_l_offset;
                p_chassis->target->leg_length_r = cycle_leg_low - p_chassis->etc_config->cycle_length_r_offset;
                cycle_leg_rising = true;
            }
        }
    }

    /*
     * ================================================================
     * 第三、第四优先级：
     * F键中腿长控制 + 固定腿长小陀螺
     * ================================================================
     */
    else
    {
        bool current_middle_flag = Balance.Flag->Middle_Flag;

        /*
         * Middle_Flag上升沿：
         * 开始逐渐升到中腿长。
         */
        if (current_middle_flag == true && last_middle_flag == false)
        {
            middle_flag_enter_tick = HAL_GetTick();

            length_increment_active = true;
            length_decrement_active = false;
        }

        /*
         * Middle_Flag下降沿：
         * 开始逐渐降回初始腿长。
         */
        if (current_middle_flag == false && last_middle_flag == true)
        {
            length_increment_active = false;
            length_decrement_active = true;
            middle_flag_enter_tick = 0;
        }

        



        if (current_middle_flag == true &&
            middle_flag_enter_tick != 0 &&
            HAL_GetTick() - middle_flag_enter_tick > HERO_CHASSIS_VALUE_2121_54)
        {
            Balance.Flag->Middle_Flag = false;

            current_middle_flag = false;
            length_increment_active = false;
            length_decrement_active = true;
            middle_flag_enter_tick = 0;
        }

        /*
         * 中腿长模式落地后自动关闭。
         * 下一周期通过Middle_Flag下降沿启动渐变下降。
         */
        if (current_middle_flag == true)
        {
            if (current_both_off_ground == false && last_both_off_ground == true)
            {
                Balance.Flag->Middle_Flag = false;
                current_middle_flag = false;
            }
        }

        /*
         * 逐渐升至中腿长。
         */
        if (length_increment_active == true)
        {
            p_chassis->target->leg_length_r += TIME_STEP * MID_LEG_RISING_SPEED;
            p_chassis->target->leg_length_l += TIME_STEP * MID_LEG_RISING_SPEED;

            if (p_chassis->target->leg_length_r >= MID_LEG_LENGTH)
            {
                p_chassis->target->leg_length_r = MID_LEG_LENGTH;
                p_chassis->target->leg_length_l = MID_LEG_LENGTH;
                length_increment_active = false;
            }
        }

        /*
         * 逐渐降回初始腿长。
         * 保留原逻辑：仅在双腿触地时执行下降。
         */
        if (length_decrement_active == true && current_both_off_ground == false)
        {
            p_chassis->target->leg_length_r -= TIME_STEP * MID_LEG_LOWING_SPEED;
            p_chassis->target->leg_length_l -= TIME_STEP * MID_LEG_LOWING_SPEED;

            if (p_chassis->target->leg_length_r <= TAR_LEG_LENGTH_INITIAL)
            {
                p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;
                p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
                length_decrement_active = false;
            }
        }

        










        if (now_is_cycle == true &&
            Balance.Flag->Middle_Flag == false &&
            length_increment_active == false &&
            length_decrement_active == false)
        {
            p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL - p_chassis->etc_config->cycle_length_l_offset;
            p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL - p_chassis->etc_config->cycle_length_r_offset;
        }
    }

    /*
     * 更新Middle_Flag及离地状态，用于下一周期边沿检测。
     */
    last_both_off_ground = current_both_off_ground;
    last_middle_flag = Balance.Flag->Middle_Flag;
    last_base_high_flag = Balance.Flag->base_high_Flag;
    /* ==================== 小陀螺及中腿长处理结束 ==================== */

    // 遥控器可控腿长标志位
    //      if (Balance.Flag->Leg_length_ctrl_Flag == true)
    //      {
    
    
    //      }

    /* -------------------- 退出磕膝上台阶模式时相关处理  begin-------------------- */
    static bool last_knee_strike_flag = false;
    bool current_knee_strike_flag = Balance.Flag->KNEE_STRIKE_Flag;

    // KNEE_STRIKE_Flag下降沿触发递减模式
    if (last_knee_strike_flag == true && current_knee_strike_flag == false)
        knee_strike_exit_decrement_active = true;
				
    // 磕膝退出后的递减处理：逐步回到初始腿长
    // if (knee_strike_exit_decrement_active == true)
    if (knee_strike_exit_decrement_active == true && p_chassis->mode != C_Cycle)
    {
        p_chassis->target->leg_length_r -= HERO_CHASSIS_VALUE_2225_44 * KNEE_STRIKE_EXIT_DECREMENT_SPEED;
        p_chassis->target->leg_length_l -= HERO_CHASSIS_VALUE_2226_44 * KNEE_STRIKE_EXIT_DECREMENT_SPEED;

        if (p_chassis->target->leg_length_r <= TAR_LEG_LENGTH_INITIAL)
        {
                p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;
                p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
                knee_strike_exit_decrement_active = false;
        }
    }
    /* -------------------- 退出磕膝上台阶模式时相关处理  end-------------------- */

    // }

    // 卡腿处理，用同一个 length_offset
    // if(p_chassis->stuck_info->stuck_l)
    //     p_chassis->stuck_info->length_offset += p_chassis->stuck_info->length_add_speed;
    // else
    

    // if(p_chassis->stuck_info->stuck_r)
    //     p_chassis->stuck_info->length_offset += p_chassis->stuck_info->length_add_speed;
    // else
    

    // p_chassis->target->leg_length_l += p_chassis->stuck_info->length_offset;
    // p_chassis->target->leg_length_r += p_chassis->stuck_info->length_offset;


    /* ====== 离地伸腿处理：仅在 Follow/Boss 模式下生效 ====== */
   


   #define OFF_GROUND_LENGTH_SPEED HERO_OFF_GROUND_LENGTH_SPEED
   #define ON_GROUND_LENGTH_SPEED HERO_ON_GROUND_LENGTH_SPEED

   
   

   if((p_chassis->mode == C_Follow || p_chassis->mode == C_Boss) && !knee_strike_exit_decrement_active && \
        !p_chassis->knee_strike_info->knee_strike_exit_flag )
   {
       /* -------------------- 右腿 -------------------- */
       // 离地上升沿
       if (p_chassis->Leg_Unit[R_Leg]->off_ground && !last_r_offground)
       {
        //    p_chassis->target->leg_length_r_before = p_chassis->target->leg_length_r;
        // 判断中腿长标志位
        if(Balance.Flag->Middle_Flag)
            p_chassis->target->leg_length_r_before = MID_LEG_LENGTH;
        else
            p_chassis->target->leg_length_r_before = TAR_LEG_LENGTH_INITIAL;
           r_off_ground_increment_active = true;
           r_off_ground_decrement_active = false;
       }

       // 伸腿
       if (r_off_ground_increment_active && p_chassis->Leg_Unit[R_Leg]->off_ground)
//        if (p_chassis->Leg_Unit[R_Leg]->off_ground)
       {
           p_chassis->target->leg_length_r += HERO_CHASSIS_VALUE_2285_47 * OFF_GROUND_LENGTH_SPEED;
           if (p_chassis->target->leg_length_r >= OFF_GROUND_LENGTH)
           {
               p_chassis->target->leg_length_r = OFF_GROUND_LENGTH;
               r_off_ground_increment_active = false;
           }
       }
//        else
//            r_off_ground_increment_active = false;

       // 触地下降沿
       if (!p_chassis->Leg_Unit[R_Leg]->off_ground && last_r_offground)
       {
           r_off_ground_decrement_active = true;
           r_off_ground_increment_active = false;  // 必须关闭
       }

       // 缩腿
       if (r_off_ground_decrement_active && !p_chassis->Leg_Unit[R_Leg]->off_ground)
       {
           p_chassis->target->leg_length_r -= HERO_CHASSIS_VALUE_2305_47 * ON_GROUND_LENGTH_SPEED;
           if (p_chassis->target->leg_length_r <= p_chassis->target->leg_length_r_before)
           {
               p_chassis->target->leg_length_r = p_chassis->target->leg_length_r_before;
               r_off_ground_decrement_active = false;
           }
       }

       // 修改腿长 pid
    //    if (p_chassis->Leg_Unit[R_Leg]->off_ground)
    //    {
    
    
    //    }
    //    else
    //    {
    
    
    //    }

       /* -------------------- 左腿 -------------------- */
       // 离地上升沿
       if (p_chassis->Leg_Unit[L_Leg]->off_ground && !last_l_offground)
       {
        //    p_chassis->target->leg_length_l_before = p_chassis->target->leg_length_l;
        if(Balance.Flag->Middle_Flag)
            p_chassis->target->leg_length_l_before = MID_LEG_LENGTH;
        else
            p_chassis->target->leg_length_l_before = TAR_LEG_LENGTH_INITIAL;
           l_off_ground_increment_active = true;
           l_off_ground_decrement_active = false;
       }

       // 伸腿
       if (l_off_ground_increment_active && p_chassis->Leg_Unit[L_Leg]->off_ground)
//        if(p_chassis->Leg_Unit[L_Leg]->off_ground)
       {
           p_chassis->target->leg_length_l += HERO_CHASSIS_VALUE_2342_47 * OFF_GROUND_LENGTH_SPEED;
           if (p_chassis->target->leg_length_l >= OFF_GROUND_LENGTH)
           {
               p_chassis->target->leg_length_l = OFF_GROUND_LENGTH;
               l_off_ground_increment_active = false;
           }
       }
//        else
//            l_off_ground_increment_active = false;

       // 触地下降沿
       if (!p_chassis->Leg_Unit[L_Leg]->off_ground && last_l_offground)
       {
            l_off_ground_decrement_active = true;
            l_off_ground_increment_active = false;
       }

       // 缩腿
       if (l_off_ground_decrement_active && !p_chassis->Leg_Unit[L_Leg]->off_ground)
       {
           p_chassis->target->leg_length_l -= HERO_CHASSIS_VALUE_2362_47 * ON_GROUND_LENGTH_SPEED;
           if (p_chassis->target->leg_length_l <= p_chassis->target->leg_length_l_before)
           {
               p_chassis->target->leg_length_l = p_chassis->target->leg_length_l_before;
               l_off_ground_decrement_active = false;
           }
       }

    //    // 修改腿长 pid
    //    if (p_chassis->Leg_Unit[L_Leg]->off_ground)
    //    {
    
    
    //    }
    //    else
    //    {
    
    
    //    }
   }
   else
    {
        r_off_ground_increment_active = false;
        r_off_ground_decrement_active = false;
        l_off_ground_increment_active = false;
        l_off_ground_decrement_active = false;

        last_r_offground = false;
        last_l_offground = false;
    }

   last_r_offground = p_chassis->Leg_Unit[R_Leg]->off_ground;
   last_l_offground = p_chassis->Leg_Unit[L_Leg]->off_ground;
	 
	 // ==================== Follow/Boss（包含 Middle_Flag）根据 pitch 误差缩减腿长 ====================
//    if((p_chassis->mode == C_Follow || p_chassis->mode == C_Boss) && \
//        middle_flight_pitch_bypass == false)
    
    // 这时应该是一直处于离地状态，所以这里的判断条件额外或一个 跳跃落地 
    if(((p_chassis->mode == C_Follow || p_chassis->mode == C_Boss) && \
       p_chassis->Leg_Unit[R_Leg]->off_ground == false && p_chassis->Leg_Unit[L_Leg]->off_ground == false) || \
       p_chassis->jump_info->jump_land_flag )
    {
        const float threshold_deg = p_chassis->etc_config->pitch_err_threshold_deg;
        const float max_deg = p_chassis->etc_config->pitch_err_max_deg;
        const float max_reduction = constrain(p_chassis->etc_config->leg_reduction_ratio, 0.0f, HERO_CHASSIS_VALUE_2407_97);

        // float pitch_err = p_chassis->target->thetab - p_chassis->Posture->info->pitch;
        float pitch_err = p_chassis->Posture->info->pitch;  // 如果速度相差过大，会主动限 pitch_err，先测试
        float err_deg = fabsf(pitch_err) * Rad2Angle;

        if (max_deg <= threshold_deg)		// 防止参数设置错误
            pitch_reduction_factor = (err_deg > threshold_deg) ? (HERO_CHASSIS_VALUE_2414_67 - max_reduction) : HERO_CHASSIS_VALUE_2414_91;
        else if (err_deg <= threshold_deg)
            pitch_reduction_factor = HERO_CHASSIS_VALUE_2416_38;
        else if (err_deg >= max_deg)
            pitch_reduction_factor = HERO_CHASSIS_VALUE_2418_38 - max_reduction;
        else
        {
            float ratio = (err_deg - threshold_deg) / (max_deg - threshold_deg);
            pitch_reduction_factor = HERO_CHASSIS_VALUE_2422_38 - max_reduction * ratio;
        }

        pitch_unlimited_leg_length_l = p_chassis->target->leg_length_l;
        pitch_unlimited_leg_length_r = p_chassis->target->leg_length_r;
        p_chassis->target->leg_length_l = pitch_unlimited_leg_length_l * pitch_reduction_factor;
        p_chassis->target->leg_length_r = pitch_unlimited_leg_length_r * pitch_reduction_factor;
        // 普通模式设置最短腿长为 TAR_LEG_LENGTH_INITIAL ，没啥问题
        if(err_deg > threshold_deg)
        {
            p_chassis->target->leg_length_l = fmaxf(p_chassis->target->leg_length_l, TAR_LEG_LENGTH_INITIAL - HERO_CHASSIS_VALUE_2432_111);
            p_chassis->target->leg_length_r = fmaxf(p_chassis->target->leg_length_r, TAR_LEG_LENGTH_INITIAL - HERO_CHASSIS_VALUE_2433_111);
        }
        
        pitch_limit_applied_last_cycle = true;
    }

    /*
    * ================================================================
    * 高腿长最终覆盖
    * ================================================================
    *
    * 放在pitch、离地伸腿、磕膝退出等处理之后，
    * 确保高腿长目标不受其他腿长逻辑影响。
    */
    if (base_high_override_active == true)
    {
        p_chassis->target->leg_length_l = base_high_target_length;
        p_chassis->target->leg_length_r = base_high_target_length;

        // 当前周期的pitch结果已经被高腿长覆盖，不允许下一周期恢复pitch处理前保存的旧腿长。
        pitch_limit_applied_last_cycle = false;
    }

    // 日志：mode jump_land_flag pitch_err pitch_reduction_factor target_leg_length
    
    
    // {
    
    
    //         p_chassis->mode, p_chassis->jump_info->jump_step ,p_chassis->jump_info->jump_land_flag, p_chassis->Posture->info->pitch, \
    //         pitch_reduction_factor, p_chassis->target->leg_length_l, p_chassis->target->leg_length_r);
    // }

    /* ---------- 原有最终限幅 ---------- */
    p_chassis->target->leg_length_l = constrain(p_chassis->target->leg_length_l, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
    p_chassis->target->leg_length_r = constrain(p_chassis->target->leg_length_r, MIN_LEG_LENGTH, MAX_LEG_LENGTH);

    // 更新上一拍KNEE_STRIKE标志位
    last_knee_strike_flag = current_knee_strike_flag;

    // 日志：左腿 支持力，离地标志位，目标腿长，实际腿长
    
    
    // {
    
    
    //             p_chassis->Leg_Unit[L_Leg]->force->F_support, p_chassis->Leg_Unit[L_Leg]->off_ground, 
    
    // }
    
}

/**
 * @brief  左右腿thetal目标值更新
 * @param  Chassis_t* p_chassis
 * @retval None
 */
static void Chassis_Thetal_Target_Update(Chassis_t *p_chassis)
{
      // 此为默认情况，特殊情况时后续可以覆盖此处的目标值
      p_chassis->target->thetal_r = p_chassis->target->thetal_by_length;
      p_chassis->target->thetal_l = p_chassis->target->thetal_by_length;
			
    if (p_chassis->mode == C_Cycle)
      {
            p_chassis->target->thetal_r = p_chassis->etc_config->cycle_thetal_l_target * Degree_to_rad;
            p_chassis->target->thetal_l = p_chassis->etc_config->cycle_thetal_r_target * Degree_to_rad;
      }
    //   else if(Balance.Flag->Middle_Flag)
    //   {
    
    
    //   }
      else
      {
        p_chassis->target->thetal_r = -0.f * Degree_to_rad;
        p_chassis->target->thetal_l = -0.f * Degree_to_rad;
      }
}

/**
 * @brief  底盘thetab目标值更新
 * @param  None
 * @retval None
 */
static void Chassis_Thetab_Target_Update(Chassis_t *p_chassis)
{
    #define THETAB_TARGET_DEG_SHORT_LEG  HERO_CHASSIS_VALUE_2520_42  // 最短腿时目标thetab角度（°）
    #define THETAB_TARGET_DEG_MID_LEG    HERO_CHASSIS_VALUE_2521_42  // 中腿长及以上时目标thetab角度（°）

    /* 小陀螺模式机体水平控制参数 */
    
    #define CYCLE_THETAB_TARGET_LIMIT_DEG   HERO_CHASSIS_VALUE_2525_45        /* 最终送给LQR的theta_b目标值限幅 */
    #define CYCLE_THETAB_TRIM_LIMIT_DEG     HERO_CHASSIS_VALUE_2526_45        /* pitch积分补偿最大值，不包含原有前馈 */
    #define CYCLE_PITCH_ERROR_DEADBAND_DEG  HERO_CHASSIS_VALUE_2527_45        /* pitch误差死区，避免零点附近来回积分 */
    #define CYCLE_PITCH_ERROR_FILTER_TAU    HERO_CHASSIS_VALUE_2528_45       /* pitch误差低通滤波时间常数 */
    #define CYCLE_PITCH_LEVEL_KI            HERO_CHASSIS_VALUE_2529_45    /* 积分系数：单位约为 theta_b目标角度 / (pitch误差角度·s)*/
    #define CYCLE_THETAB_SLEW_RATE_DEG_S    HERO_CHASSIS_VALUE_2530_45   /* theta_b目标值最大变化速度，防止进入小陀螺时目标突变 */

    static float cycle_pitch_error_filtered_deg = 0.0f;
    static float cycle_thetab_trim_deg = 0.0f;
    static float cycle_thetab_command_deg = 0.0f;
    static uint8_t cycle_mode_last = HERO_CHASSIS_VALUE_2535_38;

    if(p_chassis->mode == C_Cycle)
    {
        /*
        * 小陀螺模式theta_b目标计算
        *
        * 控制结构：
        * 腿长前馈 + 弹量前馈 + pitch积分反馈
        */

        


        float l0_avg = 0.5f * (p_chassis->Leg_Unit[R_Leg]->Link->info->length->l0 + p_chassis->Leg_Unit[L_Leg]->Link->info->length->l0);
        l0_avg = constrain(l0_avg, MIN_LEG_LENGTH, MAX_LEG_LENGTH);

        float thetab_feedforward_deg;

        if (l0_avg <= MIN_LEG_LENGTH)
            thetab_feedforward_deg = THETAB_TARGET_DEG_SHORT_LEG;
        else if (l0_avg >= MID_LEG_LENGTH)
            thetab_feedforward_deg = THETAB_TARGET_DEG_MID_LEG;
        else
        {
            float leg_ratio = (l0_avg - MIN_LEG_LENGTH) / (MID_LEG_LENGTH - MIN_LEG_LENGTH);
            leg_ratio = constrain(leg_ratio, 0.0f, HERO_CHASSIS_VALUE_2561_52);
            thetab_feedforward_deg = THETAB_TARGET_DEG_SHORT_LEG + (THETAB_TARGET_DEG_MID_LEG - THETAB_TARGET_DEG_SHORT_LEG) * leg_ratio;
        }

        


        float remain_bullet = HERO_CHASSIS_VALUE_2568_31 - Hero_ReadConsumedPayloadCount();
        remain_bullet = constrain(remain_bullet, 0.0f, HERO_CHASSIS_VALUE_2569_56);

        



        float bullet_ratio = HERO_CHASSIS_VALUE_2575_30 + HERO_CHASSIS_VALUE_2575_37 * (HERO_CHASSIS_VALUE_2575_45 - remain_bullet) / HERO_CHASSIS_VALUE_2575_70;
        bullet_ratio = constrain(bullet_ratio, HERO_CHASSIS_VALUE_2576_48, HERO_CHASSIS_VALUE_2576_54);
        thetab_feedforward_deg *= bullet_ratio;

        /* 保存当前基础前馈，方便调试观察 */
        p_chassis->etc_config->cycle_thetab_target = thetab_feedforward_deg;

        


        float pitch_measure_deg = p_chassis->Posture->info->pitch_degree;
        float pitch_error_deg = 0.0f - pitch_measure_deg;

        



        float filter_alpha = TIME_STEP / (CYCLE_PITCH_ERROR_FILTER_TAU + TIME_STEP);
        filter_alpha = constrain(filter_alpha, 0.0f, HERO_CHASSIS_VALUE_2593_54);
        cycle_pitch_error_filtered_deg += filter_alpha * (pitch_error_deg - cycle_pitch_error_filtered_deg);
        float pitch_error_control_deg;
        if(cycle_pitch_error_filtered_deg > CYCLE_PITCH_ERROR_DEADBAND_DEG)
            pitch_error_control_deg = cycle_pitch_error_filtered_deg - CYCLE_PITCH_ERROR_DEADBAND_DEG;
        else if(cycle_pitch_error_filtered_deg < -CYCLE_PITCH_ERROR_DEADBAND_DEG)
            pitch_error_control_deg = cycle_pitch_error_filtered_deg + CYCLE_PITCH_ERROR_DEADBAND_DEG;
        else
            pitch_error_control_deg = 0.0f;

        


        float trim_candidate_deg = cycle_thetab_trim_deg + CYCLE_PITCH_LEVEL_KI * pitch_error_control_deg * TIME_STEP;
        trim_candidate_deg = constrain(trim_candidate_deg, -CYCLE_THETAB_TRIM_LIMIT_DEG, CYCLE_THETAB_TRIM_LIMIT_DEG);
        /* 积分后的未限幅目标 */
        float target_candidate_deg = thetab_feedforward_deg + trim_candidate_deg;

        





        bool allow_integral = false;

        if ((target_candidate_deg <= CYCLE_THETAB_TARGET_LIMIT_DEG) &&
            (target_candidate_deg >= -CYCLE_THETAB_TARGET_LIMIT_DEG))
            allow_integral = true;
        else if ((target_candidate_deg > CYCLE_THETAB_TARGET_LIMIT_DEG) &&
                (pitch_error_control_deg < 0.0f))
            allow_integral = true;
        else if ((target_candidate_deg < -CYCLE_THETAB_TARGET_LIMIT_DEG) &&
                (pitch_error_control_deg > 0.0f))
            allow_integral = true;

        if (allow_integral)
            cycle_thetab_trim_deg = trim_candidate_deg;

        



        float thetab_target_raw_deg = thetab_feedforward_deg + cycle_thetab_trim_deg;
        thetab_target_raw_deg = constrain(thetab_target_raw_deg, -CYCLE_THETAB_TARGET_LIMIT_DEG, CYCLE_THETAB_TARGET_LIMIT_DEG);

        


        float max_target_step_deg = CYCLE_THETAB_SLEW_RATE_DEG_S * TIME_STEP;
        float target_change_deg = thetab_target_raw_deg - cycle_thetab_command_deg;
        target_change_deg = constrain(target_change_deg, -max_target_step_deg, max_target_step_deg);
        cycle_thetab_command_deg += target_change_deg;
        /* 再次进行最终安全限幅 */
        cycle_thetab_command_deg = constrain(cycle_thetab_command_deg, -CYCLE_THETAB_TARGET_LIMIT_DEG, CYCLE_THETAB_TARGET_LIMIT_DEG);

        



        p_chassis->target->thetab = cycle_thetab_command_deg * Degree_to_rad;

        
        
        // {
        
        
        // }
            
    }

    
    else if(p_chassis->mode == C_Jump && p_chassis->jump_info->jump_step == J_AUTO_CHECK)
        p_chassis->target->thetab = HERO_CHASSIS_VALUE_2666_37 * Degree_to_rad;
    // --------------- 防止下台阶磕屁股，跳跃后前冲太多 --------------- //
    else if(p_chassis->mode == C_Follow)
    {
        p_chassis->target->thetab = 0.f;

        float pitch_measure, measure_sd1, sd1_err, err_ratio, err_max_degree;
        // 当前pitch测量值，单位rad
        pitch_measure = p_chassis->Posture->info->pitch;
        // 当前测量速度，单位m/s
        measure_sd1 = 0.5f * (p_chassis->Leg_Unit[R_Leg]->Straight->info->sd1 + p_chassis->Leg_Unit[L_Leg]->Straight->info->sd1);
        // 目标速度和当前速度的差值，单位m/s
        // 只考虑刹车的时候
        sd1_err = measure_sd1 - p_chassis->target->sd1;
        if(sd1_err < 0.f)
            return;
        
        
        err_ratio = constrain(sd1_err / p_chassis->etc_config->pitch_err_limit_speed, 0.0f, HERO_CHASSIS_VALUE_2684_93);
        // 差值越大，pitch允许误差越小
        err_max_degree = p_chassis->etc_config->pitch_err_max_low_speed +
                        (p_chassis->etc_config->pitch_err_max_high_speed -
                        p_chassis->etc_config->pitch_err_max_low_speed) * err_ratio;
        if( p_chassis->Leg_Unit[R_Leg]->off_ground == false &&
            p_chassis->Leg_Unit[L_Leg]->off_ground == false)
        p_chassis->target->thetab = constrain(p_chassis->target->thetab, \
                                    pitch_measure - err_max_degree * Degree_to_rad, pitch_measure + err_max_degree * Degree_to_rad);
    }
    else
        p_chassis->target->thetab = 0.f;
    
    if (p_chassis->mode == C_Cycle && p_chassis->last_mode != C_Cycle)
    {
        /* 刚进入小陀螺模式 */
        cycle_pitch_error_filtered_deg = 0.0f;
        cycle_thetab_trim_deg = 0.0f;
        cycle_thetab_command_deg = p_chassis->target->thetab / Degree_to_rad;
    }
    else if (p_chassis->mode != C_Cycle && p_chassis->last_mode == C_Cycle)
    {
        /* 刚退出小陀螺模式 */
        cycle_pitch_error_filtered_deg = 0.0f;
        cycle_thetab_trim_deg = 0.0f;
        cycle_thetab_command_deg = 0.0f;
    }
    
    // else
    // {
    
    
    
    //     float target_deg;
    
    
    //     else
    //     {
    
    
    //         target_deg = THETAB_TARGET_DEG_SHORT_LEG + (THETAB_TARGET_DEG_MID_LEG - THETAB_TARGET_DEG_SHORT_LEG) * ratio;
    //     }
    //     p_chassis->etc_config->cycle_thetab_target = target_deg;
    //     p_chassis->target->thetab = p_chassis->etc_config->cycle_thetab_target * Degree_to_rad;

    //     // 根据弹容量线性拟合一个比例
    
    
    
    

    
    //     p_chassis->target->thetab *= ratio;
        
    // }

    
}


static void Chassis_Speed_Limit(Chassis_t *p_chassis)
{
    float speed_ratio, max_target_acc, measure_sd1, pitch_speed_rate;



    const float l0_avg_local = 0.5f * (p_chassis->Leg_Unit[R_Leg]->Link->info->length->l0 + p_chassis->Leg_Unit[L_Leg]->Link->info->length->l0);
    const float l0_avg = constrain(l0_avg_local, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
    const float high_leg_ratio =    constrain((l0_avg - MID_LEG_LENGTH) / (MAX_LEG_LENGTH - MID_LEG_LENGTH), 0.0f, HERO_CHASSIS_VALUE_2752_116);
    const float leg_ratio_all =     constrain((l0_avg - MIN_LEG_LENGTH) /  (MAX_LEG_LENGTH - MIN_LEG_LENGTH),0.0f, HERO_CHASSIS_VALUE_2753_116);

    // 计算加速和速度限制
    float F_acc, Fw, Ff_cal, Ff_max;
    static float limit_coe_arr[HERO_CHASSIS_VALUE_2757_32] = {HERO_CAP_LIMIT_FIRST_COEFFICIENT, HERO_CHASSIS_VALUE_2757_73, HERO_CHASSIS_VALUE_2757_79, HERO_CHASSIS_VALUE_2757_85, HERO_CHASSIS_VALUE_2757_91, HERO_CAP_LIMIT_MIDDLE_COEFFICIENT, HERO_CHASSIS_VALUE_2757_132, HERO_CHASSIS_VALUE_2757_138, HERO_CHASSIS_VALUE_2757_144, HERO_CHASSIS_VALUE_2757_150};
    float limit_coe = HERO_CHASSIS_VALUE_2758_23;
    


    if (p_chassis->target->yaw_v_degree * p_chassis->target->sd1 > 0)
    {
        if (p_chassis->target->sd1 > 0)
            Ff_max = p_chassis->Leg_Unit[L_Leg]->force->F_support * HERO_CHASSIS_VALUE_2765_69;
        else
            Ff_max = p_chassis->Leg_Unit[L_Leg]->force->F_support * HERO_CHASSIS_VALUE_2767_69;

        F_acc = p_chassis->Posture->info->x_world * m_w;
        Fw = m_w * p_chassis->Leg_Unit[L_Leg]->Straight->info->sd1 * p_chassis->Posture->info->yaw_v;

        arm_sqrt_f32((F_acc * F_acc + Fw * Fw), &Ff_cal);

        if (Ff_cal > Ff_max)
        {
            limit_coe = limit_coe_arr[binarySearchClosestLess(limit_coe_arr, HERO_CHASSIS_VALUE_2776_78, Ff_max, Ff_cal)];
            p_chassis->target->sd1 = p_chassis->Leg_Unit[L_Leg]->Straight->info->sd1 * limit_coe;
        }
    }

    


    else if (p_chassis->target->yaw_v_degree * p_chassis->target->sd1 < 0)
    {
        if (p_chassis->target->sd1 > 0)
            Ff_max = p_chassis->Leg_Unit[R_Leg]->force->F_support * HERO_CHASSIS_VALUE_2787_69;
        else
            Ff_max = p_chassis->Leg_Unit[R_Leg]->force->F_support * HERO_CHASSIS_VALUE_2789_69;

        F_acc = p_chassis->Posture->info->x_world * m_w;
        Fw = m_w * p_chassis->Leg_Unit[R_Leg]->Straight->info->sd1 * p_chassis->Posture->info->yaw_v;

        arm_sqrt_f32((F_acc * F_acc + Fw * Fw), &Ff_cal);

        if (Ff_cal > Ff_max)
        {
            limit_coe = limit_coe_arr[binarySearchClosestLess(limit_coe_arr, HERO_CHASSIS_VALUE_2798_78, Ff_max, Ff_cal)];
            p_chassis->target->sd1 = p_chassis->Leg_Unit[R_Leg]->Straight->info->sd1 * limit_coe;
        }
    }

    // -------------------- 各种速度限制 -------------------- //
    #define SD1_BACKWARD_SPEED_RATIO HERO_SD1_BACKWARD_SPEED_RATIO   
    




		
    /* ------ 根据 yaw 误差缩放目标速度 begin ------ */
    #define SD1_YAW_LIMIT_ERR_MAX HERO_SD1_YAW_LIMIT_ERR_MAX
    if (p_chassis->mode != C_Cycle)
    {
        float yaw_measure_degree;
        float yaw_err_degree;
        float yaw_sd1_ratio;

        if (p_chassis->mode == C_Boss)
            yaw_measure_degree = p_chassis->Posture->info->yaw_degree;
        else
            yaw_measure_degree = gimbal.base_info.yaw_mec_360_angle;

        yaw_err_degree = half_cycle(p_chassis->target->yaw_degree - yaw_measure_degree, HERO_CHASSIS_VALUE_2824_89);
        yaw_sd1_ratio = HERO_CHASSIS_VALUE_2825_25 - constrain(fabsf(yaw_err_degree) / SD1_YAW_LIMIT_ERR_MAX, 0.0f, HERO_CHASSIS_VALUE_2825_95);
        p_chassis->target->sd1 *= yaw_sd1_ratio;
    }
    /* ------ 根据 yaw 误差缩放目标速度 end ------ */

    /* ------ 根据 pitch 误差角度限制目标速度 begin ------ */
    if (p_chassis->mode == C_Follow ||  p_chassis->mode == C_Boss)
    {
//        float pitch_abs_degree, pitch_ratio, pitch_speed_rate, remain_ratio;
        float pitch_degree_err, pitch_ratio, remain_ratio;

        pitch_degree_err = fabsf(p_chassis->Posture->info->pitch_degree - p_chassis->target->thetab * Rad2Angle);

        pitch_ratio =   (pitch_degree_err - p_chassis->etc_config->pitch_speed_limit_start_degree) /
            (p_chassis->etc_config->pitch_speed_limit_end_degree - p_chassis->etc_config->pitch_speed_limit_start_degree);
        pitch_ratio = constrain(pitch_ratio, 0.0f, HERO_CHASSIS_VALUE_2840_52);
        remain_ratio = HERO_CHASSIS_VALUE_2841_24 - pitch_ratio;
        pitch_speed_rate = p_chassis->etc_config->pitch_speed_limit_min_rate + 
            (HERO_CHASSIS_VALUE_2843_14 - p_chassis->etc_config->pitch_speed_limit_min_rate) * remain_ratio * remain_ratio;
        p_chassis->target->sd1 *= pitch_speed_rate;
    }
    /* ------ 根据 pitch 角度限制目标速度 end ------ */

    // Balance 中腿长，最大目标速度为定值，不进行其他限制
   if(Balance.Flag->Middle_Flag == true)
   {
       p_chassis->target->sd1 = constrain(p_chassis->target->sd1, \
           -MAX_SPEED_WITH_FLY_OFF_GROUND * SD1_BACKWARD_SPEED_RATIO, MAX_SPEED_WITH_FLY_OFF_GROUND);
       return;
   }

   if(p_chassis->mode == C_Jump && p_chassis->jump_info->jump_step == J_AUTO_CHECK)
   {
       p_chassis->target->sd1 = constrain(p_chassis->target->sd1, \
           -MAX_SPEED_WITH_FLY_OFF_GROUND * SD1_BACKWARD_SPEED_RATIO, MAX_SPEED_WITH_FLY_OFF_GROUND);
       return;
   }
    // ------------------------------------------------------------

    /* ------ 根据腿长线性缩放目标速度 begin ------ */

    speed_ratio = HERO_CHASSIS_VALUE_2866_19 + ((MAX_SPEED_WITH_HIGH_LEG / MAX_SPEED_WITH_SHORT_LEG) - HERO_CHASSIS_VALUE_2866_82) * leg_ratio_all;
    p_chassis->target->sd1 *= speed_ratio;
    /* ------ 根据腿长线性缩放目标速度 end ------ */

    /* ------ 后退速度 限制 begin ------ */
    if (p_chassis->mode != C_Cycle)
    {
        float sd1_forward_limit = MAX_SPEED_WITH_SHORT_LEG * speed_ratio;
        float sd1_backward_limit = sd1_forward_limit * SD1_BACKWARD_SPEED_RATIO;

        p_chassis->target->sd1 = constrain( p_chassis->target->sd1, -sd1_backward_limit, sd1_forward_limit);
    }
    /* ------ 后退速度 限制 end ------ */

    /* ------ 限制最大加速度 begin ------ */
    // 磕膝上台阶特殊处理
		max_target_acc = p_chassis->etc_config->sd1_acc_limit_short_leg +
										(p_chassis->etc_config->sd1_acc_limit_long_leg - p_chassis->etc_config->sd1_acc_limit_short_leg) * leg_ratio_all;
    // 当前测量速度（左右腿一致，取平均）
    measure_sd1 = 0.5f * (p_chassis->Leg_Unit[R_Leg]->Straight->info->sd1 + p_chassis->Leg_Unit[L_Leg]->Straight->info->sd1);
    p_chassis->target->sd1 = constrain(p_chassis->target->sd1, measure_sd1 - max_target_acc, measure_sd1 + max_target_acc);
    /* ------ 限制最大加速度 end ------ */
}







static void Chassis_Pitch_Target_Update(Chassis_t *p_chassis)
{
      Leg_Unit_t Leg;

      // 右腿
      Leg = *p_chassis->Leg_Unit[R_Leg];
      if(Leg.off_ground == true)
      {
            Leg.Straight->target_state_update(  Leg.Straight,
                                               p_chassis->target->thetal_r, p_chassis->target->thetald1,
                                               Leg.Straight->info->s, Leg.Straight->info->sd1,
                                               Leg.Straight->info->thetab, Leg.Straight->info->thetabd1);
      }
      else
      {
            Leg.Straight->target_state_update(  Leg.Straight,
                                               p_chassis->target->thetal_r, p_chassis->target->thetald1,
                                               p_chassis->target->s, p_chassis->target->sd1,
                                               p_chassis->target->thetab, p_chassis->target->thetabd1);
      }

      // 左腿
      Leg = *p_chassis->Leg_Unit[L_Leg];
      if(Leg.off_ground == true)
      {
            Leg.Straight->target_state_update(  Leg.Straight,
                                               p_chassis->target->thetal_l, p_chassis->target->thetald1,
                                               Leg.Straight->info->s, Leg.Straight->info->sd1,
                                               Leg.Straight->info->thetab, Leg.Straight->info->thetabd1);
      }
      else
      {
            Leg.Straight->target_state_update(  Leg.Straight,
                                               p_chassis->target->thetal_l, p_chassis->target->thetald1,
                                               p_chassis->target->s, p_chassis->target->sd1,
                                               p_chassis->target->thetab, p_chassis->target->thetabd1);
      }
}

/*功率限制*/
float k_power = HERO_CHASSIS_VALUE_2936_17; // 功率上限系数，越大相当于允许的功率越大
/**
 * @brief 底盘功率限制
 * @param p_chassis: 底盘结构体指针
 * @retval None
 */
static void Chassis_Power_Limit(void)
{
    /**----------------------前后运动功率限制 begin------------------------- */
     Link_t *Link;
     if (fabsf(Chassis.Leg_Unit[L_Leg]->Link->info->force->Tp_target) >= fabsf(Chassis.Leg_Unit[R_Leg]->Link->info->force->Tp_target))
     {
         Power_Limit.Tp_Big = fabsf(Chassis.Leg_Unit[L_Leg]->Link->info->force->Tp_target);
         Link = Chassis.Leg_Unit[L_Leg]->Link;
     }
     else
     {
         Power_Limit.Tp_Big = fabsf(Chassis.Leg_Unit[R_Leg]->Link->info->force->Tp_target);
         Link = Chassis.Leg_Unit[R_Leg]->Link;
     }

     // 功率上限转换为理论最大推进力
     Power_Limit.Nf = (k_power * Judge.info->chassis_power_limit / HERO_CHASSIS_VALUE_2958_68 * _3508_SELFMADE_TORQUE_CONSTANT / WHEEL_RADIUS) -
                      ((2 * Power_Limit.Tp_Big / Chassis.target->leg_length_l) * fabsf(arm_cos_f32(Link->info->angle->vir_phi0))) -
                      (float)(m_all * g * (Chassis.target->leg_length_l) * fabsf(arm_sin_f32(Link->info->angle->vir_phi0))) -
                      (float)(m_all * g * fabsf(arm_cos_f32(Link->info->angle->vir_phi0)) * fabsf(arm_sin_f32(Link->info->angle->vir_phi0)));

     Power_Limit.kk = arm_sin_f32(Link->info->angle->vir_phi0);     // 没用到

     Power_Limit.a = (float)Power_Limit.Nf / m_all;

     Chassis.target->limit_v = Chassis.target->limit_v + Power_Limit.a * TIME_STEP;

     if (Chassis.target->limit_v >= MAX_SPEED_WITH_SHORT_LEG)
         Chassis.target->limit_v = MAX_SPEED_WITH_SHORT_LEG;

     if (Chassis.target->limit_v <= HERO_CHASSIS_VALUE_2972_37) // 阈值得调
         Chassis.target->limit_v = HERO_CHASSIS_VALUE_2973_36;
     /**----------------------前后运动功率限制 end------------------------- */

     /**----------------------转向功率限制系数计算 begin------------------------- */
     float k_buffer;
     float k_cap;
     float chassis_power_buffer = Judge.info->chassis_power_buffer;
     // 根据裁判系统是否在线来决定是否根据缓冲能量限制
     if (Judge.status->status == DEV_ONLINE)
         k_buffer = constrain(Judge.info->chassis_power_buffer / HERO_CHASSIS_VALUE_2982_66, 0.f, HERO_CHASSIS_VALUE_2982_77);
     else
         k_buffer = 1;
				 
     // 超电剩余容量比例
     if (cap.state == DEV_ONLINE)
         k_cap = constrain(cap.info.cap_u / HERO_CHASSIS_VALUE_2988_45, 0.f, HERO_CHASSIS_VALUE_2988_57);
     else
         k_cap = HERO_CHASSIS_VALUE_2990_18;

     if (chassis_power_buffer > Power_Limit.turn_limit_high_buffer_threshold)
         Power_Limit.k_buffer_limit = k_buffer;
     else if (chassis_power_buffer > Power_Limit.turn_limit_mid_buffer_threshold)
         Power_Limit.k_buffer_limit = k_buffer * k_buffer;
     else if (chassis_power_buffer > Power_Limit.turn_limit_low_buffer_threshold)
         Power_Limit.k_buffer_limit = k_buffer * k_buffer * k_buffer;
				 
     Power_Limit.k_cap_limit = constrain(k_cap * Power_Limit.k_cap_capacity_scale_limit, HERO_CAP_SCALE_MIN, HERO_CHASSIS_VALUE_2999_110);
     Power_Limit.k_turn_power_limit = Power_Limit.k_cap_limit * Power_Limit.k_buffer_limit; // 总限制比例=电池容量限制比例*缓冲能量限制比例

    /**----------------------转向功率限制系数计算 end------------------------- */
}

/**
 * @brief 恢复 pid 参数
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
static void Chassis_Restore_PID(Chassis_t *p_chassis)
{
    p_chassis->chassis_PID->length_cal[R_Leg]->kp = p_chassis->pid_init_parament->l0_length_kp;
    p_chassis->chassis_PID->length_cal[L_Leg]->kp = p_chassis->pid_init_parament->l0_length_kp;
    p_chassis->chassis_PID->length_cal[R_Leg]->out_max = p_chassis->pid_init_parament->l0_length_outmax;
    p_chassis->chassis_PID->length_cal[L_Leg]->out_max = p_chassis->pid_init_parament->l0_length_outmax;
    p_chassis->chassis_PID->length_speed_cal[R_Leg]->kp = p_chassis->pid_init_parament->l0_length_speed_kp;
    p_chassis->chassis_PID->length_speed_cal[L_Leg]->kp = p_chassis->pid_init_parament->l0_length_speed_kp;
    p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max = p_chassis->pid_init_parament->l0_length_speed_outmax;
    p_chassis->chassis_PID->length_speed_cal[L_Leg]->out_max = p_chassis->pid_init_parament->l0_length_speed_outmax;
}

/**
 * @brief  清标志位等处理
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
static void Chassis_Clean_Process(Chassis_t *p_chassis)
{
    // 进入Follow/Boss/Cycle模式时，如果上个模式不是这三个，也复位腿长PID参数
    if ((p_chassis->mode == C_Follow        || p_chassis->mode == C_Boss        || p_chassis->mode == C_Cycle) &&
        (p_chassis->last_mode != C_Follow   && p_chassis->last_mode != C_Boss   && p_chassis->last_mode != C_Cycle))
        Chassis_Restore_PID(p_chassis);

    if (p_chassis->mode != C_Rescue)            // 如果不是自救模式，则复位自救模式的标志位
    {
        p_chassis->rescue_info->rescue_state_mac = Reset;

        Balance.Flag->Rescue_Flag = false;
        // 如果自救被打断，恢复默认摆角pid参数
        p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg] = &My_Link_vir_phi0_d1_Pid[R_Leg];
        p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg] = &My_Link_vir_phi0_d1_Pid[L_Leg];
    }

    if (p_chassis->mode != C_Manual_Rescue && p_chassis->mode != C_Rescue)
    {
        p_chassis->Leg_Unit[R_Leg]->force->Tp_rescue = 0;
        p_chassis->Leg_Unit[L_Leg]->force->Tp_rescue = 0;
    }

    if (p_chassis->mode != C_Manual_Rescue)     // 退出手动自救模式时清零F_Manual_Rescue
    {
        p_chassis->Leg_Unit[R_Leg]->force->F_Manual_Rescue = 0;
        p_chassis->Leg_Unit[L_Leg]->force->F_Manual_Rescue = 0;
    }

    if (p_chassis->last_mode == C_JUMP_THEN_KNEE_STRIKE && p_chassis->mode != C_JUMP_THEN_KNEE_STRIKE)
    {
        p_chassis->knee_strike_info->JUMP_THEN_KNEE_STRIKE_Step = JK_IDLE;
        p_chassis->jump_info->jump_step = J_IDLE;
    }

    if (p_chassis->mode != C_KNEE_STRIKE && p_chassis->last_mode == C_KNEE_STRIKE) 
    {
        p_chassis->knee_strike_info->KNEE_STRIKE_step = Knee_IDLE;
        p_chassis->knee_strike_info->Idle_tick = 0;
        p_chassis->knee_strike_info->Stand_High_tick = 0;
        p_chassis->knee_strike_info->RETRACT_tick = 0;
        p_chassis->knee_strike_info->knee_strike_exit_tick = 0;
        Balance.Flag->KNEE_STRIKE_Flag = false;

        Chassis_Restore_PID(p_chassis);
    }

    if (p_chassis->last_mode == C_Jump && p_chassis->mode != C_Jump)
    {
        p_chassis->jump_info->jump_step = J_IDLE;
        // Balance.Flag->Jumping_Flag = false;
        Balance.Flag->Jump_to_slope = false;
        Balance.Flag->Jump_to_land = false;

        Chassis_Restore_PID(p_chassis);
    }

    if(p_chassis->last_mode == C_JUMP_AND_MID && p_chassis->mode != C_JUMP_AND_MID)
    {
        p_chassis->jump_and_mid_info->JUMP_AND_MID_step = JAM_IDLE;
        p_chassis->jump_and_mid_info->JUMP_AND_MID_tick = 0;
        Balance.Flag->JUMP_AND_MID_Flag = false;
        // Middle_Flag不由Clean_Process清除，仅由以下场景清除：
        
        
        
    }

    if (p_chassis->last_mode == C_RTS && p_chassis->mode != C_RTS)
    {
        p_chassis->rts_info->var.rts_step = RTS_IDLE;
        p_chassis->rts_info->var.rising_tick = 0;
        p_chassis->rts_info->var.front_swing_tick = 0;
        p_chassis->rts_info->var.landing_tick = 0;
        p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
        p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;
        Balance.Flag->RTS_Flag = false;

        Chassis_Restore_PID(p_chassis);
    }

    if(p_chassis->last_mode == C_Outpost && p_chassis->mode != C_Outpost)
    {
        
        p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
        p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;
        p_chassis->Leg_Unit[R_Leg]->force->Tp_vir_phi0 = 0;
        p_chassis->Leg_Unit[L_Leg]->force->Tp_vir_phi0 = 0;
    }

    if (p_chassis->mode != C_Sleep)
        p_chassis->damping_delay_cnt = 0;
}

/**
 * @brief  离地检测，在Chassis_Target_Update处理离地
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
static void Chassis_Takeoff_Detect(Chassis_t *p_chassis)
{
    Link_info_t *R_Link_info = p_chassis->Leg_Unit[R_Leg]->Link->info;
    Link_info_t *L_Link_info = p_chassis->Leg_Unit[L_Leg]->Link->info;
    State_info_t *R_Straight_info = p_chassis->Leg_Unit[R_Leg]->Straight->info;
    State_info_t *L_Straight_info = p_chassis->Leg_Unit[L_Leg]->Straight->info;

    Leg_Unit_t *R_leg = p_chassis->Leg_Unit[R_Leg];
    Leg_Unit_t *L_leg = p_chassis->Leg_Unit[L_Leg];

    const float z_body_acc = p_chassis->Posture->info->z_world;

    


    
    
    

    
    
    

    float L_F_support_raw = L_Link_info->force->F_bl_mea * arm_cos_f32(L_Straight_info->thetal) +
                        m_l * (z_body_acc - (HERO_CHASSIS_VALUE_3150_46 - L_Link_info->centroid->centriod_coefficient) * \
                        L_Link_info->length->l0_dot2) * arm_cos_f32(L_Straight_info->thetal);

    float R_F_support_raw = R_Link_info->force->F_bl_mea * arm_cos_f32(R_Straight_info->thetal) +
                        m_l * (z_body_acc - (HERO_CHASSIS_VALUE_3154_46 - R_Link_info->centroid->centriod_coefficient) * \
                        R_Link_info->length->l0_dot2) * arm_cos_f32(R_Straight_info->thetal);

    // DHJ
    // Link_Var->force->F_support = (Link_Var->force->F_sum_mea \
    
    // Link_Var->force->F_support = (Link_Var->force->F_sum_mea \
    

    // Link_Var->force->F_support = (Link_Var->force->F_sum_mea + \
    

    // /* 地面对轮子的法向支持力不能为负；负值只代表估计模型误差。 */
    
    

    L_leg->force->F_support = Lowpass(L_leg->force->F_support, L_F_support_raw, HERO_CHASSIS_VALUE_3170_81);
    R_leg->force->F_support = Lowpass(R_leg->force->F_support, R_F_support_raw, HERO_CHASSIS_VALUE_3171_81);

    // 右腿
    if (p_chassis->Leg_Unit[R_Leg]->force->F_support <= OFF_GROUND_SUPPORT)
        p_chassis->Leg_Unit[R_Leg]->off_ground_cnt++;
    else
        p_chassis->Leg_Unit[R_Leg]->off_ground_cnt = 0;

    if(p_chassis->Leg_Unit[R_Leg]->force->F_support > OFF_GROUND_SUPPORT)
        p_chassis->Leg_Unit[R_Leg]->on_ground_cnt++;
    else
        p_chassis->Leg_Unit[R_Leg]->on_ground_cnt = 0;
				
    if (p_chassis->Leg_Unit[R_Leg]->off_ground_cnt >= OFF_GROUND_TIME_THRESHOLD)
    {
        p_chassis->Leg_Unit[R_Leg]->off_ground = true;
        p_chassis->Leg_Unit[R_Leg]->off_ground_cnt = OFF_GROUND_TIME_THRESHOLD;
        p_chassis->Leg_Unit[R_Leg]->on_ground_cnt = 0;
    }
    else if(p_chassis->Leg_Unit[R_Leg]->on_ground_cnt >= ON_GROUND_TIME_THRESHOLD)
    {
        p_chassis->Leg_Unit[R_Leg]->off_ground = false;
        p_chassis->Leg_Unit[R_Leg]->on_ground_cnt = ON_GROUND_TIME_THRESHOLD;
        p_chassis->Leg_Unit[R_Leg]->off_ground_cnt = 0;
    }
    // 其他维持当前状态

    // 左腿
    if (p_chassis->Leg_Unit[L_Leg]->force->F_support <= OFF_GROUND_SUPPORT)
        p_chassis->Leg_Unit[L_Leg]->off_ground_cnt++;
    else
        p_chassis->Leg_Unit[L_Leg]->off_ground_cnt = 0;

    if(p_chassis->Leg_Unit[L_Leg]->force->F_support > OFF_GROUND_SUPPORT)
        p_chassis->Leg_Unit[L_Leg]->on_ground_cnt++;
    else
        p_chassis->Leg_Unit[L_Leg]->on_ground_cnt = 0;
				
    if (p_chassis->Leg_Unit[L_Leg]->off_ground_cnt >= OFF_GROUND_TIME_THRESHOLD)
    {
        p_chassis->Leg_Unit[L_Leg]->off_ground = true;
        p_chassis->Leg_Unit[L_Leg]->off_ground_cnt = OFF_GROUND_TIME_THRESHOLD;
        p_chassis->Leg_Unit[L_Leg]->on_ground_cnt = 0;
    }
    else if(p_chassis->Leg_Unit[L_Leg]->on_ground_cnt >= ON_GROUND_TIME_THRESHOLD)
    {
        p_chassis->Leg_Unit[L_Leg]->off_ground = false;
        p_chassis->Leg_Unit[L_Leg]->on_ground_cnt = ON_GROUND_TIME_THRESHOLD;
        p_chassis->Leg_Unit[L_Leg]->off_ground_cnt = 0;
    }
    // 其他维持当前状态
}

/**
 * @brief  卡腿检测，在Chassis_Ctrl 处理卡腿
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
static void Chassis_Stuck_Detect(Chassis_t *p_chassis)
{
		bool condition_l = false, condition_r = false;

    // 卡腿条件：速度小于阈值，角度大于阈值，扭矩大于阈值
    // 可以用轮毂电机扭矩检测？
    if(fabs(p_chassis->Leg_Unit[L_Leg]->Straight->info->sd1- p_chassis->target->sd1) < HERO_CHASSIS_VALUE_3235_88)
    {
        condition_l =  fabs(p_chassis->Leg_Unit[L_Leg]->Straight->info->sd1) <  p_chassis->stuck_info->speed_th    &&
                            fabsf(p_chassis->Leg_Unit[L_Leg]->Straight->info->thetal) > p_chassis->stuck_info->theta_th &&
                            fabsf(p_chassis->Leg_Unit[L_Leg]->force->Tp_target) > p_chassis->stuck_info->torque_th;
                        
        condition_r =  fabs(p_chassis->Leg_Unit[R_Leg]->Straight->info->sd1) <  p_chassis->stuck_info->speed_th    &&
                            fabsf(p_chassis->Leg_Unit[R_Leg]->Straight->info->thetal) > p_chassis->stuck_info->theta_th &&
                            fabsf(p_chassis->Leg_Unit[R_Leg]->force->Tp_target) > p_chassis->stuck_info->torque_th;
    }

    if(condition_l) p_chassis->stuck_info->cnt_l++;
    else            p_chassis->stuck_info->cnt_l=0;

    if(condition_r) p_chassis->stuck_info->cnt_r++;
    else            p_chassis->stuck_info->cnt_r=0;

    p_chassis->stuck_info->stuck_l = p_chassis->stuck_info->cnt_l > p_chassis->stuck_info->cnt_max;
    p_chassis->stuck_info->stuck_r = p_chassis->stuck_info->cnt_r > p_chassis->stuck_info->cnt_max;
}

/**
 * @brief  底盘阻尼卸力，不含can发送
 * @param  Chassis_t* p_chassis
 * @retval None
 */
static void Chassis_Damping_Sleep(Chassis_t *p_chassis)
{
    if (Balance.Flag->Chassis_Online_Flag == false)
    {
        p_chassis->Sd->group_sleep(p_chassis->Sd);          
        p_chassis->Wheel->group_sleep(p_chassis->Wheel);    
    }
    else
    {
        if (p_chassis->damping_delay_cnt < DAMPING_DELAY_MAX_CNT)
        {
            Chassis_Stop_Damping(p_chassis);
            p_chassis->damping_delay_cnt++;
        }
        else
        {
            p_chassis->Sd->group_sleep(p_chassis->Sd);
            p_chassis->Wheel->group_sleep(p_chassis->Wheel);
        }
    }
}

/**
 * @brief  底盘离线数据处理
 * @param  Chassis_t* chassis, 底盘
 * @retval None
 */
static void Chassis_Offline_Process(Chassis_t *p_chassis)
{
    /*驱动轮测量值，目标值归零*/
    p_chassis->Wheel->motor[0]->rx_info->motor_angle_last = 0;
    p_chassis->Wheel->motor[0]->rx_info->motor_angle_sum = 0;

    p_chassis->Wheel->motor[1]->rx_info->motor_angle_last = 0;
    p_chassis->Wheel->motor[1]->rx_info->motor_angle_sum = 0;

    p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;                 // 腿长目标值改为初始值
    p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;                 // 腿长目标值改为初始值
    p_chassis->target->yaw_degree = p_chassis->Posture->info->yaw_degree;     // 偏航角目标值等于测量值
    p_chassis->target->roll = 0;
    p_chassis->target->s = 0;
    p_chassis->target->sd1 = 0;
    p_chassis->target->yaw_v_degree = 0;

    XEstimateKF_Clear(&XEstimateKF);
    /*连杆信息清零*/
    p_chassis->Leg_Unit[R_Leg]->Link->info->stator_correction->stator_bias = 0;
    p_chassis->Leg_Unit[R_Leg]->Link->info->stator_correction->stator_angle_last = 0;
    p_chassis->Leg_Unit[L_Leg]->Link->info->stator_correction->stator_bias = 0;
    p_chassis->Leg_Unit[L_Leg]->Link->info->stator_correction->stator_angle_last = 0;

    /*pid控制器清零*/
    pid_clear(p_chassis->chassis_PID->roll_cal[R_Leg]);
    pid_clear(p_chassis->chassis_PID->yaw_imu_speed_cal[R_Leg]);
    pid_clear(p_chassis->chassis_PID->length_cal[R_Leg]);
    pid_clear(p_chassis->chassis_PID->sync_cal[R_Leg]);
    pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
    pid_clear(p_chassis->chassis_PID->vir_phi0_cal[R_Leg]);

    pid_clear(p_chassis->chassis_PID->roll_cal[L_Leg]);
    pid_clear(p_chassis->chassis_PID->yaw_imu_speed_cal[L_Leg]);
    pid_clear(p_chassis->chassis_PID->length_cal[L_Leg]);
    pid_clear(p_chassis->chassis_PID->sync_cal[L_Leg]);
    pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
    pid_clear(p_chassis->chassis_PID->vir_phi0_cal[L_Leg]);

    p_chassis->Leg_Unit[L_Leg]->off_ground_cnt = HERO_CHASSIS_VALUE_3327_50;
    p_chassis->Leg_Unit[R_Leg]->off_ground_cnt = HERO_CHASSIS_VALUE_3328_50;
    p_chassis->Leg_Unit[L_Leg]->on_ground_cnt = HERO_CHASSIS_VALUE_3329_49;
    p_chassis->Leg_Unit[R_Leg]->on_ground_cnt = HERO_CHASSIS_VALUE_3330_49;
    p_chassis->Leg_Unit[L_Leg]->off_ground = false;
    p_chassis->Leg_Unit[R_Leg]->off_ground = false;
    p_chassis->Leg_Unit[L_Leg]->force->F_support = 0.0f;
    p_chassis->Leg_Unit[R_Leg]->force->F_support = 0.0f;

    /*命令状态机清零*/
    // Balance.Flag->Jumping_Flag = false;
    Balance.Flag->Jump_to_slope = false;
    Balance.Flag->Jump_to_land = false;
    Balance.Flag->Chassis_Alignment_Flag = false;
    Balance.Flag->KNEE_STRIKE_Flag = false;
    Balance.Flag->JUMP_THEN_KNEE_STRIKE_Flag = false;
    Balance.Flag->Rescue_Flag = false;
    Balance.Flag->Middle_Flag = false;
    Balance.Flag->base_high_Flag = false;
    Balance.Flag->JUMP_AND_MID_Flag = false;
    p_chassis->jump_info->jump_step = J_IDLE;
    p_chassis->knee_strike_info->KNEE_STRIKE_step = Knee_IDLE;
    p_chassis->jump_and_mid_info->JUMP_AND_MID_step = JAM_IDLE;
    p_chassis->jump_and_mid_info->JUMP_AND_MID_tick = 0;
    p_chassis->knee_strike_info->JUMP_THEN_KNEE_STRIKE_Step = JK_IDLE;
}

#if MIMO_LESO_ENABLE == 1
static void Chassis_LESO_Mode_Update(Chassis_t *p_chassis)
{
     static bool last_enable;

    bool both_contact = !p_chassis->Leg_Unit[R_Leg]->off_ground && !p_chassis->Leg_Unit[L_Leg]->off_ground;
    bool nomal_mode = p_chassis->mode == C_Follow || p_chassis->mode == C_Boss || p_chassis->mode == C_Cycle;
    bool enable = both_contact && nomal_mode;

    /* 从跳跃、离地等状态恢复时重新初始化观测器。 */
    if (enable && !last_enable)
    {
        R_Straight->leso_reset(R_Straight);
        L_Straight->leso_reset(L_Straight);
    }

    R_Straight->leso_disturbance_update_set(R_Straight, enable);
    L_Straight->leso_disturbance_update_set(L_Straight, enable);

    p_chassis->Leg_Unit[R_Leg]->Straight->leso_comp_enable = enable;
    p_chassis->Leg_Unit[L_Leg]->Straight->leso_comp_enable = enable;
    p_chassis->Leg_Unit[R_Leg]->Straight->leso_comp_gain = HERO_CHASSIS_VALUE_3375_60;
    p_chassis->Leg_Unit[L_Leg]->Straight->leso_comp_gain = HERO_CHASSIS_VALUE_3376_60;

    // leso_disturbance_update_set();
    last_enable = enable;
}
#endif

/**
 * @brief  在所有数据更新后，计算关节、驱动轮所需力矩，含部分标志位、特殊模式处理
 * @param  None
 * @retval None
 */
static void Chassis_Torque_Cal(Chassis_t *p_chassis)
{
    Link_t *L_Link = p_chassis->Leg_Unit[L_Leg]->Link;
    Link_t *R_Link = p_chassis->Leg_Unit[R_Leg]->Link;
    Straight_Leg_t *R_Straight = p_chassis->Leg_Unit[R_Leg]->Straight;
    Straight_Leg_t *L_Straight = p_chassis->Leg_Unit[L_Leg]->Straight;

    #if MIMO_LESO_SWITCH == 1
    // MINO LESO补偿
    Chassis_LESO_Mode_Update(p_chassis);
    #endif

    /* 直腿模型 LQR 计算（内部直接使用当前 K 矩阵） */
    R_Straight->LQR_cal(R_Straight);
    L_Straight->LQR_cal(L_Straight);

    Chassis_Tp_target_Cal(p_chassis);  // 求虚拟关节力
    Chassis_Fbl_target_Cal(p_chassis); // 求竖直力
    Chassis_Tw_target_Cal(p_chassis);  // 求轮子目标力矩

    #if MIMO_LESO_ENABLE
    R_Straight->leso_actual_input_update(R_Straight,
        p_chassis->Leg_Unit[R_Leg]->force->Tw_target,
        p_chassis->Leg_Unit[R_Leg]->force->Tp_target);

    L_Straight->leso_actual_input_update(L_Straight,
        p_chassis->Leg_Unit[L_Leg]->force->Tw_target,
        p_chassis->Leg_Unit[L_Leg]->force->Tp_target);
    #endif

    // 正VMC力输入，最终的 Fbl 和 Tp 传入结构体
    R_Link->tar_data_update(R_Link, 
                            p_chassis->Leg_Unit[R_Leg]->force->F_bl_target, 
                            p_chassis->Leg_Unit[R_Leg]->force->Tp_target);
    L_Link->tar_data_update(L_Link, 
                            p_chassis->Leg_Unit[L_Leg]->force->F_bl_target, 
                            p_chassis->Leg_Unit[L_Leg]->force->Tp_target);

    // VMC求关节力矩
    L_Link->torque_cal(L_Link);
    R_Link->torque_cal(R_Link);

    /*-----------------------------------关节电机最终输出 begin--------------------------------*/
    if (p_chassis->mode == C_Rescue && 
        (p_chassis->rescue_info->rescue_state_mac != RetractLegs &&
         p_chassis->rescue_info->rescue_state_mac != Reset))
    {
        p_chassis->Leg_Unit[R_Leg]->force->Sd_F_Torque = R_Link->info->F_Sd_Output_Torque;
        p_chassis->Leg_Unit[R_Leg]->force->Sd_B_Torque = R_Link->info->B_Sd_Output_Torque;
        p_chassis->Leg_Unit[L_Leg]->force->Sd_F_Torque = L_Link->info->F_Sd_Output_Torque;
        p_chassis->Leg_Unit[L_Leg]->force->Sd_B_Torque = L_Link->info->B_Sd_Output_Torque;
    }
    else
    {
        p_chassis->Leg_Unit[R_Leg]->force->Sd_F_Torque = R_Link->info->F_Sd_Output_Torque + \
        FRONT_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[R_Leg]->force->T_Spring_Compensation_Front;
        p_chassis->Leg_Unit[R_Leg]->force->Sd_B_Torque = R_Link->info->B_Sd_Output_Torque +
        BACK_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[R_Leg]->force->T_Spring_Compensation_Back;
        p_chassis->Leg_Unit[L_Leg]->force->Sd_F_Torque = L_Link->info->F_Sd_Output_Torque +
        FRONT_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[L_Leg]->force->T_Spring_Compensation_Front;
        p_chassis->Leg_Unit[L_Leg]->force->Sd_B_Torque = L_Link->info->B_Sd_Output_Torque +
        BACK_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[L_Leg]->force->T_Spring_Compensation_Back;
    }
    /*-----------------------------------关节电机最终输出 end--------------------------------*/
}

/**
 * @brief  由控制层到电机层，将计算出来的扭矩赋给相应电机
 * @param  None
 * @retval None
 */
static void Chassis_Set_Torque(Chassis_t *p_chassis)
{
    p_chassis->Sd->motor[R_F_Sd_M]->tx_info->torque = p_chassis->Leg_Unit[R_Leg]->force->Sd_F_Torque * R_F_ORDER_CORRECT;
    p_chassis->Sd->motor[R_B_Sd_M]->tx_info->torque = p_chassis->Leg_Unit[R_Leg]->force->Sd_B_Torque * R_B_ORDER_CORRECT;
    p_chassis->Sd->motor[L_F_Sd_M]->tx_info->torque = p_chassis->Leg_Unit[L_Leg]->force->Sd_F_Torque * L_F_ORDER_CORRECT;
    p_chassis->Sd->motor[L_B_Sd_M]->tx_info->torque = p_chassis->Leg_Unit[L_Leg]->force->Sd_B_Torque * L_B_ORDER_CORRECT;

    p_chassis->Wheel->motor[R_WHEEL_M]->tx_info->torque = p_chassis->Leg_Unit[R_Leg]->force->Tw_target * R_W_ORDER_CORRECT;
    p_chassis->Wheel->motor[L_WHEEL_M]->tx_info->torque = p_chassis->Leg_Unit[L_Leg]->force->Tw_target * L_W_ORDER_CORRECT;
}

/**
 * @brief  小陀螺模式目标转速计算
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
static void Chassis_Cycle_Target_Process(Chassis_t *p_chassis)
{
    // 高低腿长小陀螺在 Leg_Length_Target_Process
    Chassis_cycle_info_t *cycle = p_chassis->cycle_info;

    /* ------ 根据 cap_e 剩余量线性映射 begin ------ */
    
    float cap_e = cap.info.cap_u * cap.info.cap_u / (HERO_CHASSIS_VALUE_3482_54 * HERO_CHASSIS_VALUE_3482_61);
    cap_e = constrain(cap_e, 0.0f, HERO_CHASSIS_VALUE_3483_36);
    float speed_ratio;
    const float HIGH_THRESHOLD = HERO_CHASSIS_VALUE_3485_34;  
    const float LOW_THRESHOLD = HERO_CHASSIS_VALUE_3486_33;   
    
    if (cap_e >= HIGH_THRESHOLD)
        speed_ratio = HERO_CHASSIS_VALUE_3489_23;     
    else if (cap_e <= LOW_THRESHOLD)
        speed_ratio = 0.0f;     
    else
        speed_ratio = (cap_e - LOW_THRESHOLD) / (HIGH_THRESHOLD - LOW_THRESHOLD);
    
    // 线性插值计算目标转速
    cycle->target_yaw_v_degree = -(cycle->low_cap_constant_speed + 
                                  (cycle->high_cap_constant_speed - cycle->low_cap_constant_speed) * speed_ratio);
    /* ------ 根据 cap_e 剩余量线性映射 end ------ */

    // cycle->target_yaw_v_degree = cycle->high_cap_constant_speed;
}

/**
 * @brief 测试基本控制
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
static void Chassis_Test_Basic_Control(Chassis_t *p_chassis)
{
      // 测试左右腿宏定义
//    #define TEST_RIGHT_LEG
    #define TEST_LEFT_LEG
      // 以下最多只能同时开启一个测试功能，开启前注释掉其他测试功能。请按顺序测试以下功能
    

		#define Test_vir_phi0 
		#define Test_l0       

      Link_t *L_Link = p_chassis->Leg_Unit[L_Leg]->Link;
      Link_t *R_Link = p_chassis->Leg_Unit[R_Leg]->Link;
      #ifdef Test_spring_feedforward
      // 氮气弹簧补偿力已经在data_update处计算
      // Chassis_Spring_Former_Input_Calc(p_chassis);
      #ifdef TEST_RIGHT_LEG
      p_chassis->Leg_Unit[R_Leg]->force->Tp_target = 0;
      p_chassis->Leg_Unit[R_Leg]->force->F_bl_target = p_chassis->Leg_Unit[R_Leg]->force->F_spring_feedforward;
    //   p_chassis->Leg_Unit[R_Leg]->force->Sd_F_Torque = FRONT_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[R_Leg]->force->T_Spring_Compensation_Front;
    //   p_chassis->Leg_Unit[R_Leg]->force->Sd_B_Torque = BACK_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[R_Leg]->force->T_Spring_Compensation_Back;
      #endif
      #ifdef TEST_LEFT_LEG
      p_chassis->Leg_Unit[L_Leg]->force->Tp_target = 0;
      p_chassis->Leg_Unit[L_Leg]->force->F_bl_target = p_chassis->Leg_Unit[L_Leg]->force->F_spring_feedforward;
    //   p_chassis->Leg_Unit[L_Leg]->force->Sd_F_Torque = FRONT_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[L_Leg]->force->T_Spring_Compensation_Front;
    //   p_chassis->Leg_Unit[L_Leg]->force->Sd_B_Torque = BACK_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[L_Leg]->force->T_Spring_Compensation_Back;
      #endif
      #endif

      #ifdef Test_Leg_Gravity_feedforward
      // 腿部重力扭矩补偿
      Chassis_Cal_Leg_Gravity_Torque(p_chassis);
      #ifdef TEST_RIGHT_LEG
      p_chassis->Leg_Unit[R_Leg]->force->Tp_target = LEG_GRAVITY_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[R_Leg]->force->Leg_Gravity_Torque;
      /*腿部竖直力前馈*/
      
      p_chassis->Leg_Unit[R_Leg]->force->F_bl_target = p_chassis->Leg_Unit[R_Leg]->force->F_spring_feedforward;
      #endif
      #ifdef TEST_LEFT_LEG
      p_chassis->Leg_Unit[L_Leg]->force->Tp_target = LEG_GRAVITY_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[L_Leg]->force->Leg_Gravity_Torque;
      
      p_chassis->Leg_Unit[L_Leg]->force->F_bl_target = p_chassis->Leg_Unit[L_Leg]->force->F_spring_feedforward;
      #endif
      #endif

      #ifdef Test_vir_phi0
      #ifdef TEST_RIGHT_LEG
      p_chassis->target->vir_phi0_r += p_chassis->rc_input->ch2_now / HERO_CHASSIS_VALUE_3556_71 * TIME_STEP;
      p_chassis->target->vir_phi0_r = constrain(p_chassis->target->vir_phi0_r, angle2rad(-HERO_CHASSIS_VALUE_3557_91), angle2rad(HERO_CHASSIS_VALUE_3557_106));
      #endif
      #ifdef TEST_LEFT_LEG
      p_chassis->target->vir_phi0_l += p_chassis->rc_input->ch2_now / HERO_CHASSIS_VALUE_3560_71 * TIME_STEP;
      p_chassis->target->vir_phi0_l = constrain(p_chassis->target->vir_phi0_l, angle2rad(-HERO_CHASSIS_VALUE_3561_91), angle2rad(HERO_CHASSIS_VALUE_3561_106));
      #endif

      Chassis_Leg_vir_phi0_Cal(p_chassis); 
      #ifdef TEST_RIGHT_LEG
      p_chassis->Leg_Unit[R_Leg]->force->Tp_target = p_chassis->Leg_Unit[R_Leg]->force->Tp_vir_phi0;
      p_chassis->Leg_Unit[R_Leg]->force->F_bl_target = p_chassis->Leg_Unit[R_Leg]->force->F_spring_feedforward;
      #endif
      #ifdef TEST_LEFT_LEG
      p_chassis->Leg_Unit[L_Leg]->force->Tp_target = p_chassis->Leg_Unit[L_Leg]->force->Tp_vir_phi0;
      p_chassis->Leg_Unit[L_Leg]->force->F_bl_target = p_chassis->Leg_Unit[L_Leg]->force->F_spring_feedforward;
      #endif
      #endif

      #ifdef Test_l0
      #ifdef TEST_RIGHT_LEG
      p_chassis->target->leg_length_r += p_chassis->rc_input->ch1_now / HERO_CHASSIS_VALUE_3577_73 * TIME_STEP * HERO_CHASSIS_VALUE_3577_93;
      #endif
      #ifdef TEST_LEFT_LEG
      p_chassis->target->leg_length_l += p_chassis->rc_input->ch1_now / HERO_CHASSIS_VALUE_3580_73 * TIME_STEP * HERO_CHASSIS_VALUE_3580_93;
      #endif
      /*腿长控制力计算*/
      Chassis_Leg_Length_Strength_Cal(p_chassis);
      #ifdef TEST_RIGHT_LEG
      p_chassis->Leg_Unit[R_Leg]->force->F_bl_target =      p_chassis->Leg_Unit[R_Leg]->force->F - \
                                                            (R_Link->info->centroid->centriod_coefficient * m_l) * g * cos(R_Link->info->angle->vir_phi0) +
                                                            p_chassis->Leg_Unit[R_Leg]->force->F_spring_feedforward;
      // p_chassis->Leg_Unit[R_Leg]->force->F_bl_target =      p_chassis->Leg_Unit[R_Leg]->force->F;
      #endif
      #ifdef TEST_LEFT_LEG
      p_chassis->Leg_Unit[L_Leg]->force->F_bl_target =      p_chassis->Leg_Unit[L_Leg]->force->F - \
                                                            (L_Link->info->centroid->centriod_coefficient * m_l) * g * cos(L_Link->info->angle->vir_phi0) +
                                                            p_chassis->Leg_Unit[L_Leg]->force->F_spring_feedforward;
      // p_chassis->Leg_Unit[L_Leg]->force->F_bl_target =      p_chassis->Leg_Unit[L_Leg]->force->F;
      #endif
      #endif

      #ifdef TEST_RIGHT_LEG
      /*建模的Tp方向是顺时针，VMC是逆时针，所以从建模--->VMC要加个负号*/
      R_Link->tar_data_update(R_Link, p_chassis->Leg_Unit[R_Leg]->force->F_bl_target, p_chassis->Leg_Unit[R_Leg]->force->Tp_target);
      /*VMC转换为关节力矩,输出到Link结构体的 F_Sd_Output_Torque，B_Sd_Output_Torque*/
      R_Link->torque_cal(R_Link);
      #endif

      #ifdef TEST_LEFT_LEG
      L_Link->tar_data_update(L_Link, p_chassis->Leg_Unit[L_Leg]->force->F_bl_target, p_chassis->Leg_Unit[L_Leg]->force->Tp_target);
      L_Link->torque_cal(L_Link);
      #endif

      /*赋值到chassis目标力矩结构体*/
    //   #ifndef Test_spring_feedforward
      #ifdef TEST_RIGHT_LEG
      p_chassis->Leg_Unit[R_Leg]->force->Sd_F_Torque =      R_Link->info->F_Sd_Output_Torque + \
                                                            FRONT_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[R_Leg]->force->T_Spring_Compensation_Front;
      p_chassis->Leg_Unit[R_Leg]->force->Sd_B_Torque =      R_Link->info->B_Sd_Output_Torque + \
                                                            BACK_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[R_Leg]->force->T_Spring_Compensation_Back;
      #endif
      #ifdef TEST_LEFT_LEG
      p_chassis->Leg_Unit[L_Leg]->force->Sd_F_Torque =      L_Link->info->F_Sd_Output_Torque + \
                                                            FRONT_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[L_Leg]->force->T_Spring_Compensation_Front;
      p_chassis->Leg_Unit[L_Leg]->force->Sd_B_Torque =      L_Link->info->B_Sd_Output_Torque + \
                                                            BACK_SPRING_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[L_Leg]->force->T_Spring_Compensation_Back;
      #endif
    //   #endif

    // 腿长，force->F，腿速，腿角速 写入日志
    // #ifdef TEST_LEFT_LEG
    
    
    //     RP_LOG_INFO("Leg_Length: %f, Force: %f, Leg_Speed: %f, Angle_Speed: %f",
    //     p_chassis->chassis_PID->length_cal[L_Leg]->measure,\
    //     // p_chassis->chassis_PID->length_speed_cal[L_Leg]->out,
    //     p_chassis->Leg_Unit[L_Leg]->force->F_bl_target, 
    
    
    // #endif

    // #ifdef TEST_RIGHT_LEG
    
    
    //     RP_LOG_INFO("Leg_Length: %f, Force: %f, Leg_Speed: %f, Angle_Speed: %f",
    //     p_chassis->chassis_PID->length_cal[R_Leg]->measure,\
    //     p_chassis->Leg_Unit[R_Leg]->force->F_bl_target, 
    
    
    // #endif
}

/**
 * @brief 自救状态机
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
static void Chassis_Rescue_State_Process(Chassis_t *p_chassis)
{
    uint32_t elapsed_ms;
    uint8_t by_timeout;

    float theta_R_degree = p_chassis->Leg_Unit[R_Leg]->Straight->info->thetal / Degree_to_rad;
    float theta_L_degree = p_chassis->Leg_Unit[L_Leg]->Straight->info->thetal / Degree_to_rad;
    Chassis_Rescue_info_t *rescue_info = p_chassis->rescue_info;
    Chassis_Posture_info_t *posture_info = p_chassis->Posture->info;
    Chassis_Rescue_config_t *rescue_config = &rescue_info->rescue_config;
    Link_t *R_Link = p_chassis->Leg_Unit[R_Leg]->Link;
    Link_t *L_Link = p_chassis->Leg_Unit[L_Leg]->Link;
    float R_Leg_length = R_Link->info->length->l0;
    float L_Leg_length = L_Link->info->length->l0;
    float pitch_degree = posture_info->pitch_degree;
    float roll_degree = posture_info->roll_degree;

    switch (rescue_info->rescue_state_mac)
    {
    case ForwardFlip_and_L_Rollover:
        // 换pid参数，换之前清积分
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
        p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg] = &ForwardFlip_vir_phi0_d1_Pid[R_Leg];
        p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg] = &ForwardFlip_vir_phi0_d1_Pid[L_Leg];
        p_chassis->target->vir_phi0d1_r_degree = rescue_config->phi0ForwardFlipSpeed;
        p_chassis->target->vir_phi0d1_l_degree = 0;

        elapsed_ms = HAL_GetTick() - rescue_info->stateMacineTimelineTick;
        by_timeout = (elapsed_ms >= rescue_config->RolloverTimeoutPeriod);

            // 超时         // roll到位了,比一个负数大说明没那么负，也就是比较正
        if (by_timeout ||   (roll_degree > rescue_config->rollLeftRolloverThreshold))
        {
            rescue_info->stateMacineTimelineTick = HAL_GetTick();
            rescue_info->rescue_state_mac = ForwardFlip;
        }
        break;

    case ForwardFlip_and_R_Rollover:
        // 换pid参数，换之前清积分
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
        p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg] = &ForwardFlip_vir_phi0_d1_Pid[R_Leg];
        p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg] = &ForwardFlip_vir_phi0_d1_Pid[L_Leg];
        p_chassis->target->vir_phi0d1_r_degree = 0;
        p_chassis->target->vir_phi0d1_l_degree = rescue_config->phi0ForwardFlipSpeed;

        elapsed_ms = HAL_GetTick() - rescue_info->stateMacineTimelineTick;
        by_timeout = (elapsed_ms >= rescue_config->RolloverTimeoutPeriod);

        // 超时             // roll到位了,比一个正数小说明没那么正，也就是比较小
        if (by_timeout ||   (roll_degree < rescue_config->rollRightRolloverThreshold))
        {
            rescue_info->stateMacineTimelineTick = HAL_GetTick();
            rescue_info->rescue_state_mac = ForwardFlip;
        }
        break;

    case BackwardFlip_and_L_Rollover:
    case L_Rollover:
        // 后翻且左侧翻时，左腿后摆
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
        p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg] = &PRNormalBackwardLeg_vir_phi0_d1_Pid[R_Leg];
        p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg] = &PRNormalBackwardLeg_vir_phi0_d1_Pid[L_Leg];
        p_chassis->target->vir_phi0d1_r_degree = rescue_config->phi0BackwardFlipSpeed;
        p_chassis->target->vir_phi0d1_l_degree = 0;

        elapsed_ms = HAL_GetTick() - rescue_info->stateMacineTimelineTick;
        by_timeout = (elapsed_ms >= rescue_config->RolloverTimeoutPeriod);

        // 超时             // roll到位了, 比一个负数大说明没那么负，也就是比较正
        if (by_timeout ||   (roll_degree > rescue_config->rollLeftRolloverThreshold))
        {
            rescue_info->stateMacineTimelineTick = HAL_GetTick();
            rescue_info->rescue_state_mac = BackwardFlip;
        }
        break;

    case BackwardFlip_and_R_Rollover:
    case R_Rollover:
        // 后翻且右侧翻时，右腿后摆
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
        p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg] = &PRNormalBackwardLeg_vir_phi0_d1_Pid[R_Leg];
        p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg] = &PRNormalBackwardLeg_vir_phi0_d1_Pid[L_Leg];
        p_chassis->target->vir_phi0d1_r_degree = 0;
        p_chassis->target->vir_phi0d1_l_degree = rescue_config->phi0BackwardFlipSpeed;

        elapsed_ms = HAL_GetTick() - rescue_info->stateMacineTimelineTick;
        by_timeout = (elapsed_ms >= rescue_config->RolloverTimeoutPeriod);

        // 超时             // roll到位了,比一个正数小说明正了
        if (by_timeout ||   (roll_degree < rescue_config->rollRightRolloverThreshold))
        {
            rescue_info->stateMacineTimelineTick = HAL_GetTick();
            rescue_info->rescue_state_mac = BackwardFlip;
        }
        break;

    case ForwardFlip:
        // 换pid参数，换之前清积分
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
        p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg] = &ForwardFlip_vir_phi0_d1_Pid[R_Leg];
        p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg] = &ForwardFlip_vir_phi0_d1_Pid[L_Leg];

        if (roll_degree > rescue_config->rollRightRolloverThreshold)
            p_chassis->target->vir_phi0d1_r_degree = 0;
        else
            p_chassis->target->vir_phi0d1_r_degree = rescue_config->phi0ForwardFlipSpeed;

        if (roll_degree < rescue_config->rollLeftRolloverThreshold)
            p_chassis->target->vir_phi0d1_l_degree = 0;
        else
            p_chassis->target->vir_phi0d1_l_degree = rescue_config->phi0ForwardFlipSpeed;

        elapsed_ms = HAL_GetTick() - rescue_info->stateMacineTimelineTick;
        by_timeout = (elapsed_ms >= rescue_config->ForwardFlipTimeoutPeriod);
        
        // 超时             // abs(pitch_degree)在一个范围内，说明pitch正常了
        if (by_timeout ||   (fabsf(pitch_degree) < rescue_config->pitchNormalThreshold))
        {
            rescue_info->stateMacineTimelineTick = HAL_GetTick();
            rescue_info->rescue_state_mac = PRNormalBackwardLeg;
        }
        break;

    case BackwardFlip:
        // 后翻时，双腿后摆直到机身回正
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
        p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg] = &BackwardFlip_vir_phi0_d1_Pid[R_Leg];
        p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg] = &BackwardFlip_vir_phi0_d1_Pid[L_Leg];

        if (roll_degree > rescue_config->rollRightRolloverThreshold)
            p_chassis->target->vir_phi0d1_r_degree = 0;
        else
            p_chassis->target->vir_phi0d1_r_degree = rescue_config->phi0BackwardFlipSpeed;

        if (roll_degree < rescue_config->rollLeftRolloverThreshold)
            p_chassis->target->vir_phi0d1_l_degree = 0;
        else
            p_chassis->target->vir_phi0d1_l_degree = rescue_config->phi0BackwardFlipSpeed;

        elapsed_ms = HAL_GetTick() - rescue_info->stateMacineTimelineTick;
        by_timeout = (elapsed_ms >= rescue_config->BackwardFlipTimeoutPeriod);

        // 超时             // abs(pitch_degree)在一个范围内，说明pitch正常了
        if (by_timeout ||   (fabsf(pitch_degree) < rescue_config->pitchNormalThreshold))
        {
            rescue_info->stateMacineTimelineTick = HAL_GetTick();
            rescue_info->rescue_state_mac = PRNormalBackwardLeg;
        }
        break;

    case PRNormalBackwardLeg:
        // Rescue_Check里已经设置时间戳
        // 动作：
        // 设置目标速度
        // gimbal.mode=MEC;
        // 换pid参数，换之前清积分
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);

        p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg] = &PRNormalBackwardLeg_vir_phi0_d1_Pid[R_Leg];
        p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg] = &PRNormalBackwardLeg_vir_phi0_d1_Pid[L_Leg];
					
        p_chassis->target->vir_phi0d1_r_degree = rescue_config->phi0PRNormalBackwardSpeed;
        p_chassis->target->vir_phi0d1_l_degree = rescue_config->phi0PRNormalBackwardSpeed;

        
        if (theta_R_degree > 0 && theta_R_degree < rescue_config->thetaBackwardRetractLegThreshold)
            p_chassis->target->vir_phi0d1_r_degree = 0;
        else
            p_chassis->target->vir_phi0d1_r_degree = rescue_config->phi0PRNormalBackwardSpeed;

        if (theta_L_degree > 0 && theta_L_degree < rescue_config->thetaBackwardRetractLegThreshold)
            p_chassis->target->vir_phi0d1_l_degree = 0;
        else
            p_chassis->target->vir_phi0d1_l_degree = rescue_config->phi0PRNormalBackwardSpeed;

        elapsed_ms = HAL_GetTick() - rescue_info->stateMacineTimelineTick;
        by_timeout = (elapsed_ms >= rescue_config->PRNormalBackwardLegTimeoutPeriod);

        // 事件：两条腿都到位了或超时才进入下一状态
        if (by_timeout ||
            (theta_R_degree > 0 && theta_R_degree < rescue_config->thetaBackwardRetractLegThreshold &&
             theta_L_degree > 0 && theta_L_degree < rescue_config->thetaBackwardRetractLegThreshold))
        {
            p_chassis->target->vir_phi0d1_r_degree = 0;
            p_chassis->target->vir_phi0d1_l_degree = 0;
            p_chassis->target->leg_length_l = MIN_LEG_LENGTH;
            p_chassis->target->leg_length_r = MIN_LEG_LENGTH;

            rescue_info->stateMacineTimelineTick = HAL_GetTick();
            rescue_info->rescue_state_mac = CorrectGimbalDirection;

        }
        break;

    case CorrectGimbalDirection: {
        elapsed_ms = HAL_GetTick() - rescue_info->stateMacineTimelineTick;
        by_timeout = (elapsed_ms >= rescue_config->CorrectGimbalDirectionTimeoutPeriod);

        if (by_timeout || gimbal.gimbal_reset_state == DEV_RESET_OK)
        {
            rescue_info->stateMacineTimelineTick = HAL_GetTick();
            rescue_info->rescue_state_mac = RetractLegs;
        }
    }
    break;

    case RetractLegs:
        p_chassis->target->leg_length_l = MIN_LEG_LENGTH;
        p_chassis->target->leg_length_r = MIN_LEG_LENGTH;
				
				p_chassis->chassis_PID->length_cal[R_Leg]->kp = HERO_CHASSIS_VALUE_3872_53;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = HERO_CHASSIS_VALUE_3873_57;
				
        // 换回默认摆角pid参数，虽然也用不到
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
        p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg] = &My_Link_vir_phi0_d1_Pid[R_Leg];
        p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg] = &My_Link_vir_phi0_d1_Pid[L_Leg];
        // gimbal.mode=MEC; //云台会判断是否在自救、自救步骤来控制归正
        elapsed_ms = HAL_GetTick() - rescue_info->stateMacineTimelineTick;
        by_timeout = (elapsed_ms >= rescue_config->RetractLegsTimeoutPeriod);

        // 超时     // 腿收的差不多了
        if (by_timeout ||
             (fabsf(R_Leg_length - p_chassis->target->leg_length_r) < rescue_config->retractLegLengthTolerance &&
             fabsf(L_Leg_length - p_chassis->target->leg_length_l) < rescue_config->retractLegLengthTolerance))
        {
            p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
            p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;

            rescue_info->stateMacineTimelineTick = HAL_GetTick();
            rescue_info->rescue_state_mac = Reset;
        }
        break;

    case Reset:
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
        pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
        p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
        p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;
        p_chassis->Leg_Unit[R_Leg]->force->Tp_rescue = 0;
        p_chassis->Leg_Unit[L_Leg]->force->Tp_rescue = 0;
				Chassis_Restore_PID(p_chassis);
				
        rescue_info->stateMacineTimelineTick = HAL_GetTick();
        Balance.Flag->Rescue_Flag = false;      // 结束自救     // JSJ：加入腿长判断？
        break;

    default:
        break;
    }

    // 自救过程对腿长力 Fbl_target 的处理在 Chassis_Leg_Fbl_Cal 函数
    //  计算 Tp 输出
    if (rescue_info->rescue_state_mac != RetractLegs && rescue_info->rescue_state_mac != Reset)
    {
        Chassis_Leg_vir_phi0_d1_Cal(p_chassis);
        p_chassis->Leg_Unit[R_Leg]->force->Tp_rescue = p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]->out;
        p_chassis->Leg_Unit[L_Leg]->force->Tp_rescue = p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]->out;
    }
    else
    {
        p_chassis->Leg_Unit[R_Leg]->force->Tp_rescue = 0;
        p_chassis->Leg_Unit[L_Leg]->force->Tp_rescue = 0;
    }
}
















static void Chassis_Manual_Rescue_Process(Chassis_t *p_chassis)
{
    Manual_Rescue_Config_t *config = &p_chassis->manual_rescue_info->config;
    Manual_Rescue_Var_t *var = &p_chassis->manual_rescue_info->var;

    
    pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
    pid_clear(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
    p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg] = &Manual_Rescue_vir_phi0_d1_Pid[R_Leg];
    p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg] = &Manual_Rescue_vir_phi0_d1_Pid[L_Leg];

    
    float target_phi0d1_r = 0; // 右腿目标速度
    float target_phi0d1_l = 0; // 左腿目标速度

    // F: 左腿顺时针(负), D: 左腿逆时针(正)
    if (rc_sensor.info->F.value == true)
        target_phi0d1_r = -config->phi0d1_speed_abs;
    else if (rc_sensor.info->D.value == true)
        target_phi0d1_r = config->phi0d1_speed_abs;

    // A: 右腿顺时针(负), S: 右腿逆时针(正)
    if (rc_sensor.info->A.value == true)
        target_phi0d1_l = -config->phi0d1_speed_abs;
    else if (rc_sensor.info->S.value == true)
        target_phi0d1_l = config->phi0d1_speed_abs;

    // 设置目标速度
    p_chassis->target->vir_phi0d1_r_degree = target_phi0d1_r;
    p_chassis->target->vir_phi0d1_l_degree = target_phi0d1_l;

    
    p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]->target = target_phi0d1_r;
    p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]->measure = p_chassis->Leg_Unit[R_Leg]->Link->info->angle->vir_phi0_d1_degree;

    p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]->target = target_phi0d1_l;
    p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]->measure = p_chassis->Leg_Unit[L_Leg]->Link->info->angle->vir_phi0_d1_degree;

    pid_err_cal(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
    pid_err_cal(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
    single_pid_ctrl(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
    single_pid_ctrl(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);

    
    p_chassis->Leg_Unit[R_Leg]->force->Tp_rescue = p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]->out;
    p_chassis->Leg_Unit[L_Leg]->force->Tp_rescue = p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]->out;

    
    // Q/W: 左腿伸/收腿(增加/减小目标力), R/E: 右腿伸/收腿(增加/减小目标力)
    // 左腿
    if (rc_sensor.info->Q.value == true)
        var->F_target_l += config->F_change_speed * HERO_CHASSIS_VALUE_3995_53;
    else if (rc_sensor.info->W.value == true)
        var->F_target_l -= config->F_change_speed * HERO_CHASSIS_VALUE_3997_53;
    // 右腿
    if (rc_sensor.info->R.value == true)
        var->F_target_r += config->F_change_speed * HERO_CHASSIS_VALUE_4000_53;
    else if (rc_sensor.info->E.value == true)
        var->F_target_r -= config->F_change_speed * HERO_CHASSIS_VALUE_4002_53;

    // 限幅
    var->F_target_l = constrain(var->F_target_l, config->F_min, config->F_max);
    var->F_target_r = constrain(var->F_target_r, config->F_min, config->F_max);

    
    p_chassis->Leg_Unit[R_Leg]->force->F_Manual_Rescue = var->F_target_r;
    p_chassis->Leg_Unit[L_Leg]->force->F_Manual_Rescue = var->F_target_l;
}

/**
 * @brief 前哨站模式处理函数
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
static void Chassis_Outpost_Process(Chassis_t *p_chassis)
{
    // 前哨站模式，腿长和腿角固定
    #define OUTPOST_LEG_LENGTH HERO_OUTPOST_LEG_LENGTH
    #define OUTPOST_VIR_PHI0 HERO_OUTPOST_VIR_PHI0

    p_chassis->target->leg_length_l = OUTPOST_LEG_LENGTH;
    p_chassis->target->leg_length_r = OUTPOST_LEG_LENGTH;
    p_chassis->target->vir_phi0_l = OUTPOST_VIR_PHI0;
    p_chassis->target->vir_phi0_r = OUTPOST_VIR_PHI0;

    Chassis_Leg_vir_phi0_Cal(p_chassis); 
}


/**
 * @brief 跳跃目标处理函数
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
uint8_t both_onground_tick = 0;
static void Chassis_Jump_Target_Process(Chassis_t *p_chassis)
{
    #define PRE_LANDING_RISING_SPEED   HERO_CHASSIS_VALUE_4041_40   // m/s，伸腿准备阶段上升速度
    #define LANDING_LOWERING_SPEED     HERO_CHASSIS_VALUE_4042_40   // m/s，落地缓冲阶段下降速度

    Chassis_Jump_t *jump_info = p_chassis->jump_info;
    Link_t *R_Link = p_chassis->Leg_Unit[R_Leg]->Link;
    Link_t *L_Link = p_chassis->Leg_Unit[L_Leg]->Link;
    jump_info->r_offground = p_chassis->Leg_Unit[R_Leg]->off_ground;
    jump_info->l_offground = p_chassis->Leg_Unit[L_Leg]->off_ground;

    jump_info->l0_average = 0.5f * (R_Link->info->length->l0 + L_Link->info->length->l0);
    jump_info->auto_jump_distance = fused_distance;
    // jump_info->auto_jump_speed = my_abs(fused_speed);
    jump_info->auto_jump_speed = 0.5f * (p_chassis->Leg_Unit[R_Leg]->Straight->info->sd1 + p_chassis->Leg_Unit[L_Leg]->Straight->info->sd1);
    jump_info->auto_jump_speed = fabs(jump_info->auto_jump_speed);

    // 跳跃状态 和 左右腿支持力
    // p_chassis->Leg_Unit[R_Leg]->force->F_support
    // RP_LOG_INFO("jump_step: %d, r_offground: %d, l_offground: %d, r_support: %f, l_support: %f",
    //             jump_info->jump_step, jump_info->r_offground, jump_info->l_offground,
    //             p_chassis->Leg_Unit[R_Leg]->force->F_support, p_chassis->Leg_Unit[L_Leg]->force->F_support);

    
    static uint8_t log_cnt = 0;
    if (log_cnt++ >= HERO_CHASSIS_VALUE_4064_22)
    {
        log_cnt = 0;
        
        RP_LOG_INFO("jump_step: %d, distance: %.3f, speed: %.3f, start_distance: %.3f",
                    jump_info->jump_step, jump_info->auto_jump_distance, jump_info->auto_jump_speed,
                    jump_info->auto_jump_distance_start_th);
    }
    

    switch (jump_info->jump_step)
    {
    case J_IDLE:
        // 动作
        jump_info->IDLE_length_kp           = p_chassis->chassis_PID->length_cal[R_Leg]->kp;
        jump_info->IDLE_length_speed_kp     = p_chassis->chassis_PID->length_speed_cal[R_Leg]->kp;
        jump_info->IDLE_length_outmax       = p_chassis->chassis_PID->length_cal[R_Leg]->out_max;
        jump_info->IDLE_length_speed_outmax = p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max;

        jump_info->AUTO_EXIT_tick   = 0;
        jump_info->COMPRESS_tick    = 0;
        jump_info->EXTEND_tick      = 0;
        jump_info->RETRACT_tick     = 0;
        jump_info->PRE_LANDING_tick = 0;
        jump_info->LANDING_tick     = 0;

        if(Balance.Flag->Chassis_Alignment_Flag == false)
        {
            if (jump_info->auto_jump_enable == true)
                jump_info->jump_step = J_AUTO_CHECK;
            else
                jump_info->jump_step = J_COMPRESS;
        }
        

        break;

    case J_AUTO_CHECK:
        





        p_chassis->target->leg_length_l = MIN_LEG_LENGTH + HERO_CHASSIS_VALUE_4108_60;
        p_chassis->target->leg_length_r = MIN_LEG_LENGTH + HERO_CHASSIS_VALUE_4109_60 ;

        
        float compress_time, auto_jump_time, jump_window, min_jump_speed;
        if(Balance.Flag->Jump_to_land == 1)             // 跳中高
        {
            compress_time = HERO_CHASSIS_VALUE_4115_29;
            auto_jump_time = HERO_CHASSIS_VALUE_4116_30;
            jump_window = HERO_CHASSIS_VALUE_4117_27;
            min_jump_speed = HERO_CHASSIS_VALUE_4118_30;
        }
        else if(Balance.Flag->Jump_to_slope == 1)       // 反飞坡
        {
            compress_time = HERO_CHASSIS_VALUE_4122_29;
            auto_jump_time = HERO_CHASSIS_VALUE_4123_30;
            jump_window = HERO_CHASSIS_VALUE_4124_27;
            min_jump_speed = HERO_CHASSIS_VALUE_4125_30;
        }
        else
        {
            compress_time = HERO_CHASSIS_VALUE_4129_29;
            auto_jump_time = HERO_CHASSIS_VALUE_4130_30;
            jump_window = HERO_CHASSIS_VALUE_4131_27;
            min_jump_speed = HERO_CHASSIS_VALUE_4132_30;
        }

        float d_center = jump_info->auto_jump_speed * (auto_jump_time + compress_time);   

        jump_info->auto_jump_distance_start_th = d_center + jump_window;
        jump_info->auto_jump_distance_end_th   = d_center - jump_window;

        // 防止太近才跳
        
        

        
        jump_info->auto_jump_distance_start_th = constrain(jump_info->auto_jump_distance_start_th, HERO_CHASSIS_VALUE_4145_100, HERO_CHASSIS_VALUE_4145_107);
        jump_info->auto_jump_distance_end_th   = constrain(jump_info->auto_jump_distance_end_th,   HERO_CHASSIS_VALUE_4146_100, HERO_CHASSIS_VALUE_4146_107);
        jump_info->auto_jump_distance_exit_th = jump_info->auto_jump_distance_end_th - HERO_CHASSIS_VALUE_4147_88;

        if (jump_info->auto_jump_distance < jump_info->auto_jump_distance_exit_th)
            jump_info->jump_step = J_AUTO_EXIT;
        else if ((jump_info->auto_jump_speed >= min_jump_speed) &&
                (jump_info->auto_jump_distance <= jump_info->auto_jump_distance_start_th) &&
                (jump_info->auto_jump_distance >= jump_info->auto_jump_distance_end_th))
        //    jump_info->jump_step = J_COMPRESS;
//        jump_info->jump_step = J_AUTO_EXIT;      // 测试 Check K矩阵
					jump_info->jump_step = J_EXTEND;
        else
            jump_info->jump_step = J_AUTO_CHECK;

        break;

    case J_AUTO_EXIT:
        









        jump_info->AUTO_EXIT_tick ++;

        
        // if (p_chassis.mode == C_Jump && p_chassis.jump_state == J_AUTO_EXIT)
        

        p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
        p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;

        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_info->IDLE_length_kp;
        p_chassis->chassis_PID->length_speed_cal[R_Leg]->kp = jump_info->IDLE_length_speed_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_info->IDLE_length_kp;
        p_chassis->chassis_PID->length_speed_cal[L_Leg]->kp = jump_info->IDLE_length_speed_kp;
        p_chassis->chassis_PID->length_cal[R_Leg]->out_max = jump_info->IDLE_length_outmax;
        p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max = jump_info->IDLE_length_speed_outmax;
        p_chassis->chassis_PID->length_cal[L_Leg]->out_max = jump_info->IDLE_length_outmax;
        p_chassis->chassis_PID->length_speed_cal[L_Leg]->out_max = jump_info->IDLE_length_speed_outmax;

        if(jump_info->AUTO_EXIT_tick >= jump_info->Max_AUTO_EXIT_tick)
        {
            jump_info->jump_step = J_IDLE;
            // Balance.Flag->Jumping_Flag = false;         // 结束跳跃
            Balance.Flag->Jump_to_slope = false;
            Balance.Flag->Jump_to_land = false;

            p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_info->IDLE_length_kp;
            p_chassis->chassis_PID->length_speed_cal[R_Leg]->kp = jump_info->IDLE_length_speed_kp;
            p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_info->IDLE_length_kp;
            p_chassis->chassis_PID->length_speed_cal[L_Leg]->kp = jump_info->IDLE_length_speed_kp;
            p_chassis->chassis_PID->length_cal[R_Leg]->out_max = jump_info->IDLE_length_outmax;
            p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max = jump_info->IDLE_length_speed_outmax;
            p_chassis->chassis_PID->length_cal[L_Leg]->out_max = jump_info->IDLE_length_outmax;
            p_chassis->chassis_PID->length_speed_cal[L_Leg]->out_max = jump_info->IDLE_length_speed_outmax;
        }
        break;

    case J_COMPRESS: // 收腿
        // 动作
        jump_info->COMPRESS_tick++;
        p_chassis->target->leg_length_l = MIN_LEG_LENGTH;
        p_chassis->target->leg_length_r = MIN_LEG_LENGTH;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_info->COMPRESS_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_info->COMPRESS_length_kp;

        // 事件     // 实测平均腿长 - （初始腿长 + 容忍范围 ）
        if ((jump_info->l0_average - (jump_info->J_COMPRESS_length_target + jump_info->Minimum_l0_range) < 0) ||
            jump_info->COMPRESS_tick >= jump_info->Max_COMPRESS_tick)
            jump_info->jump_step = J_EXTEND;

        break;

    case J_EXTEND: // 跳
        // 动作
        jump_info->EXTEND_tick++;
        p_chassis->target->leg_length_l = MAX_LEG_LENGTH;
        p_chassis->target->leg_length_r = MAX_LEG_LENGTH;
        // p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_info->EXTEND_length_kp;
        // p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_info->EXTEND_length_kp;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_info->EXTEND_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = HERO_CHASSIS_VALUE_4232_57;

        // 事件
        // 离地检测效果不是很好，所以基本靠定时退出
        if ((jump_info->r_offground == true && jump_info->l_offground == true) || \
            jump_info->EXTEND_tick >= jump_info->Max_EXTEND_tick || \
            (jump_info->l0_average >= MAX_LEG_LENGTH - jump_info->Max_l0_range))
            jump_info->jump_step = J_RETRACT;

        break;

    case J_RETRACT: // 收腿滞空
        // 动作
        jump_info->RETRACT_tick++;
        p_chassis->target->leg_length_l = MIN_LEG_LENGTH ;
        p_chassis->target->leg_length_r = MIN_LEG_LENGTH ;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_info->RETRACT_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_info->RETRACT_length_kp;

        // 不需要判断腿长，直接收腿滞空即可
        if (jump_info->RETRACT_tick >= jump_info->Max_RETRACT_tick)
            jump_info->jump_step = J_PRE_LANDING;

        break;

    case J_PRE_LANDING: // 伸腿准备缓冲  —— 线性递增
        // 动作
        jump_info->PRE_LANDING_tick++;
        
        // 左腿递增
        if (p_chassis->target->leg_length_l < MID_LEG_LENGTH)
        {
            p_chassis->target->leg_length_l += PRE_LANDING_RISING_SPEED * TIME_STEP;
            if (p_chassis->target->leg_length_l > MID_LEG_LENGTH) p_chassis->target->leg_length_l = MID_LEG_LENGTH;
        }
        // 右腿递增
        if (p_chassis->target->leg_length_r < MID_LEG_LENGTH)
        {
            p_chassis->target->leg_length_r += PRE_LANDING_RISING_SPEED * TIME_STEP;
            if (p_chassis->target->leg_length_r > MID_LEG_LENGTH) p_chassis->target->leg_length_r = MID_LEG_LENGTH;
        }
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_info->PRE_LANDING_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_info->PRE_LANDING_length_kp;
        
        // 两腿同时在地面(不离地)计时
        
        // if (jump_info->r_offground == false && jump_info->l_offground == false)
        //     both_onground_tick++;
        // else
        

        // 事件：超时 或 双腿触地（离地为 false ）
//        if (jump_info->PRE_LANDING_tick >= jump_info->Max_PRE_LANDING_tick || \

        if (jump_info->PRE_LANDING_tick >= jump_info->Max_PRE_LANDING_tick || \
            (jump_info->r_offground == false && jump_info->l_offground == false))
        {
            both_onground_tick = 0;
            jump_info->jump_step = J_LANDING;
        }

    case J_LANDING: // 缓冲 —— 线性递减至初始腿长
        // 动作
        jump_info->LANDING_tick++;
        // 左腿递减
        if (p_chassis->target->leg_length_l > TAR_LEG_LENGTH_INITIAL)
        {
            p_chassis->target->leg_length_l -= LANDING_LOWERING_SPEED * TIME_STEP;
            if (p_chassis->target->leg_length_l < TAR_LEG_LENGTH_INITIAL)
                p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
        }
        // 右腿递减
        if (p_chassis->target->leg_length_r > TAR_LEG_LENGTH_INITIAL)
        {
            p_chassis->target->leg_length_r -= LANDING_LOWERING_SPEED * TIME_STEP;
            if (p_chassis->target->leg_length_r < TAR_LEG_LENGTH_INITIAL)
                p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;
        }
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_info->LANDING_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_info->LANDING_length_kp;
        p_chassis->chassis_PID->length_speed_cal[R_Leg]->kp = jump_info->LANDING_length_speed_kp;
        p_chassis->chassis_PID->length_speed_cal[L_Leg]->kp = jump_info->LANDING_length_speed_kp;

        
        if (jump_info->LANDING_tick >= jump_info->Max_LANDING_tick || \
            jump_info->l0_average <= TAR_LEG_LENGTH_INITIAL + jump_info->Landing_l0_range)
        {
            // Balance.Flag->Jumping_Flag = false;     // 结束跳跃
            Balance.Flag->Jump_to_slope = false;
            Balance.Flag->Jump_to_land = false;

            p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
            p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;

            jump_info->jump_step = J_IDLE;
        }
        break;

    default:
        jump_info->jump_step = J_IDLE;
        break;
    }
}

// J_IDLE
//   ├── 手动跳跃模式 ───────────────> J_COMPRESS
//   └── 自动跳跃模式 ───────────────> J_AUTO_CHECK

// J_AUTO_CHECK
//   ├── 距离 < 距离阈值 ───────────> J_AUTO_EXIT
//   ├── 距离 >= 距离阈值 且 速度 >= 速度阈值 ─> J_COMPRESS
//   └── 距离 >= 距离阈值 但速度不足 ─────> 保持 J_AUTO_CHECK

// J_AUTO_EXIT


// J_COMPRESS
//   -> J_EXTEND
//   -> J_RETRACT
//   -> J_PRE_LANDING
//   -> J_LANDING
//   -> J_IDLE


/**
 * @brief 磕膝上台阶 目标处理函数
 * @param  Chassis_t* p_chassis, 底盘
 * @retval None
 */
static void Chassis_KNEE_STRIKE_Target_Process(Chassis_t *p_chassis)
{
    Chassis_Knee_Strike_t *knee_strike_info = p_chassis->knee_strike_info;
    Link_t *R_Link = p_chassis->Leg_Unit[R_Leg]->Link;
    Link_t *L_Link = p_chassis->Leg_Unit[L_Leg]->Link;
    knee_strike_info->thetal_average = Rad2Angle * fabsf(0.5f * (p_chassis->Leg_Unit[R_Leg]->Straight->info->thetal + p_chassis->Leg_Unit[L_Leg]->Straight->info->thetal));
    knee_strike_info->l0_average = 0.5f * (R_Link->info->length->l0 + L_Link->info->length->l0);

    float measure_sd1 = 0.5f * (p_chassis->Leg_Unit[R_Leg]->Straight->info->sd1 + p_chassis->Leg_Unit[L_Leg]->Straight->info->sd1);
    float speed_diff = fabs(p_chassis->target->sd1 - measure_sd1);

    switch (knee_strike_info->KNEE_STRIKE_step)
    {
    case Knee_IDLE:
        // 动作
        knee_strike_info->IDLE_length_kp = p_chassis->chassis_PID->length_cal[R_Leg]->kp; // 保存
        knee_strike_info->Stand_High_tick = 0;
        // 事件
        
        if(speed_diff < HERO_CHASSIS_VALUE_4380_25 && knee_strike_info->thetal_average < HERO_CHASSIS_VALUE_4380_67)
            knee_strike_info->KNEE_STRIKE_step = Knee_Stand_High;

        break;

    case Knee_Stand_High: // 立着
        // 动作
        knee_strike_info->Stand_High_tick++;
        // 立高阶段改为递增式抬腿，避免目标值突变
        p_chassis->target->leg_length_l += HERO_CHASSIS_VALUE_4389_44 * HERO_CHASSIS_VALUE_4389_53;
        p_chassis->target->leg_length_r += HERO_CHASSIS_VALUE_4390_44 * HERO_CHASSIS_VALUE_4390_53;
        // p_chassis->target->leg_length_l = constrain(p_chassis->target->leg_length_l, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
        // p_chassis->target->leg_length_r = constrain(p_chassis->target->leg_length_r, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
        p_chassis->target->leg_length_l = constrain(p_chassis->target->leg_length_l, MIN_LEG_LENGTH, HERO_CHASSIS_VALUE_4393_102);
        p_chassis->target->leg_length_r = constrain(p_chassis->target->leg_length_r, MIN_LEG_LENGTH, HERO_CHASSIS_VALUE_4394_102);

        // 事件
        if (knee_strike_info->thetal_average >= knee_strike_info->thetal_threshold)
        {
            // 两腿thetal差值超过阈值时不触发收腿，避免踩弹丸时腿部剧烈摆动导致收腿误判
            float thetal_diff = fabsf(  p_chassis->Leg_Unit[R_Leg]->Straight->info->thetal - \
                                        p_chassis->Leg_Unit[L_Leg]->Straight->info->thetal) * Rad2Angle;
            if (thetal_diff <= knee_strike_info->thetal_diff_max)
            {
                knee_strike_info->KNEE_STRIKE_step = Knee_RETRACT;
                knee_strike_info->RETRACT_tick = 0;
            }

            // 整车速度太小时不触发收腿，避免 LQR 腿角控不住导致收腿误判

//            if (thetal_diff <= knee_strike_info->thetal_diff_max && speed > knee_strike_info->speed_threshold)
            // 整车目标速度相差太多时不触发收腿，避免 LQR 腿角控不住导致收腿误判
            
            
        }

        if (knee_strike_info->Stand_High_tick >= knee_strike_info->Max_Stand_High_tick)
        {
            knee_strike_info->KNEE_STRIKE_step = Knee_IDLE;
            // 外部会检测KNEE_STRIKE_Flag下降沿来自动缓慢降腿长，所以这里不直接设置目标腿长为初始值
            //  p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
            //  p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;
            p_chassis->chassis_PID->length_cal[R_Leg]->kp = knee_strike_info->IDLE_length_kp;
            p_chassis->chassis_PID->length_cal[L_Leg]->kp = knee_strike_info->IDLE_length_kp;
            // 退出
            Balance.Flag->KNEE_STRIKE_Flag = false;
        }

        break;

    case Knee_RETRACT: // 收腿
        // 动作
        knee_strike_info->RETRACT_tick++;
        p_chassis->target->leg_length_l = MIN_LEG_LENGTH;
        p_chassis->target->leg_length_r = MIN_LEG_LENGTH;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = knee_strike_info->RETRACT_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = knee_strike_info->RETRACT_length_kp;
        p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max = HERO_CHASSIS_VALUE_4437_68;
        p_chassis->chassis_PID->length_speed_cal[L_Leg]->out_max = HERO_CHASSIS_VALUE_4438_68;
        p_chassis->target->s = p_chassis->Leg_Unit[R_Leg]->Straight->info->s;
        // 事件
        if (knee_strike_info->RETRACT_tick >= knee_strike_info->Max_RETRACT_tick || \
            my_abs(knee_strike_info->l0_average - p_chassis->target->leg_length_l) <= knee_strike_info->Minimum_l0_range)
        {
            knee_strike_info->RETRACT_tick = 0;
            knee_strike_info->Idle_tick = 0;
            p_chassis->chassis_PID->length_cal[R_Leg]->kp = knee_strike_info->IDLE_length_kp;
            p_chassis->chassis_PID->length_cal[L_Leg]->kp = knee_strike_info->IDLE_length_kp;
            p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max = HERO_CHASSIS_VALUE_4448_72;
            p_chassis->chassis_PID->length_speed_cal[L_Leg]->out_max = HERO_CHASSIS_VALUE_4449_72;
            p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
            p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;
            knee_strike_info->KNEE_STRIKE_step = Knee_IDLE;
            Balance.Flag->KNEE_STRIKE_Flag = false;
        }
        break;

    default:
        break;
    }
}

static void Chassis_JUMP_THEN_KNEE_STRIKE_Target_Process(Chassis_t *p_chassis)
{

}

/**
 * @brief 跳跃 磕膝上台阶
 * @param p_chassis 底盘指针
 * @return 无
 */
static void Chassis_JUMP_AND_MID_Target_Process(Chassis_t *p_chassis)
{
    Chassis_Jump_And_Mid_t *jump_and_mid_info = p_chassis->jump_and_mid_info;
    Link_t *R_Link = p_chassis->Leg_Unit[R_Leg]->Link;
    Link_t *L_Link = p_chassis->Leg_Unit[L_Leg]->Link;
    jump_and_mid_info->r_offground = p_chassis->Leg_Unit[R_Leg]->off_ground;
    jump_and_mid_info->l_offground = p_chassis->Leg_Unit[L_Leg]->off_ground;
    jump_and_mid_info->l0_average = 0.5f * (R_Link->info->length->l0 + L_Link->info->length->l0);

    jump_and_mid_info->JUMP_AND_MID_tick++; 

    
    if (jump_and_mid_info->JUMP_AND_MID_tick >= jump_and_mid_info->Max_JUMP_AND_MID_tick)
    {
        jump_and_mid_info->JUMP_AND_MID_step = JAM_IDLE;
        p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
        p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_and_mid_info->IDLE_length_kp;
        p_chassis->chassis_PID->length_speed_cal[R_Leg]->kp = jump_and_mid_info->IDLE_length_speed_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_and_mid_info->IDLE_length_kp;
        p_chassis->chassis_PID->length_speed_cal[L_Leg]->kp = jump_and_mid_info->IDLE_length_speed_kp;
        p_chassis->chassis_PID->length_cal[R_Leg]->out_max = jump_and_mid_info->IDLE_length_outmax;
        p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max = jump_and_mid_info->IDLE_length_speed_outmax;
        p_chassis->chassis_PID->length_cal[L_Leg]->out_max = jump_and_mid_info->IDLE_length_outmax;
        p_chassis->chassis_PID->length_speed_cal[L_Leg]->out_max = jump_and_mid_info->IDLE_length_speed_outmax;
        Balance.Flag->JUMP_AND_MID_Flag = false;
        jump_and_mid_info->JUMP_AND_MID_tick = 0;
        p_chassis->mode = C_Follow; // 超时强制退出到C_Follow
        return;
    }

    switch (jump_and_mid_info->JUMP_AND_MID_step)
    {
    case JAM_IDLE:
        // 保存当前PID参数（独立存入JUMP_AND_MID信息体）
        jump_and_mid_info->IDLE_length_kp = p_chassis->chassis_PID->length_cal[R_Leg]->kp;
        jump_and_mid_info->IDLE_length_speed_kp = p_chassis->chassis_PID->length_speed_cal[R_Leg]->kp;
        jump_and_mid_info->IDLE_length_outmax = p_chassis->chassis_PID->length_cal[R_Leg]->out_max;
        jump_and_mid_info->IDLE_length_speed_outmax = p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max;

        // 跳+中腿长动作期使用固定输出限幅
        p_chassis->chassis_PID->length_cal[R_Leg]->out_max = HERO_CHASSIS_VALUE_4513_62;
        p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max = HERO_CHASSIS_VALUE_4514_68;
        p_chassis->chassis_PID->length_cal[L_Leg]->out_max = HERO_CHASSIS_VALUE_4515_62;
        p_chassis->chassis_PID->length_speed_cal[L_Leg]->out_max = HERO_CHASSIS_VALUE_4516_68;

        // 进入流程前清零所有分段计时
        jump_and_mid_info->COMPRESS_tick = 0;
        jump_and_mid_info->EXTEND_tick = 0;
        jump_and_mid_info->RETRACT_tick = 0;
        jump_and_mid_info->PRE_LANDING_tick = 0;
        jump_and_mid_info->LANDING_tick = 0;
        jump_and_mid_info->JUMP_AND_MID_tick = 0; // 重新计时
        jump_and_mid_info->JUMP_AND_MID_step = JAM_COMPRESS;
        break;

    case JAM_COMPRESS: // 压缩腿
        // 压缩阶段：腿长收至压缩目标，并以容差或超时进入伸腿
        jump_and_mid_info->COMPRESS_tick++;
        p_chassis->target->leg_length_l = jump_and_mid_info->JAM_COMPRESS_target_length;
        p_chassis->target->leg_length_r = jump_and_mid_info->JAM_COMPRESS_target_length;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_and_mid_info->COMPRESS_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_and_mid_info->COMPRESS_length_kp;

        if ((jump_and_mid_info->l0_average <=
             jump_and_mid_info->JAM_COMPRESS_target_length + jump_and_mid_info->Minimum_l0_range) ||
            (jump_and_mid_info->COMPRESS_tick >= jump_and_mid_info->Max_COMPRESS_tick))
        {
            jump_and_mid_info->JUMP_AND_MID_step = JAM_EXTEND;
        }
        break;

    case JAM_EXTEND: // 跳
        // 伸腿阶段：快速伸腿，达到目标附近或超时后进入收腿滞空
        jump_and_mid_info->EXTEND_tick++;
        p_chassis->target->leg_length_l = jump_and_mid_info->JAM_EXTEND_target_length;
        p_chassis->target->leg_length_r = jump_and_mid_info->JAM_EXTEND_target_length;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_and_mid_info->EXTEND_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_and_mid_info->EXTEND_length_kp;

        if ((jump_and_mid_info->l0_average >=
             jump_and_mid_info->JAM_EXTEND_target_length - jump_and_mid_info->Max_l0_range) ||
            (jump_and_mid_info->EXTEND_tick >= jump_and_mid_info->Max_EXTEND_tick))
        {
            jump_and_mid_info->JUMP_AND_MID_step = JAM_RETRACT;
        }
        break;

    case JAM_RETRACT: // 收腿滞空
        // 收腿滞空：收回腿长到最小附近，按时间转入预落地
        jump_and_mid_info->RETRACT_tick++;
        p_chassis->target->leg_length_l = jump_and_mid_info->JAM_RETRACT_target_length;
        p_chassis->target->leg_length_r = jump_and_mid_info->JAM_RETRACT_target_length;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_and_mid_info->RETRACT_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_and_mid_info->RETRACT_length_kp;

        if (jump_and_mid_info->RETRACT_tick >= jump_and_mid_info->Max_RETRACT_tick)
        {
            jump_and_mid_info->JUMP_AND_MID_step = JAM_PRE_LANDING;
        }
        break;

    case JAM_PRE_LANDING: // 伸腿准备缓冲
        // 预落地阶段：将腿长伸到预落地目标，检测触地或超时进入缓冲
        jump_and_mid_info->PRE_LANDING_tick++;
        p_chassis->target->leg_length_l = jump_and_mid_info->JAM_PRE_LANDING_target_length;
        p_chassis->target->leg_length_r = jump_and_mid_info->JAM_PRE_LANDING_target_length;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_and_mid_info->PRE_LANDING_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_and_mid_info->PRE_LANDING_length_kp;

        // 两腿同时在地面(不离地)计时
        static uint16_t both_onground_tick = 0;
        if (jump_and_mid_info->r_offground == false && jump_and_mid_info->l_offground == false)
            both_onground_tick++;
        else
            both_onground_tick = 0;

        if (both_onground_tick >= jump_and_mid_info->Max_Both_Onground_tick ||
            jump_and_mid_info->PRE_LANDING_tick >= jump_and_mid_info->Max_PRE_LANDING_tick)
        {
            jump_and_mid_info->JUMP_AND_MID_step = JAM_LANDING;
        }
        break;

    case JAM_LANDING: // 缓冲
        // 缓冲阶段：落地后回中腿长，达到容差或超时即退出特殊动作
        jump_and_mid_info->LANDING_tick++;
        p_chassis->target->leg_length_l = jump_and_mid_info->JAM_LANDING_target_length;
        p_chassis->target->leg_length_r = jump_and_mid_info->JAM_LANDING_target_length;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_and_mid_info->LANDING_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_and_mid_info->LANDING_length_kp;

        if (jump_and_mid_info->LANDING_tick >= jump_and_mid_info->Max_LANDING_tick ||
            (my_abs(jump_and_mid_info->l0_average - jump_and_mid_info->JAM_LANDING_target_length) <= jump_and_mid_info->Landing_l0_range))
        {
            // 落地完成 → 恢复PID参数、退出C_Jump进入C_Follow、触发Middle_Flag
            p_chassis->chassis_PID->length_cal[R_Leg]->kp = jump_and_mid_info->IDLE_length_kp;
            p_chassis->chassis_PID->length_speed_cal[R_Leg]->kp = jump_and_mid_info->IDLE_length_speed_kp;
            p_chassis->chassis_PID->length_cal[L_Leg]->kp = jump_and_mid_info->IDLE_length_kp;
            p_chassis->chassis_PID->length_speed_cal[L_Leg]->kp = jump_and_mid_info->IDLE_length_speed_kp;
            p_chassis->chassis_PID->length_cal[R_Leg]->out_max = jump_and_mid_info->IDLE_length_outmax;
            p_chassis->chassis_PID->length_speed_cal[R_Leg]->out_max = jump_and_mid_info->IDLE_length_speed_outmax;
            p_chassis->chassis_PID->length_cal[L_Leg]->out_max = jump_and_mid_info->IDLE_length_outmax;
            p_chassis->chassis_PID->length_speed_cal[L_Leg]->out_max = jump_and_mid_info->IDLE_length_speed_outmax;

            // 落地后立即触发中腿长模式（使用默认PID参数）
            Balance.Flag->Middle_Flag = true;
            // 退出C_Jump进入C_Follow
            jump_and_mid_info->JUMP_AND_MID_step = JAM_IDLE;
            p_chassis->mode = C_Follow;
            jump_and_mid_info->JUMP_AND_MID_tick = 0;
            Balance.Flag->JUMP_AND_MID_Flag = false;
        }
        break;

    default:
        break;
    }
}

/**
 * @brief 收腿下二级台阶
 * @param p_chassis 底盘指针
 * @return 无
 */
static void Chassis_Retract_down_Two_Step_Process(Chassis_t *p_chassis)
{
    #define LEG_RISING_SPEED HERO_CHASSIS_VALUE_4639_30          // 抬腿，单位 m/s

    Chassis_Retract_to_Second_Step_Info_t *rts_info = p_chassis->rts_info;
    RTS_Config_t *config = &rts_info->config;
    RTS_Var_t *var = &rts_info->var;
    Link_t *R_Link = p_chassis->Leg_Unit[R_Leg]->Link;
    Link_t *L_Link = p_chassis->Leg_Unit[L_Leg]->Link;

    // float encoder_speed_l = my_abs(p_chassis->Wheel->motor[R_Leg]->rx_info->encoder_speed);
    // float encoder_speed_r = my_abs(p_chassis->Wheel->motor[L_Leg]->rx_info->encoder_speed);
    

    // var->rts_tick++;

    // // ========== 超时保护 ==========
    // if (var->rts_tick >= config->front_swing_timeout && \
    //     var->rts_step == RTS_Front_Swing)
    // {
    //     p_chassis->mode = C_Follow;
    //     Balance.Flag->RTS_Flag = false;
    //     var->rts_step = RTS_IDLE;
    
    //     p_chassis->target->leg_length_l = var->initial_leg_length;
    //     p_chassis->target->leg_length_r = var->initial_leg_length;
    //     return;
    // }

    switch (var->rts_step)
    {
    case RTS_IDLE:
        var->front_swing_tick = 0;
        var->landing_tick = 0;
        var->rising_tick = 0;
        var->rts_step = RTS_Rising; // 改为抬腿递增阶段
        break;

    case RTS_Rising:
        var->rising_tick++;
        // 抬腿阶段改为递增式抬腿，避免目标值突变
        p_chassis->target->leg_length_l += HERO_CHASSIS_VALUE_4678_44 * LEG_RISING_SPEED;
        p_chassis->target->leg_length_r += HERO_CHASSIS_VALUE_4679_44 * LEG_RISING_SPEED;
        p_chassis->target->leg_length_l = constrain(p_chassis->target->leg_length_l, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
        p_chassis->target->leg_length_r = constrain(p_chassis->target->leg_length_r, MIN_LEG_LENGTH, MAX_LEG_LENGTH);

        // 事件：腿长达到前摆目标后进入前摆阶段     大概是中腿长
        // if (p_chassis->target->leg_length_l >= config->front_swing_leg_length)
        if( p_chassis->target->leg_length_l >= config->front_swing_leg_length || 
            var->rising_tick >= config->max_rising_time)
            var->rts_step = RTS_Front_Swing;
        break;

    case RTS_Front_Swing:
        // 动作无，保持中腿长检测是否卡在台阶即可
        var->front_swing_tick++;

        // 事件：机体 pitch 超过一定阈值进入下一状态
        if( my_abs(p_chassis->Posture->info->pitch_degree) > config->swing_pitch_threshold)
        {
            var->debug_pitch = p_chassis->Posture->info->pitch_degree;
            var->rts_step = RTS_Retract;
        }
        else if(var->front_swing_tick >= config->max_front_swing_time)
        {
            p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
            p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;

            Balance.Flag->RTS_Flag = false;
            var->rts_step = RTS_IDLE;
            p_chassis->mode = C_Follow;
        }
        // float theta_threshold;
        
        //                   (encoder_speed_r < config->encoder_speed_threshold);
        
        // float gimbal_yaw = gimbal.base_info.yaw_motor_angle;
        
        // {
        //     theta_threshold = var->initial_theta_target - config->theta_threshold_offset / Degree_to_rad;
        
        // }
        // else
        // {
        //     theta_threshold = var->initial_theta_target + config->theta_threshold_offset / Degree_to_rad;
        
        // }
        
        
        // {
        //     p_chassis->target->thetal_l = var->initial_theta_target;
        //     p_chassis->target->thetal_r = var->initial_theta_target;
            
        
        
        //     var->rts_step = RTS_Landing;
        // }
        break;

    case RTS_Retract:
        var->retract_tick++;
        p_chassis->target->leg_length_l = config->retract_leg_length;
        p_chassis->target->leg_length_r = config->retract_leg_length;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = config->RTS_retract_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = config->RTS_retract_length_kp; 

        if(var->retract_tick >= config->max_retract_time)
            var->rts_step = RTS_Landing;
        break;

    case RTS_Landing: 
        var->landing_tick++;
        // 动作 收腿下台阶
        // p_chassis->target->leg_length_l = config->landing_leg_length;   // 最短腿长
        // p_chassis->target->leg_length_r = config->landing_leg_length;
        // p_chassis->chassis_PID->length_cal[R_Leg]->kp = config->RTS_landing_length_kp;
        // p_chassis->chassis_PID->length_cal[L_Leg]->kp = config->RTS_landing_length_kp;

        p_chassis->target->leg_length_l = config->landing_leg_length;
        p_chassis->target->leg_length_r = config->landing_leg_length;
        p_chassis->chassis_PID->length_cal[R_Leg]->kp = config->RTS_landing_length_kp;
        p_chassis->chassis_PID->length_cal[L_Leg]->kp = config->RTS_landing_length_kp;  

        if (var->landing_tick >= config->max_landing_time)
        {
            p_chassis->target->leg_length_l = TAR_LEG_LENGTH_INITIAL;
            p_chassis->target->leg_length_r = TAR_LEG_LENGTH_INITIAL;

            Balance.Flag->RTS_Flag = false;
            var->rts_step = RTS_IDLE;
            p_chassis->mode = C_Follow;
        }
        break;

    default:
        break;
    }
}

// ---------------------------------------------------------------- //
// ---------------------------------------------------------------- //

/**
 * @brief  底盘卸力前加阻尼保护机械结构,记得限制最大输出，或者速度大于一定值不处理
 * @param  None
 * @retval None
 */
static void Chassis_Stop_Damping(Chassis_t *p_chassis)
{
    float torque_test = 0.f;

    torque_test = -p_chassis->Wheel->motor[0]->rx_info->speed * Wheel_Damping_Coefficient;
    p_chassis->Wheel->motor[0]->tx_info->torque = torque_test;

    torque_test = -p_chassis->Wheel->motor[1]->rx_info->speed * Wheel_Damping_Coefficient;
    p_chassis->Wheel->motor[1]->tx_info->torque = torque_test;

    torque_test = -p_chassis->Sd->motor[0]->rx_info->speed * Sd_Damping_Coefficient;
    p_chassis->Sd->motor[0]->tx_info->torque = torque_test;

    torque_test = -p_chassis->Sd->motor[1]->rx_info->speed * Sd_Damping_Coefficient;
    p_chassis->Sd->motor[1]->tx_info->torque = torque_test;

    torque_test = -p_chassis->Sd->motor[2]->rx_info->speed * Sd_Damping_Coefficient;
    p_chassis->Sd->motor[2]->tx_info->torque = torque_test;

    torque_test = -p_chassis->Sd->motor[3]->rx_info->speed * Sd_Damping_Coefficient;
    p_chassis->Sd->motor[3]->tx_info->torque = torque_test;
}

/**
 * @brief  求Tp_target，含部分模式特殊处理
 * @param  None
 * @retval None
 */
static void Chassis_Tp_target_Cal(Chassis_t *p_chassis)
{
    
    
    // 自救模式 赋值 Tp_rescue
    
    

    Link_t *L_Link = p_chassis->Leg_Unit[L_Leg]->Link;
    Link_t *R_Link = p_chassis->Leg_Unit[R_Leg]->Link;
    Straight_Leg_t *R_Straight = p_chassis->Leg_Unit[R_Leg]->Straight;
    Straight_Leg_t *L_Straight = p_chassis->Leg_Unit[L_Leg]->Straight;
    
    Chassis_Leg_Sync_Cal(p_chassis);                  // 双腿协调Tp力
    Chassis_Cal_Leg_Gravity_Torque(p_chassis);        // 计算腿重力引起的力矩，让自救摆腿更丝滑

    p_chassis->Leg_Unit[R_Leg]->force->Tp_LQR = R_Straight->get_Tp(R_Straight);
    p_chassis->Leg_Unit[L_Leg]->force->Tp_LQR = L_Straight->get_Tp(L_Straight);

    if (p_chassis->mode == C_Rescue)                  // 离地时关节力接口为Tp_rescue
    {
        if (p_chassis->rescue_info->rescue_state_mac == RetractLegs)    // 收腿过程不控腿角
        {
            p_chassis->Leg_Unit[R_Leg]->force->Tp_target = 0;
            p_chassis->Leg_Unit[L_Leg]->force->Tp_target = 0;
        }
        else if (p_chassis->rescue_info->rescue_state_mac == PRNormalBackwardLeg) // 后摆这一步才加上腿部重力前馈
        {
            p_chassis->Leg_Unit[R_Leg]->force->Tp_target = p_chassis->Leg_Unit[R_Leg]->force->Tp_rescue +
                                                            LEG_GRAVITY_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[R_Leg]->force->Leg_Gravity_Torque;
            p_chassis->Leg_Unit[L_Leg]->force->Tp_target = p_chassis->Leg_Unit[L_Leg]->force->Tp_rescue +
                                                            LEG_GRAVITY_COMPENSATION_ORDER_CORRECT * p_chassis->Leg_Unit[L_Leg]->force->Leg_Gravity_Torque;
        }
        else                              // 用力自救时就直接用控速的Tp_rescue
        {
            p_chassis->Leg_Unit[R_Leg]->force->Tp_target = p_chassis->Leg_Unit[R_Leg]->force->Tp_rescue;
            p_chassis->Leg_Unit[L_Leg]->force->Tp_target = p_chassis->Leg_Unit[L_Leg]->force->Tp_rescue;
        }
    }
    else if (p_chassis->mode == C_Manual_Rescue)      // 手动自救模式：直接使用Tp_rescue
    {
        p_chassis->Leg_Unit[R_Leg]->force->Tp_target = p_chassis->Leg_Unit[R_Leg]->force->Tp_rescue;
        p_chassis->Leg_Unit[L_Leg]->force->Tp_target = p_chassis->Leg_Unit[L_Leg]->force->Tp_rescue;
    }
    else if(p_chassis->mode == C_Outpost) // 前哨模式：直接使用Tp_rescue
    {
        p_chassis->Leg_Unit[R_Leg]->force->Tp_target = p_chassis->Leg_Unit[R_Leg]->force->Tp_vir_phi0;
        p_chassis->Leg_Unit[L_Leg]->force->Tp_target = p_chassis->Leg_Unit[L_Leg]->force->Tp_vir_phi0;
    }
    else if (p_chassis->Leg_Unit[R_Leg]->off_ground == false && p_chassis->Leg_Unit[L_Leg]->off_ground == false)
    {
        // 在地面上时保持LQR和双腿协调的Tp
        p_chassis->Leg_Unit[R_Leg]->force->Tp_target =  p_chassis->Leg_Unit[R_Leg]->force->Tp_LQR * R_TP_LQR_ORDER_CORRECT + \
                                                        p_chassis->Leg_Unit[R_Leg]->force->Tp_sync;
        p_chassis->Leg_Unit[L_Leg]->force->Tp_target =  p_chassis->Leg_Unit[L_Leg]->force->Tp_LQR * L_TP_LQR_ORDER_CORRECT + \
                                                      p_chassis->Leg_Unit[L_Leg]->force->Tp_sync;
    }
    else
    {
        p_chassis->Leg_Unit[R_Leg]->force->Tp_target =  p_chassis->Leg_Unit[R_Leg]->force->Tp_LQR * R_TP_LQR_ORDER_CORRECT + \
                                                        p_chassis->Leg_Unit[R_Leg]->force->Tp_sync;
        p_chassis->Leg_Unit[L_Leg]->force->Tp_target =  p_chassis->Leg_Unit[L_Leg]->force->Tp_LQR * L_TP_LQR_ORDER_CORRECT + \
                                                        p_chassis->Leg_Unit[L_Leg]->force->Tp_sync;
    }
}

/**
 * @brief  求Fbl_target，含部分模式特殊处理
 * @param  None
 * @retval None
 */
static void Chassis_Fbl_target_Cal(Chassis_t *p_chassis)
{
    #if ROLL_HEIGHT_MPC_ENABLE
    bool mpc_active = false;
    mpc_active = Chassis_Roll_Height_MPC_Control(p_chassis);

    if (!mpc_active)
    {
        /* MPC 未输出有效支撑力时，退回原 PID。 */
        Chassis_Roll_Control(p_chassis);
        Chassis_Leg_Length_Strength_Cal(p_chassis);
    }
    /* 前馈与闭环分开：MPC/PID 只写 force->F。 */
    Chassis_Link_Feedforward_Cal(p_chassis);
    Chassis_Leg_Fbl_Cal(p_chassis);
    #else
    Chassis_Roll_Control(p_chassis);                  // roll 控制力计算，含离地处理
    Chassis_Leg_Length_Strength_Cal(p_chassis);       // 腿长控制力计算
    Chassis_Link_Feedforward_Cal(p_chassis);          // 前馈计算，含离地处理
    Chassis_Leg_Fbl_Cal(p_chassis);                   // 含跳跃和离地处理
    #endif
}

/**
 * @brief  求 Tw_target，含部分模式特殊处理
 * @param  None
 * @retval None
 */
static void Chassis_Tw_target_Cal(Chassis_t *p_chassis)
{
      Link_t *L_Link = p_chassis->Leg_Unit[L_Leg]->Link;
      Link_t *R_Link = p_chassis->Leg_Unit[R_Leg]->Link;
      Straight_Leg_t *R_Straight = p_chassis->Leg_Unit[R_Leg]->Straight;
      Straight_Leg_t *L_Straight = p_chassis->Leg_Unit[L_Leg]->Straight;

      /*驱动轮转向环    Tw_turn     */
      Chassis_Wheel_Turn_Cal(p_chassis);
      /*驱动轮LQR输出   Tw_LQR      */
      p_chassis->Leg_Unit[R_Leg]->force->Tw_LQR = R_Straight->get_Tw(R_Straight);
      p_chassis->Leg_Unit[L_Leg]->force->Tw_LQR = L_Straight->get_Tw(L_Straight);

      /* Tw_target */
      // 特殊模式两轮都置零
      if (p_chassis->mode == C_Rescue || p_chassis->mode == C_Manual_Rescue || p_chassis->mode == C_Outpost ||
            (p_chassis->mode == C_KNEE_STRIKE && p_chassis->knee_strike_info->KNEE_STRIKE_step == Knee_RETRACT))
      {
            p_chassis->Leg_Unit[R_Leg]->force->Tw_target = 0;
            p_chassis->Leg_Unit[L_Leg]->force->Tw_target = 0;
      }
      else
      {
            #ifdef POWER_LIMIT_SWITCH
            if (Balance.Flag->Middle_Flag == false)    // 飞坡时不进行功率限制
            {
                p_chassis->Leg_Unit[R_Leg]->force->Tw_turn *= p_chassis->Power_Limit_info->k_turn_power_limit;
                p_chassis->Leg_Unit[L_Leg]->force->Tw_turn *= p_chassis->Power_Limit_info->k_turn_power_limit;
            }
            #endif

            
            //                                                 p_chassis->Leg_Unit[R_Leg]->force->Tw_LQR + p_chassis->Leg_Unit[R_Leg]->force->Tw_turn;
            
            //                                                 p_chassis->Leg_Unit[L_Leg]->force->Tw_LQR + p_chassis->Leg_Unit[L_Leg]->force->Tw_turn;
            
            
            
            if(p_chassis->Leg_Unit[R_Leg]->off_ground == false && p_chassis->Leg_Unit[L_Leg]->off_ground == false)
            {
                p_chassis->Leg_Unit[R_Leg]->force->Tw_target = p_chassis->Leg_Unit[R_Leg]->force->Tw_LQR + p_chassis->Leg_Unit[R_Leg]->force->Tw_turn;
                p_chassis->Leg_Unit[L_Leg]->force->Tw_target = p_chassis->Leg_Unit[L_Leg]->force->Tw_LQR + p_chassis->Leg_Unit[L_Leg]->force->Tw_turn; 
            }
            else if(p_chassis->Leg_Unit[R_Leg]->off_ground == false && p_chassis->Leg_Unit[L_Leg]->off_ground == true)
            {
                p_chassis->Leg_Unit[R_Leg]->force->Tw_target = p_chassis->Leg_Unit[R_Leg]->force->Tw_LQR;
                p_chassis->Leg_Unit[R_Leg]->force->Tw_target = 0;
            }
            else if(p_chassis->Leg_Unit[R_Leg]->off_ground == true && p_chassis->Leg_Unit[L_Leg]->off_ground == false)
            {
                p_chassis->Leg_Unit[L_Leg]->force->Tw_target = p_chassis->Leg_Unit[L_Leg]->force->Tw_LQR;
                p_chassis->Leg_Unit[R_Leg]->force->Tw_target = 0;
            }
            else
            {
                p_chassis->Leg_Unit[L_Leg]->force->Tw_target = 0;
                p_chassis->Leg_Unit[R_Leg]->force->Tw_target = 0;
            }
                
      }

      /*---------- 磕膝上台阶防超功率限幅处理 begin ---------*/
      static uint32_t knee_strike_exit_timer = HERO_CHASSIS_VALUE_4973_48;
      if (p_chassis->mode == C_KNEE_STRIKE)
            knee_strike_exit_timer = 0;
      else if (knee_strike_exit_timer < HERO_CHASSIS_VALUE_4976_41)
            knee_strike_exit_timer++;

      
      if (knee_strike_exit_timer < HERO_CHASSIS_VALUE_4980_36)
      {
            p_chassis->knee_strike_info->knee_strike_exit_flag = true;
            p_chassis->Leg_Unit[R_Leg]->force->Tw_target = constrain(p_chassis->Leg_Unit[R_Leg]->force->Tw_target, -HERO_CHASSIS_VALUE_4983_117, HERO_CHASSIS_VALUE_4983_123);
            p_chassis->Leg_Unit[L_Leg]->force->Tw_target = constrain(p_chassis->Leg_Unit[L_Leg]->force->Tw_target, -HERO_CHASSIS_VALUE_4984_117, HERO_CHASSIS_VALUE_4984_123);
      }
      else
        p_chassis->knee_strike_info->knee_strike_exit_flag = false;
      /*---------- 磕膝上台阶防超功率限幅处理 end ---------*/

    //   // 飞坡下台阶限制 Tw 防止超功率 begin
    
    //   {
    
    
    //   }
    //   // 飞坡下台阶限制 Tw 防止超功率 end

      #ifdef POWER_LIMIT_SWITCH
        if (Balance.Flag->Middle_Flag == false)    // 飞坡时不进行功率限制
        {
            p_chassis->Leg_Unit[R_Leg]->force->Tw_target *= p_chassis->Power_Limit_info->k_turn_power_limit;
            p_chassis->Leg_Unit[L_Leg]->force->Tw_target *= p_chassis->Power_Limit_info->k_turn_power_limit;
        }
      #endif

    /*---- 超功率模拟底盘断电(感觉比赛也可以开，自己睡觉比底盘断电好) ---*/
//    #ifdef TEST_POWER_LIMIT






//    {


//    }

//    // sleep锁定状态下，持续sleep直到计时结束

//    {
//        // p_chassis->mode = C_Sleep;


//        if (power_limit_sleep_cnt < power_limit_sleep_max_cnt)
//        {
//            power_limit_sleep_cnt++;
//        }
//        else
//        {


//        }
//    }
//    #endif
}

/**
 * @brief  腿部角度协调计算
 * @param  Chassis_t* p_chassis
 * @retval 力Tp
 */
static void Chassis_Leg_Sync_Cal(Chassis_t *p_chassis)
{
    p_chassis->chassis_PID->sync_cal[R_Leg]->target = 0;
    p_chassis->chassis_PID->sync_cal[R_Leg]->measure = \
    R_SYNC_ORDER_CORRECT * (p_chassis->Leg_Unit[R_Leg]->Link->info->angle->vir_phi0 - p_chassis->Leg_Unit[L_Leg]->Link->info->angle->vir_phi0);

    p_chassis->chassis_PID->sync_cal[L_Leg]->target = 0;
    p_chassis->chassis_PID->sync_cal[L_Leg]->measure = \
    L_SYNC_ORDER_CORRECT * (p_chassis->Leg_Unit[R_Leg]->Link->info->angle->vir_phi0 - p_chassis->Leg_Unit[L_Leg]->Link->info->angle->vir_phi0);

    pid_err_cal(p_chassis->chassis_PID->sync_cal[L_Leg]);
    pid_err_cal(p_chassis->chassis_PID->sync_cal[R_Leg]);
    single_pid_ctrl(p_chassis->chassis_PID->sync_cal[R_Leg]);
    single_pid_ctrl(p_chassis->chassis_PID->sync_cal[L_Leg]);
    p_chassis->Leg_Unit[R_Leg]->force->Tp_sync = p_chassis->chassis_PID->sync_cal[R_Leg]->out;
    p_chassis->Leg_Unit[L_Leg]->force->Tp_sync = p_chassis->chassis_PID->sync_cal[L_Leg]->out;
}

/**
 * @brief  用于计算补偿自救时腿重力引起的力矩
 * @param  Chassis_t* p_chassis
 * @retval None
 */
static void Chassis_Cal_Leg_Gravity_Torque(Chassis_t *p_chassis)
{
    // 补偿系数
    float k_r = p_chassis->Leg_Unit[R_Leg]->K_Leg_Gravity_Torque;
    float k_l = p_chassis->Leg_Unit[L_Leg]->K_Leg_Gravity_Torque;
    // 质心系数、腿长、腿与竖直方向夹角
    float l_centriod_coefficient = p_chassis->Leg_Unit[L_Leg]->Link->info->centroid->centriod_coefficient;
    float r_centriod_coefficient = p_chassis->Leg_Unit[R_Leg]->Link->info->centroid->centriod_coefficient;
    float l_length = p_chassis->Leg_Unit[L_Leg]->Link->info->length->l0;
    float r_length = p_chassis->Leg_Unit[R_Leg]->Link->info->length->l0;
    float l_thetal = p_chassis->Leg_Unit[L_Leg]->Straight->info->thetal;
    float r_thetal = p_chassis->Leg_Unit[R_Leg]->Straight->info->thetal;
    float G_leg = (m_l3 + m_l4 + m_w) * g;
    // 实际补偿时应该添加“-”号，因为腿重力产生的力矩方向与补偿力矩方向相反
    p_chassis->Leg_Unit[R_Leg]->force->Leg_Gravity_Torque = k_r * r_length * G_leg * arm_sin_f32(r_thetal);
    p_chassis->Leg_Unit[L_Leg]->force->Leg_Gravity_Torque = k_l * l_length * G_leg * arm_sin_f32(l_thetal);
}

#if ROLL_HEIGHT_MPC_ENABLE
/**
 * @brief MPC 使能条件。当前原型仍未启用模式、接地和卡滞检查。
 */
static bool Chassis_Roll_Height_MPC_Enable(const Chassis_t *p_chassis)
{
    const bool normal_mode = p_chassis->mode == C_Follow || p_chassis->mode == C_Boss   || p_chassis->mode == C_Cycle;
    const bool both_grounded = !p_chassis->Leg_Unit[R_Leg]->off_ground && !p_chassis->Leg_Unit[L_Leg]->off_ground;
    const bool not_stuck = !p_chassis->stuck_info->stuck_r && !p_chassis->stuck_info->stuck_l;

//    return normal_mode && both_grounded && not_stuck && gimbal.gimbal_reset_state != DEV_RESET_NO;
		return 1;
}

/**
 * @brief 平均腿长 + roll + 差动腿长的直接力 MPC。
 * @return true: 本周期使用 MPC；false: 调用者应退回原 PID。
 */
static bool Chassis_Roll_Height_MPC_Control(Chassis_t *p_chassis)
{
    RH_MPC_Input_t input = {0};
    RH_MPC_Output_t output = {0};
    Link_t *R_Link = p_chassis->Leg_Unit[R_Leg]->Link;
    Link_t *L_Link = p_chassis->Leg_Unit[L_Leg]->Link;

    input.enable = Chassis_Roll_Height_MPC_Enable(p_chassis);

    input.leg_length_right_m = R_Link->info->length->l0;
    input.leg_length_left_m = L_Link->info->length->l0;
    input.leg_speed_right_mps = R_Link->info->length->l0_dot;
    input.leg_speed_left_mps = L_Link->info->length->l0_dot;

    input.target_leg_length_right_m = p_chassis->target->leg_length_r;
    input.target_leg_length_left_m = p_chassis->target->leg_length_l;

    // roll是车体往左边倾斜为正，即左腿低，右腿高
    input.roll_rad = - p_chassis->Posture->info->roll;
    input.target_roll_rad = - p_chassis->target->roll;

    input.roll_rate_valid = true;
    input.roll_rate_radps = - p_chassis->Posture->info->roll_v;
    input.pitch_rate_radps = p_chassis->Posture->info->pitch_v;

    if (!RH_MPC_Update(&Chassis_Roll_Height_MPC, &input, &output) || !output.valid)
        return false;

    Chassis_Roll_Height_MPC_Debug = output;
    p_chassis->Leg_Unit[R_Leg]->force->F = output.right_force_feedback_N;
    p_chassis->Leg_Unit[L_Leg]->force->F = output.left_force_feedback_N;
    p_chassis->Leg_Unit[R_Leg]->force->F_roll = 0.0f;
    p_chassis->Leg_Unit[L_Leg]->force->F_roll = 0.0f;

    return true;
}
#endif


/**
 * @brief  roll控制
 * @param  Link_Var_t* Link_Var
 * @retval 力F
 * @note  右腿减左腿加
 */
static void Chassis_Roll_Control(Chassis_t *p_chassis)
{
    p_chassis->chassis_PID->roll_cal[R_Leg]->measure = p_chassis->Posture->info->roll;
    p_chassis->chassis_PID->roll_cal[L_Leg]->measure = p_chassis->Posture->info->roll;
    p_chassis->chassis_PID->roll_cal[R_Leg]->target = p_chassis->target->roll;
    p_chassis->chassis_PID->roll_cal[L_Leg]->target = p_chassis->target->roll;

    pid_err_cal(p_chassis->chassis_PID->roll_cal[R_Leg]);
    single_pid_ctrl(p_chassis->chassis_PID->roll_cal[R_Leg]);

    pid_err_cal(p_chassis->chassis_PID->roll_cal[L_Leg]);
    single_pid_ctrl(p_chassis->chassis_PID->roll_cal[L_Leg]);
    if (p_chassis->Leg_Unit[R_Leg]->off_ground != true)
        p_chassis->Leg_Unit[R_Leg]->force->F_roll = R_TP_Roll_ORDER_CORRECT * p_chassis->chassis_PID->roll_cal[R_Leg]->out;
    else
        p_chassis->Leg_Unit[R_Leg]->force->F_roll = 0;

    if (p_chassis->Leg_Unit[L_Leg]->off_ground != true)
        p_chassis->Leg_Unit[L_Leg]->force->F_roll = L_TP_Roll_ORDER_CORRECT * p_chassis->chassis_PID->roll_cal[L_Leg]->out;
    else
        p_chassis->Leg_Unit[L_Leg]->force->F_roll = 0;
}

/**
 * @brief  腿长控制， 计算不同腿长下所需沿杆方向力F
 * @param  Chassis_t* p_chassis
 */
static void Chassis_Leg_Length_Strength_Cal(Chassis_t *p_chassis)
{
      Link_t *R_Link_Var = p_chassis->Leg_Unit[R_Leg]->Link;
      Link_t *L_Link_Var = p_chassis->Leg_Unit[L_Leg]->Link;

      /* --------------- 位置环 begin --------------- */
      p_chassis->chassis_PID->length_cal[R_Leg]->measure = R_Link_Var->info->length->l0;
      p_chassis->chassis_PID->length_cal[L_Leg]->measure = L_Link_Var->info->length->l0;

      /*赋予处理后的目标值 begin*/
      p_chassis->chassis_PID->length_cal[R_Leg]->target = p_chassis->target->leg_length_r + p_chassis->Leg_Unit[R_Leg]->force->F_roll;
      p_chassis->chassis_PID->length_cal[L_Leg]->target = p_chassis->target->leg_length_l + p_chassis->Leg_Unit[L_Leg]->force->F_roll;
      // p_chassis->chassis_PID->length_cal[L_Leg]->target = p_chassis->target->leg_length_l - p_chassis->Leg_Unit[R_Leg]->force->F_roll;
      // 目标腿长限幅
      p_chassis->chassis_PID->length_cal[R_Leg]->target = constrain(p_chassis->chassis_PID->length_cal[R_Leg]->target, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
      p_chassis->chassis_PID->length_cal[L_Leg]->target = constrain(p_chassis->chassis_PID->length_cal[L_Leg]->target, MIN_LEG_LENGTH, MAX_LEG_LENGTH);

      pid_err_cal(p_chassis->chassis_PID->length_cal[R_Leg]);
      pid_err_cal(p_chassis->chassis_PID->length_cal[L_Leg]);
      /*积分分离*/
      if (fabsf(p_chassis->chassis_PID->length_cal[R_Leg]->err) > HERO_CHASSIS_VALUE_5194_67)
            p_chassis->chassis_PID->length_cal[R_Leg]->integral_max = 0;
      else
            p_chassis->chassis_PID->length_cal[R_Leg]->integral_max = HERO_LENGTH_PID_INTEGRAL_MAX;
      single_pid_ctrl(p_chassis->chassis_PID->length_cal[R_Leg]);

      /*积分分离*/
      if (fabsf(p_chassis->chassis_PID->length_cal[L_Leg]->err) > HERO_CHASSIS_VALUE_5201_67)
            p_chassis->chassis_PID->length_cal[L_Leg]->integral_max = 0;
      else
            p_chassis->chassis_PID->length_cal[L_Leg]->integral_max = HERO_LENGTH_PID_INTEGRAL_MAX;
      single_pid_ctrl(p_chassis->chassis_PID->length_cal[L_Leg]);
      /*--------------- 位置环 end --------------- */

      /* --------------- 速度环 begin --------------- */
      p_chassis->chassis_PID->length_speed_cal[R_Leg]->measure = R_Link_Var->info->length->l0_dot;
      p_chassis->chassis_PID->length_speed_cal[L_Leg]->measure = L_Link_Var->info->length->l0_dot;

      p_chassis->chassis_PID->length_speed_cal[R_Leg]->target = p_chassis->chassis_PID->length_cal[R_Leg]->out;
      p_chassis->chassis_PID->length_speed_cal[L_Leg]->target = p_chassis->chassis_PID->length_cal[L_Leg]->out;

      pid_err_cal(p_chassis->chassis_PID->length_speed_cal[R_Leg]);
      pid_err_cal(p_chassis->chassis_PID->length_speed_cal[L_Leg]);

      single_pid_ctrl(p_chassis->chassis_PID->length_speed_cal[R_Leg]);
      single_pid_ctrl(p_chassis->chassis_PID->length_speed_cal[L_Leg]);
      /* --------------- 速度环 end --------------- */

      p_chassis->Leg_Unit[R_Leg]->force->F = p_chassis->chassis_PID->length_speed_cal[R_Leg]->out;
      p_chassis->Leg_Unit[L_Leg]->force->F = p_chassis->chassis_PID->length_speed_cal[L_Leg]->out;
}

/**
 * @brief  沿腿方向力前馈补偿计算
 * @param  Link_Var_t* Link_Var
 * @retval None
 */
static void Chassis_Link_Feedforward_Cal(Chassis_t *p_chassis)
{
      Link_t *R_Link_Var = p_chassis->Leg_Unit[R_Leg]->Link;
      Link_t *L_Link_Var = p_chassis->Leg_Unit[L_Leg]->Link;

      bool both_offground_flag = (p_chassis->Leg_Unit[R_Leg]->off_ground && 
                              p_chassis->Leg_Unit[L_Leg]->off_ground);

      /* 预计算公共部分 */
    float remain_bullet = HERO_CHASSIS_VALUE_5240_27 - Hero_ReadConsumedPayloadCount();
    if(remain_bullet <= HERO_CHASSIS_VALUE_5241_25) remain_bullet =HERO_CHASSIS_VALUE_5241_45;

    float mb_half = 0.5f * (m_all + HERO_CHASSIS_VALUE_5243_37 * remain_bullet);     // 理应是 mb，这里用 m_all 是因为效果更好
      float g_cos_phi_R = g * cos(R_Link_Var->info->angle->vir_phi0);
      float g_cos_phi_L = g * cos(L_Link_Var->info->angle->vir_phi0);
      float leg_gravity_R = R_Link_Var->info->centroid->centriod_coefficient * m_l * g_cos_phi_R;
      float leg_gravity_L = L_Link_Var->info->centroid->centriod_coefficient * m_l * g_cos_phi_L;
      // Fbl 方向的重力前馈不包含 轮子的重力

      /* 重力前馈——右腿 */
      if (  p_chassis->mode == C_Rescue || 
            (p_chassis->Leg_Unit[R_Leg]->off_ground && !both_offground_flag))
            p_chassis->Leg_Unit[R_Leg]->force->F_gravity = leg_gravity_R;
      else
            p_chassis->Leg_Unit[R_Leg]->force->F_gravity = mb_half * g_cos_phi_R + leg_gravity_R;


      /* 重力前馈——左腿 */
      if (  p_chassis->mode == C_Rescue || 
            (p_chassis->Leg_Unit[L_Leg]->off_ground && !both_offground_flag))
            p_chassis->Leg_Unit[L_Leg]->force->F_gravity = leg_gravity_L;
      else
            p_chassis->Leg_Unit[L_Leg]->force->F_gravity = mb_half * g_cos_phi_L + leg_gravity_L;

      // 双腿离地 加 重力前馈 让腿伸长
      
      if (  both_offground_flag && 
            p_chassis->mode != C_KNEE_STRIKE && p_chassis->mode != C_Jump)
      {
            if (p_chassis->knee_strike_info->knee_strike_exit_tick < HERO_CHASSIS_VALUE_5270_70)
                  p_chassis->knee_strike_info->knee_strike_exit_tick++;
            else
            {
                  p_chassis->Leg_Unit[R_Leg]->force->F_gravity = mb_half * g_cos_phi_R + leg_gravity_R;
                  p_chassis->Leg_Unit[L_Leg]->force->F_gravity = mb_half * g_cos_phi_L + leg_gravity_L;
            }
      }

      /*侧向力前馈*/
      
      // State_info_t *R_Straight_info = p_chassis->Leg_Unit[R_Leg]->Straight->info;
      // p_chassis->Leg_Unit[R_Leg]->force->F_inertial = R_F_INERTIAL_ORDER_CORRECT * \
      
      
      // p_chassis->Leg_Unit[L_Leg]->force->F_inertial = L_F_INERTIAL_ORDER_CORRECT * \
      
      
      
      /* 侧向力前馈 */
      float k_inertial = HERO_CHASSIS_VALUE_5290_26;
      State_info_t *straight_info = p_chassis->Leg_Unit[R_Leg]->Straight->info;
      float dynamic_term = p_chassis->Posture->info->yaw_v * straight_info->sd1 * k_inertial / (HERO_CHASSIS_VALUE_5292_97 * Rl);
      float mass, link_l0;

      /* 右腿 */
      mass        = mb_half + R_Link_Var->info->centroid->centriod_coefficient * m_l;
      link_l0     = R_Link_Var->info->length->l0;
      p_chassis->Leg_Unit[R_Leg]->force->F_inertial = 
      R_F_INERTIAL_ORDER_CORRECT * mass * link_l0 * dynamic_term;

      /* 左腿 */
      mass        = mb_half + L_Link_Var->info->centroid->centriod_coefficient * m_l;
      link_l0     = L_Link_Var->info->length->l0;
      p_chassis->Leg_Unit[L_Leg]->force->F_inertial = 
      L_F_INERTIAL_ORDER_CORRECT * mass * link_l0 * dynamic_term;
}

/**
 * @brief  计算腿部竖直方向力（期望输出）
 * @param  None
 * @retval None
 */
static void Chassis_Leg_Fbl_Cal(Chassis_t *p_chassis)
{
      /*在自救中，除了 RetractLegs 和 Reset 状态外都不控腿长*/
      if (( p_chassis->mode == C_Rescue &&
            p_chassis->rescue_info->rescue_state_mac != RetractLegs &&
            p_chassis->rescue_info->rescue_state_mac != Reset) || 
						gimbal.gimbal_reset_state == DEV_RESET_NO)
      {
            p_chassis->Leg_Unit[R_Leg]->force->F_bl_target = 0;
            p_chassis->Leg_Unit[L_Leg]->force->F_bl_target = 0;
      }
      /* 手动自救模式：F_bl_target直接等于F_Manual_Rescue */
      else if (p_chassis->mode == C_Manual_Rescue)
      {
            p_chassis->Leg_Unit[R_Leg]->force->F_bl_target = p_chassis->Leg_Unit[R_Leg]->force->F_Manual_Rescue + \
                                            p_chassis->Leg_Unit[R_Leg]->force->F_spring_feedforward;
            p_chassis->Leg_Unit[L_Leg]->force->F_bl_target = p_chassis->Leg_Unit[L_Leg]->force->F_Manual_Rescue + \
                                            p_chassis->Leg_Unit[L_Leg]->force->F_spring_feedforward;
      }
      else if (p_chassis->mode == C_Outpost)
      {
            // 前哨模式：F_bl_target直接等于 F 腿长控制力
            p_chassis->Leg_Unit[R_Leg]->force->F_bl_target = p_chassis->Leg_Unit[R_Leg]->force->F + \
                                            p_chassis->Leg_Unit[R_Leg]->force->F_spring_feedforward;    
            p_chassis->Leg_Unit[L_Leg]->force->F_bl_target = p_chassis->Leg_Unit[L_Leg]->force->F + \
                                            p_chassis->Leg_Unit[L_Leg]->force->F_spring_feedforward;
      }
      /* 正常运动 */
      else if ( /* Balance.Flag->Jumping_Flag == false && \ */
            (p_chassis->Leg_Unit[R_Leg]->off_ground == false || p_chassis->Leg_Unit[L_Leg]->off_ground == false))
      {
            // roll控制器直接输出到腿长目标值，这里不加
            p_chassis->Leg_Unit[R_Leg]->force->F_bl_target =      p_chassis->Leg_Unit[R_Leg]->force->F + \
                                                                  p_chassis->Leg_Unit[R_Leg]->force->F_gravity + \
                                                                  p_chassis->Leg_Unit[R_Leg]->force->F_inertial + \
                                                                  p_chassis->Leg_Unit[R_Leg]->force->F_spring_feedforward;
            p_chassis->Leg_Unit[L_Leg]->force->F_bl_target =      p_chassis->Leg_Unit[L_Leg]->force->F + \
                                                                  p_chassis->Leg_Unit[L_Leg]->force->F_gravity + \
                                                                  p_chassis->Leg_Unit[L_Leg]->force->F_inertial + \
                                                                  p_chassis->Leg_Unit[L_Leg]->force->F_spring_feedforward;
      }
      else if (/* Balance.Flag->Jumping_Flag == true || \ */ 
            (p_chassis->Leg_Unit[R_Leg]->off_ground == true && p_chassis->Leg_Unit[L_Leg]->off_ground == true))
      {
            /* 两腿同时离地时不加侧向补偿力*/
            // 加重力前馈的目的是，双腿离地加入重力前馈让腿伸长，避免离地后腿收缩导致的姿态不稳
            // p_chassis->Leg_Unit[R_Leg]->force->F_bl_target =      p_chassis->Leg_Unit[R_Leg]->force->F + \
            //                                                       p_chassis->Leg_Unit[R_Leg]->force->F_gravity;
            // p_chassis->Leg_Unit[L_Leg]->force->F_bl_target =      p_chassis->Leg_Unit[L_Leg]->force->F + \
            //                                                       p_chassis->Leg_Unit[L_Leg]->force->F_gravity;

            p_chassis->Leg_Unit[R_Leg]->force->F_bl_target =      p_chassis->Leg_Unit[R_Leg]->force->F + \
                                                                  p_chassis->Leg_Unit[R_Leg]->force->F_spring_feedforward;
            p_chassis->Leg_Unit[L_Leg]->force->F_bl_target =      p_chassis->Leg_Unit[L_Leg]->force->F + \
                                                                  p_chassis->Leg_Unit[L_Leg]->force->F_spring_feedforward;
      }
}

/**
 * @brief  驱动轮转向力矩PID计算
 * @param  Chassis_t* p_chassis
 * @retval 力Tp
 */
static void Chassis_Wheel_Turn_Cal(Chassis_t *p_chassis)
{
    // 腿被卡住了
    if( p_chassis->stuck_info->stuck_l ||   p_chassis->stuck_info->stuck_r)
    {
        p_chassis->Leg_Unit[L_Leg]->force->Tw_turn = 0;
        p_chassis->Leg_Unit[R_Leg]->force->Tw_turn = 0;
        return;
    }

    switch (p_chassis->mode)
    {
    case C_Boss:
        p_chassis->chassis_PID->yaw_imu_cal[R_Leg]->measure = p_chassis->Posture->info->yaw_degree;
        p_chassis->chassis_PID->yaw_imu_cal[R_Leg]->target = p_chassis->target->yaw_degree;
        p_chassis->chassis_PID->yaw_imu_cal[L_Leg]->measure = p_chassis->Posture->info->yaw_degree;
        p_chassis->chassis_PID->yaw_imu_cal[L_Leg]->target = p_chassis->target->yaw_degree;
        pid_err_cal(p_chassis->chassis_PID->yaw_imu_cal[R_Leg]);
        pid_err_cal(p_chassis->chassis_PID->yaw_imu_cal[L_Leg]);
        p_chassis->chassis_PID->yaw_imu_cal[R_Leg]->err = half_cycle(p_chassis->chassis_PID->yaw_imu_cal[R_Leg]->err, HERO_CHASSIS_VALUE_5395_119);
        p_chassis->chassis_PID->yaw_imu_cal[L_Leg]->err = half_cycle(p_chassis->chassis_PID->yaw_imu_cal[L_Leg]->err, HERO_CHASSIS_VALUE_5396_119);
        single_pid_ctrl(p_chassis->chassis_PID->yaw_imu_cal[R_Leg]);
        single_pid_ctrl(p_chassis->chassis_PID->yaw_imu_cal[L_Leg]);
        p_chassis->chassis_PID->yaw_imu_speed_cal[R_Leg]->target = p_chassis->chassis_PID->yaw_imu_cal[R_Leg]->out;
        p_chassis->chassis_PID->yaw_imu_speed_cal[L_Leg]->target = p_chassis->chassis_PID->yaw_imu_cal[L_Leg]->out;
        p_chassis->chassis_PID->yaw_imu_speed_cal[R_Leg]->measure = p_chassis->Posture->info->yaw_v_degree;
        p_chassis->chassis_PID->yaw_imu_speed_cal[L_Leg]->measure = p_chassis->Posture->info->yaw_v_degree;
        pid_err_cal(p_chassis->chassis_PID->yaw_imu_speed_cal[R_Leg]);
        pid_err_cal(p_chassis->chassis_PID->yaw_imu_speed_cal[L_Leg]);
        single_pid_ctrl(p_chassis->chassis_PID->yaw_imu_speed_cal[R_Leg]);
        single_pid_ctrl(p_chassis->chassis_PID->yaw_imu_speed_cal[L_Leg]);
        p_chassis->Leg_Unit[R_Leg]->force->Tw_turn = R_TURN_ORDER_CORRECT * p_chassis->chassis_PID->yaw_imu_speed_cal[R_Leg]->out;
        p_chassis->Leg_Unit[L_Leg]->force->Tw_turn = L_TURN_ORDER_CORRECT * p_chassis->chassis_PID->yaw_imu_speed_cal[L_Leg]->out;
        break;

    case C_Jump:
    case C_KNEE_STRIKE:
    case C_JUMP_AND_MID:
    case C_Follow:
    case C_RTS:
        p_chassis->chassis_PID->yaw_mec_cal[R_Leg]->measure = gimbal.base_info.yaw_mec_360_angle;
        p_chassis->chassis_PID->yaw_mec_cal[R_Leg]->target = p_chassis->target->yaw_degree;
        p_chassis->chassis_PID->yaw_mec_cal[L_Leg]->measure = gimbal.base_info.yaw_mec_360_angle;
        p_chassis->chassis_PID->yaw_mec_cal[L_Leg]->target = p_chassis->target->yaw_degree;
        pid_err_cal(p_chassis->chassis_PID->yaw_mec_cal[R_Leg]);
        pid_err_cal(p_chassis->chassis_PID->yaw_mec_cal[L_Leg]);
        p_chassis->chassis_PID->yaw_mec_cal[R_Leg]->err = half_cycle(p_chassis->chassis_PID->yaw_mec_cal[R_Leg]->err, HERO_CHASSIS_VALUE_5422_119);
        p_chassis->chassis_PID->yaw_mec_cal[L_Leg]->err = half_cycle(p_chassis->chassis_PID->yaw_mec_cal[L_Leg]->err, HERO_CHASSIS_VALUE_5423_119);
        single_pid_ctrl(p_chassis->chassis_PID->yaw_mec_cal[R_Leg]);
        single_pid_ctrl(p_chassis->chassis_PID->yaw_mec_cal[L_Leg]);
        p_chassis->chassis_PID->yaw_mec_speed_cal[R_Leg]->target = p_chassis->chassis_PID->yaw_mec_cal[R_Leg]->out;
        p_chassis->chassis_PID->yaw_mec_speed_cal[L_Leg]->target = p_chassis->chassis_PID->yaw_mec_cal[L_Leg]->out;
        p_chassis->chassis_PID->yaw_mec_speed_cal[R_Leg]->measure = p_chassis->Posture->info->yaw_v_degree;
        p_chassis->chassis_PID->yaw_mec_speed_cal[L_Leg]->measure = p_chassis->Posture->info->yaw_v_degree;
        pid_err_cal(p_chassis->chassis_PID->yaw_mec_speed_cal[R_Leg]);
        pid_err_cal(p_chassis->chassis_PID->yaw_mec_speed_cal[L_Leg]);
        single_pid_ctrl(p_chassis->chassis_PID->yaw_mec_speed_cal[R_Leg]);
        single_pid_ctrl(p_chassis->chassis_PID->yaw_mec_speed_cal[L_Leg]);
        p_chassis->Leg_Unit[R_Leg]->force->Tw_turn = R_TURN_ORDER_CORRECT * p_chassis->chassis_PID->yaw_mec_speed_cal[R_Leg]->out;
        p_chassis->Leg_Unit[L_Leg]->force->Tw_turn = L_TURN_ORDER_CORRECT * p_chassis->chassis_PID->yaw_mec_speed_cal[L_Leg]->out;
        break;

    case C_Cycle:
        /* ---------------------- 小陀螺yaw_imu_pid begin --------------------------- */
        // target = cycle_info->target_yaw_v_degree (由Cycle_Target_Process计算)
        // measure = posture->yaw_v_degree (IMU角速度反馈)
        p_chassis->chassis_PID->cycle_yaw_imu_speed_cal[R_Leg]->target = p_chassis->cycle_info->target_yaw_v_degree;
        p_chassis->chassis_PID->cycle_yaw_imu_speed_cal[R_Leg]->measure = p_chassis->Posture->info->yaw_v_degree;
        p_chassis->chassis_PID->cycle_yaw_imu_speed_cal[L_Leg]->target = p_chassis->cycle_info->target_yaw_v_degree;
        p_chassis->chassis_PID->cycle_yaw_imu_speed_cal[L_Leg]->measure = p_chassis->Posture->info->yaw_v_degree;

        // PID误差计算
        pid_err_cal(p_chassis->chassis_PID->cycle_yaw_imu_speed_cal[R_Leg]);
        pid_err_cal(p_chassis->chassis_PID->cycle_yaw_imu_speed_cal[L_Leg]);

        // PID输出计算
        single_pid_ctrl(p_chassis->chassis_PID->cycle_yaw_imu_speed_cal[R_Leg]);
        single_pid_ctrl(p_chassis->chassis_PID->cycle_yaw_imu_speed_cal[L_Leg]);
        /* ---------------------- 小陀螺yaw_imu_pid end --------------------------- */

        /* ---------------------- 防偏心小陀螺，轮子转速差pid（没啥用） begin --------------------------- */
        // target = cycle_info->target_yaw_v_degree (由Cycle_Target_Process计算)
        // measure = posture->yaw_v_degree (IMU角速度反馈)
        p_chassis->chassis_PID->cycle_wheel_speed_err_Pid[R_Leg]->target = 0;
        p_chassis->chassis_PID->cycle_wheel_speed_err_Pid[R_Leg]->measure =   p_chassis->Wheel->motor[R_Leg]->rx_info->encoder_speed - \
                                                                              p_chassis->Wheel->motor[L_Leg]->rx_info->encoder_speed;
        p_chassis->chassis_PID->cycle_wheel_speed_err_Pid[L_Leg]->target = 0;
        p_chassis->chassis_PID->cycle_wheel_speed_err_Pid[L_Leg]->measure = -(p_chassis->Wheel->motor[R_Leg]->rx_info->encoder_speed - \
                                                                              p_chassis->Wheel->motor[L_Leg]->rx_info->encoder_speed);

        // PID误差计算
        pid_err_cal(p_chassis->chassis_PID->cycle_wheel_speed_err_Pid[R_Leg]);
        pid_err_cal(p_chassis->chassis_PID->cycle_wheel_speed_err_Pid[L_Leg]);

        // PID输出计算
        single_pid_ctrl(p_chassis->chassis_PID->cycle_wheel_speed_err_Pid[R_Leg]);
        single_pid_ctrl(p_chassis->chassis_PID->cycle_wheel_speed_err_Pid[L_Leg]);
        /* ---------------------- 防偏心小陀螺，轮子转速差pid end --------------------------- */

        // 输出到Tw_turn
        p_chassis->Leg_Unit[R_Leg]->force->Tw_turn = R_TURN_ORDER_CORRECT * ( p_chassis->chassis_PID->cycle_yaw_imu_speed_cal[R_Leg]->out + \
                                                                              p_chassis->chassis_PID->cycle_wheel_speed_err_Pid[R_Leg]->out);
        p_chassis->Leg_Unit[L_Leg]->force->Tw_turn = L_TURN_ORDER_CORRECT * ( p_chassis->chassis_PID->cycle_yaw_imu_speed_cal[L_Leg]->out + \
                                                                              p_chassis->chassis_PID->cycle_wheel_speed_err_Pid[L_Leg]->out);
        break;

    default:
        p_chassis->Leg_Unit[R_Leg]->force->Tw_turn = 0;
        p_chassis->Leg_Unit[L_Leg]->force->Tw_turn = 0;
        break;
    }
}






static void Chassis_Leg_vir_phi0_Cal(Chassis_t *p_chassis)
{
      /*外环*/
      p_chassis->chassis_PID->vir_phi0_cal[R_Leg]->target = p_chassis->target->vir_phi0_r;
      p_chassis->chassis_PID->vir_phi0_cal[L_Leg]->target = p_chassis->target->vir_phi0_l;
      p_chassis->chassis_PID->vir_phi0_cal[R_Leg]->measure = p_chassis->Leg_Unit[R_Leg]->Link->info->angle->vir_phi0;
      p_chassis->chassis_PID->vir_phi0_cal[L_Leg]->measure = p_chassis->Leg_Unit[L_Leg]->Link->info->angle->vir_phi0;
      pid_err_cal(p_chassis->chassis_PID->vir_phi0_cal[L_Leg]);
      pid_err_cal(p_chassis->chassis_PID->vir_phi0_cal[R_Leg]);
      single_pid_ctrl(p_chassis->chassis_PID->vir_phi0_cal[R_Leg]);
      single_pid_ctrl(p_chassis->chassis_PID->vir_phi0_cal[L_Leg]);

      /*内环*/
      p_chassis->chassis_PID->vir_phi0_speed_cal[R_Leg]->target = p_chassis->chassis_PID->vir_phi0_cal[R_Leg]->out;
      p_chassis->chassis_PID->vir_phi0_speed_cal[L_Leg]->target = p_chassis->chassis_PID->vir_phi0_cal[L_Leg]->out;
      p_chassis->chassis_PID->vir_phi0_speed_cal[R_Leg]->measure = p_chassis->Leg_Unit[R_Leg]->Link->info->angle->vir_phi0_d1;
      p_chassis->chassis_PID->vir_phi0_speed_cal[L_Leg]->measure = p_chassis->Leg_Unit[L_Leg]->Link->info->angle->vir_phi0_d1;
      pid_err_cal(p_chassis->chassis_PID->vir_phi0_speed_cal[L_Leg]);
      pid_err_cal(p_chassis->chassis_PID->vir_phi0_speed_cal[R_Leg]);
      single_pid_ctrl(p_chassis->chassis_PID->vir_phi0_speed_cal[R_Leg]);
      single_pid_ctrl(p_chassis->chassis_PID->vir_phi0_speed_cal[L_Leg]);

      p_chassis->Leg_Unit[R_Leg]->force->Tp_vir_phi0 = p_chassis->chassis_PID->vir_phi0_speed_cal[R_Leg]->out;
      p_chassis->Leg_Unit[L_Leg]->force->Tp_vir_phi0 = p_chassis->chassis_PID->vir_phi0_speed_cal[L_Leg]->out;
}






static void Chassis_Leg_vir_phi0_d1_Cal(Chassis_t *p_chassis)
{
      p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]->measure = p_chassis->Leg_Unit[R_Leg]->Link->info->angle->vir_phi0_d1_degree;
      p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]->measure = p_chassis->Leg_Unit[L_Leg]->Link->info->angle->vir_phi0_d1_degree;
      p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]->target = p_chassis->target->vir_phi0d1_r_degree;
      p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]->target = p_chassis->target->vir_phi0d1_l_degree;

      pid_err_cal(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
      pid_err_cal(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
      single_pid_ctrl(p_chassis->chassis_PID->vir_phi0d1_cal[R_Leg]);
      single_pid_ctrl(p_chassis->chassis_PID->vir_phi0d1_cal[L_Leg]);
}
