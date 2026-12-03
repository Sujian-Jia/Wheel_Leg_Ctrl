#ifndef __LINK_CALC_H
#define __LINK_CALC_H

/* Includes ------------------------------------------------------------------*/
#include "pid.h"
#include "rp_math.h"
#include "arm_math.h"

// 车体参数文件
#include "car_info.h"

/* Exported types ------------------------------------------------------------*/
#define Rad2Angle 57.2957804f

/*连杆坐标信息*/
typedef struct Link_Coord_struct_t
{
    float xa;  float ya;
    float xb;  float yb;
    float xc;  float yc;
    float xd;  float yd;
    float xe;  float ye;
    float xp;  float yp;

    float xb_d1;  float yb_d1;
    float xc_d1;  float yc_d1;
    float xd_d1;  float yd_d1;

}Link_Coord_t;

/*四连杆角度信息*/
// typedef struct Link_Angle_struct_t
// {
// 	/*弧度制*/
// 	float phi1;     float phi1_d1;
//     float phi2;     float phi2_d1;
//     float phi3;
//     float phi4;     float phi4_d1;
//     float phi0;     float phi0_d1;
//     float good_phi0_d1;
//     float vir_phi0;
//     float vir_phi0_d1;
//     /*角度制*/
//     float phi1_;
//     float phi2_;
//     float phi3_;
//     float phi4_;
//     float phi0_;
//     float phi0_last;
//     float vir_phi0_;
// }Link_Angle_t;

typedef struct Link_Angle_struct_t {
    /*弧度制*/
    float phi1;     float phi1_d1;
    float phi2;     float phi2_d1;
    float phi3;
    float phi4;     float phi4_d1;
    float phi0;     float phi0_d1;
    float phi0_last;

    float good_phi0_d1;

    float vir_phi0;     float vir_phi0_degree;
    float vir_phi0_d1;  float vir_phi0_d1_degree;

    /*目标角度*/
    float target_phi1;
    float target_phi4;

    /*角度制*/
    float phi1_degree;
    float phi2_degree;
    float phi3_degree;
    float phi4_degree;
    float phi0_degree;

} Link_Angle_t;


/*等效直腿腿长信息*/
typedef struct Link_Leg_Length_struct_t
{
	float lbd;
	
	float l0;       float l0_last;
    float l0_dot;   float l0_dot_last;
    float l0_dot2;  float l0_dot2_last;
  
	// float good_l0_dot;
	// float l_gravity;//质心系数，需要自行调整
}Link_Leg_Length_t;

/*等效直腿受力信息*/
typedef struct Link_Force_struct_t
{
    // float F_gravity;//重力补偿力
    // float F_inertial;//侧向惯性补偿力
    // float F_roll;//roll轴补偿力
    // float F;//保持腿长力,pid,伸腿为正
    // float Tp_sync;//双腿协调
    // float F_support;//支持力

    // float G_torque;
    // float G_support;

    // float Sd_F_Pos_Tor_Fix;
	// float Sd_B_Pos_Tor_Fix;

    // float Spring_T_Feed_Front;
	// float Spring_T_Feed_Back;
	
	float F_bl_mea;     // 测量合力，来自电机测量力矩计算
	float Tp_mea;       // 测量转矩，来自电机测量力矩计算
	
	float torque_phi1_mea;      // phi1测量力矩，逆时针为正，单位N*m，来自电机测量
	float torque_phi4_mea;      // phi4测量力矩，逆时针为正，单位N*m，来自电机测量

    // ---- 直腿模型力 begin ---- //
	float F_bl_target;  // 目标竖直方向力，外部目标值获取API
	float Tp_target;    // 目标转矩，外部目标值获取API
    // ---- 直腿模型力 end ---- //
	
}Link_Force_t;

typedef struct Link_Stator_Correction_struct_t
{
	/*移除杆接定子端角速度影响使用变量*/
	float stator_angle_now;     // 真实小腿和竖直线的夹角，单位rad，逆时针为正
	float stator_angle_last;
	
	float stator_angular_speed;
	float stator_bias;//在角度和测量值中减去

}Link_Stator_Correction_t;

/*杆的质心位置信息*/
typedef struct Link_Centroid_struct_t
{
    float mx_l1;  float my_l1;
    float mx_l2;  float my_l2;
    float mx_l3;  float my_l3;
    float mx_l4;  float my_l4;

    float centriod_coefficient;

}Link_Centroid_t;

typedef struct ex_link_data_struct_t
{
	float phi1;
	float phi4;
	float phi1_d1;
	float phi4_d1;
	
	float torque_phi1;
	float torque_phi4;
	
}Ex_link_data_t;

typedef struct Four_Bar_Link_info_struct_t
{
	float F_Sd_Output_Torque;       //phi1，前关节力矩，逆时针为正
	float B_Sd_Output_Torque;       //phi4，后关节力矩，逆时针为正
	
	Link_Coord_t*				coord;
	Link_Angle_t*				angle;
	Link_Leg_Length_t*	        length;
	Link_Force_t*				force;
	Link_Centroid_t*		    centroid;

    // 消除定子端角速度影响，计算过程在 chassis.c 的 Chassis_Stator_Correction_Cal
    Link_Stator_Correction_t*   stator_correction;

	Ex_link_data_t*			    Ex_data;    // 外部测量数据存储，即电机数据

}Link_info_t;

typedef struct Link_struct_t
{
	Link_info_t* info;
	
	void (*init)(struct Link_struct_t *link);
	void (*mea_data_update)(struct Link_struct_t* Link,float phi1,float phi1_d1,
										float phi4,float phi4_d1,float torque_phi1_mea,float torque_phi4_mea);
	void (*tar_data_update)(struct Link_struct_t* Link,float F_bl_target,float Tp_target);
	void (*link_update)(struct Link_struct_t *Link);
	void (*torque_cal)(struct Link_struct_t *Link);
	void (*Fb1_Tp_cal)(struct Link_struct_t *Link,float T1,float T2);

}Link_t;

void Link_Init(Link_t* Link);
void Link_Reverse_Cal(Link_t* Link, float T1, float T2);

void Link_Spring_Feedback_Cal(Link_t* Link, float F_Spring, float* T1, float* T2);

#endif
