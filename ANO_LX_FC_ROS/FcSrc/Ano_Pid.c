/******************** (C) COPYRIGHT 2016 ANO Tech ***************************
 * 作者		 ：匿名科创
 * 文件名  ：ANO_PID.c
 * 描述    ：PID函数
 * 官网    ：www.anotc.com
 * 淘宝    ：anotc.taobao.com
 * 技术Q群 ：190169595
*****************************************************************************/
#include "Ano_Pid.h"
#include "Ano_Math.h"





///**
// * @brief PID控制器计算函数
// * @param dT_s 采样周期(秒)
// * @param in_ff 前馈输入值
// * @param expect 期望值(设定点)
// * @param feedback 反馈值(实际测量值)
// * @param pid_arg PID参数结构体指针
// * @param pid_val PID状态变量结构体指针
// * @param inte_d_lim 积分误差限幅(抗饱和)
// * @param inte_lim 积分总量限幅
// * @return PID控制器输出值
// */
//float PID_calculate(float dT_s, float in_ff, float expect, float feedback,
//                   _PID_arg_st *pid_arg, _PID_val_st *pid_val,
//                   float inte_d_lim, float inte_lim)
//{
//    // 1. 准备工作：计算采样频率(优化除法运算)
//    float hz = safe_div(1.0f, dT_s, 0);  // hz = 1/dT_s
//    
//    // 2. 微分项计算 ===========================================
//    // 2.1 计算期望值微分(避免设定值突变引起的冲击)
//    pid_val->exp_d = (expect - pid_val->exp_old) * hz;
//    
//    // 2.2 计算反馈微分(标准模式)
//    pid_val->fb_d = (feedback - pid_val->feedback_old) * hz;
//    
//    // 2.3 组合微分项(加权组合期望和反馈微分)
//    float differential = pid_arg->kd_ex * pid_val->exp_d - pid_arg->kd_fb * pid_val->fb_d;

//    // 3. 积分项计算 ===========================================
//    // 3.1 计算当前误差
//    pid_val->err = expect - feedback;
//    
//    // 3.2 积分累加(带误差限幅抗饱和)
//    pid_val->err_i += pid_arg->ki * LIMIT(pid_val->err, -inte_d_lim, inte_d_lim) * dT_s;
//    
//    // 3.3 积分总量限幅
//    pid_val->err_i = LIMIT(pid_val->err_i, -inte_lim, inte_lim);

//    // 4. 输出计算 =============================================
//    pid_val->out = pid_arg->k_ff * in_ff       // 前馈项
//                 + pid_arg->kp * pid_val->err  // 比例项
//                 + differential                // 微分项
//                 + pid_val->err_i;            // 积分项

//    // 5. 保存状态供下次计算使用 ================================
//    pid_val->feedback_old = feedback;
//    pid_val->exp_old = expect;

//    return pid_val->out;
//}


//void FC_Height_PID(float dt,float exp) //高度pid（周期，期望） 
//{

////	
////	float PID_calculate(float dT_s, float in_ff, float expect, float feedback,
////                   _PID_arg_st *pid_arg, _PID_val_st *pid_val,
////                   float inte_d_lim, float inte_lim)
//	
//	
//	
//	if(TurnOn_Flag == 1)
//	{

//		ur_loc_c[Z].exp[Z]=halt;//期望高度
//		ur_loc_c[Z].fb[Z]=ano_of.of_alt_cm;//反馈值
//		PID_calculate(							dt*1e-3f,                //周期（单位：秒）
//												0,                 //前馈值
//												ur_loc_c[Z].exp[Z],   //期望值（设定值）
//												ur_loc_c[Z].fb[Z],    //反馈值（）
//												&loc_arg1[Z],     //PID参数结构体
//												&loc_val2[Z],     //PID数据结构体
//												50,                //积分误差限幅
//												10 		 //integration limit，积分限幅
//									);
//		halt_out=loc_val2[Z].out; //真正输出来源
//		fly.z_sd=(s16)LIMIT(halt_out,-20.0f,20.0f);  //限幅操作

//	}
//}    
