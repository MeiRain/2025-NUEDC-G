#include "SysConfig.h"
#include "User_Task.h"

#include "Drv_RcIn.h"
#include "LX_FC_Fun.h"
#include "ANO_DT_LX.h"
#include "Drv_AnoOf.h"
#include "math.h"
#include "PID.h"
#include "AnoDTRasp.h"
#include "ANO_LX.h"




s16 target_speed_xyz[3];
s16 work_pos_xy[100][2] = {  {0,     0},                             //起飞地点

						    {25,    25}, {25,    75}, {25,   125}, 		//B1
							{25,   175}, {25,   225}, {25,   275},
							{25,   325}, {25,   375}, {25,   425},
							
							
						    {75,   425}, {75,   375}, {75,   325}, 		//B2
							{75,   275}, {75,   225}, {75,   175},
							{75,   125}, {75,    75}, {75,    25},
							
							
						    {125,   25}, {125,   75}, {125,  125}, 		//B3
							{125,  175}, {125,  225}, {125,  275},
							{125,  325}, {125,  375}, {125,  425},
							
							
						    {175,  425}, {175,  375}, {175,  325}, 		//B4
							{175,  275}, {175,  225}, {175,  175},
							{175,  125}, {175,   75}, {175,   25},
							
							
						    {225,   25}, {225,   75}, {225,  125}, 		//B5
							{225,  175}, {225,  225}, {225,  275},
							{225,  325}, {225,  375}, {225,  425},
								
							
						    {275,  425}, {275,  375}, {275,  325}, 		//B6
							{275,  275}, {275,  225}, {275,  175},
							{275,  125}, {275,   75}, {275,   25},
							
							
						    {325,   25}, {325,   75}, {325,   125},     //B7
							{325,  175}, {325,  225}, {325,   275},
							{325,  325}, {325,  375}, {325,   425},					
												
							{0,    425}, {350,  250}                              //降落地点
};

u8 halt_Flag;

PID_t height_PID;
PID_t x_PID;
PID_t y_PID;
PID_t yaw_PID;

u8 Yaw_Flag;
vs16 Yaw_float;


void PID_init()
{
	height_PID.Kp=1.12;
	height_PID.Ki=0.1;
	height_PID.Kd=0;
	height_PID.Actual=0;
	height_PID.Target=0;
	height_PID.Error0=0;
	height_PID.Error1=0;
	height_PID.ErrorInt=0;
	height_PID.ErrorInt_Max = 20;
	height_PID.ErrorInt_Min = -20;
	height_PID.OutMax = 30;
	height_PID.OutMin = -30;
	
	x_PID.Kp= 1.05;
	x_PID.Ki= 0.018;
	x_PID.Kd= 0.32;
	x_PID.Actual=0;
	x_PID.Target=0;
	x_PID.Error0=0;
	x_PID.Error1=0;
	x_PID.ErrorInt=0;
	x_PID.ErrorInt_Max = 20;
	x_PID.ErrorInt_Min = -20;
	x_PID.OutMax = 20;
	x_PID.OutMin = -20;
	
	y_PID.Kp = 1.08;
	y_PID.Ki = 0.018;
	y_PID.Kd = 0.32;
	y_PID.Actual=0;
	y_PID.Target=0;
	y_PID.Error0=0;
	y_PID.Error1=0;
	y_PID.ErrorInt=0;
	y_PID.ErrorInt_Max = 20;
	y_PID.ErrorInt_Min = -20;
	y_PID.OutMax = 20;
	y_PID.OutMin = -20;
	
	yaw_PID.Kp=1.5;
	yaw_PID.Ki=0.8;
	yaw_PID.Kd=0.4;
	yaw_PID.Actual=0;
	yaw_PID.Target=0;
	yaw_PID.Error0=0;
	yaw_PID.Error1=0;
	yaw_PID.ErrorInt=0;
	
	yaw_PID.OutMax = 30;
	yaw_PID.OutMin = -30;
}





void height_set(s16 height_Target)
{
	float output=0;
	/*获取实际值高度值*/
	height_PID.Actual = Loc_fbZ;      //#define Loc_fbZ    (ano_of.of_alt_cm)
	height_PID.Target = height_Target;
	height_PID.Error1 = height_PID.Error0;
	height_PID.Error0 = height_PID.Target-height_PID.Actual;	

	height_PID.ErrorInt += height_PID.Error0;
	if (height_PID.ErrorInt > height_PID.ErrorInt_Max) 
		height_PID.ErrorInt = height_PID.ErrorInt_Max;
	if (height_PID.ErrorInt < height_PID.ErrorInt_Min)
		height_PID.ErrorInt = height_PID.ErrorInt_Min;

	output = height_PID.Kp * height_PID.Error0 + height_PID.Ki * height_PID.ErrorInt + height_PID.Kd * (height_PID.Error0 - height_PID.Error1);
	target_speed_xyz[2] = output;
	
	if (output > height_PID.OutMax) 
		output = height_PID.OutMax;
	if (output < height_PID.OutMin)
		output = height_PID.OutMin;
	fc.acc_z = (s16)output;
}

void xy_set(s16 x_Target, s16 y_Target)
{
	float output1=0;
	float output2=0;
	/*获取实际值X轴值*/
	x_PID.Actual = Loc_fbX;//雷达获取的X轴值;
	x_PID.Target = x_Target;
	x_PID.Error1 = x_PID.Error0;
	x_PID.Error0 = x_PID.Target-x_PID.Actual;
	x_PID.ErrorInt += x_PID.Error0;
	
	if (x_PID.ErrorInt > x_PID.ErrorInt_Max) 
		x_PID.ErrorInt = x_PID.ErrorInt_Max;
	if (x_PID.ErrorInt < x_PID.ErrorInt_Min)
		x_PID.ErrorInt = x_PID.ErrorInt_Min;
	
	y_PID.Actual = Loc_fbY;//雷达获取的Y轴值;
	y_PID.Target = y_Target;
	y_PID.Error1 = y_PID.Error0;
	y_PID.Error0 = y_PID.Target-y_PID.Actual;
	y_PID.ErrorInt += y_PID.Error0;
	
	if (y_PID.ErrorInt > y_PID.ErrorInt_Max) 
		y_PID.ErrorInt = y_PID.ErrorInt_Max;
	if (y_PID.ErrorInt < y_PID.ErrorInt_Min)
		y_PID.ErrorInt = y_PID.ErrorInt_Min;
	
	output1 = x_PID.Kp * x_PID.Error0 + x_PID.Ki * x_PID.ErrorInt + x_PID.Kd * (x_PID.Error0 - x_PID.Error1);
	output2 = y_PID.Kp * y_PID.Error0 + y_PID.Ki * y_PID.ErrorInt + y_PID.Kd * (y_PID.Error0 - y_PID.Error1);

	target_speed_xyz[0] = output1;
    target_speed_xyz[1] = output2;
	
	
	if (output1 > x_PID.OutMax) 
		output1 = x_PID.OutMax;
	if (output1 < x_PID.OutMin)
		output1 = x_PID.OutMin;
	
	if (output2 > y_PID.OutMax) 
		output2 = y_PID.OutMax;
	if (output2 < y_PID.OutMin)
		output2 = y_PID.OutMin;

	fc.acc_x = (s16)output1;
	fc.acc_y = (s16)output2;	
	
}


//void x_set(s16 x_Target)
//{
//	float output=0;
//	/*获取实际值x轴值*/
//	x_PID.Actual = Loc_fbX;//雷达获取的x轴值;
//	x_PID.Target = x_Target;
//	
//	x_PID.Error1 = x_PID.Error0;
//	x_PID.Error0 = x_PID.Target-x_PID.Actual;

//	x_PID.ErrorInt += x_PID.Error0;
//	
//	if (x_PID.ErrorInt > x_PID.ErrorInt_Max) 
//		x_PID.ErrorInt = x_PID.ErrorInt_Max;
//	if (x_PID.ErrorInt < x_PID.ErrorInt_Min)
//		x_PID.ErrorInt = x_PID.ErrorInt_Min;
//	
//	output = x_PID.Kp*x_PID.Error0 + x_PID.Ki*x_PID.ErrorInt + x_PID.Kd * (x_PID.Error0 - x_PID.Error1);
//	target_speed_xyz[0] = output;
//	
//	if (output > x_PID.OutMax) 
//		output = x_PID.OutMax;
//	if (output < x_PID.OutMin)
//		output = x_PID.OutMin;
//	fc.acc_x = (s16)output;
//}

void LD_location(u8 point)
{    
	xy_set(work_pos_xy[point][0], work_pos_xy[point][1]);
}

//void y_set(s16 y_Target)
//{
//	float output=0;
//	/*获取实际值Y轴值*/
//	y_PID.Actual = Loc_fbY;//雷达获取的Y轴值;
//	y_PID.Target = y_Target;
//	
//	y_PID.Error1 = y_PID.Error0;
//	y_PID.Error0 = y_PID.Target-y_PID.Actual;

//	y_PID.ErrorInt += y_PID.Error0;
//	
//	if (y_PID.ErrorInt > y_PID.ErrorInt_Max) 
//		y_PID.ErrorInt = y_PID.ErrorInt_Max;
//	if (y_PID.ErrorInt < y_PID.ErrorInt_Min)
//		y_PID.ErrorInt = y_PID.ErrorInt_Min;
//	
//	output = y_PID.Kp*y_PID.Error0 + y_PID.Ki*y_PID.ErrorInt + y_PID.Kd * (y_PID.Error0 - y_PID.Error1);
//	target_speed_xyz[1] = output;
//	
//	if (output > y_PID.OutMax) 
//		output = y_PID.OutMax;
//	if (output < y_PID.OutMin)
//		output = y_PID.OutMin;
//	fc.acc_y = (s16)output;
//}


void ZeroYaw_Suppression(void)
{
	static u8 i = 250;
	if(i == 1)
	{
		Yaw_float = Loc_fbYAW;
		i=0;
	}
	else if(i != 0)
	{
		i--;
	}
}


void yaw_set(s16 yaw_Target)
{
	float output=0;

	/*获取实际值Y轴值*/
	yaw_PID.Actual = Loc_fbYAW - Yaw_float; //传感器获取的偏航角;
	yaw_PID.Target = yaw_Target;
	yaw_PID.Error1 = yaw_PID.Error0;
	yaw_PID.Error0 = yaw_PID.Target-yaw_PID.Actual;

	yaw_PID.ErrorInt += yaw_PID.Error0;
	output = yaw_PID.Kp*yaw_PID.Error0 + yaw_PID.Ki*yaw_PID.ErrorInt + yaw_PID.Kd * (yaw_PID.Error0 - yaw_PID.Error1);

	if (output > yaw_PID.OutMax) 
		output = yaw_PID.OutMax;
	if (output < yaw_PID.OutMin)
		output = yaw_PID.OutMin;
	fc.yaw = (s16)output;
}












