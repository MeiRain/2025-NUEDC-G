#include "User_Task.h"
#include "Drv_RcIn.h"
#include "LX_FC_Fun.h"
#include "ANO_DT_LX.h"
#include "AnoDTRasp.h"
#include "PID.h"
#include "ANO_Math.h"
#include "LX_FC_EXT_Sensor.h"
/***********************************************************
*@函  数	:API_Take_Off
*@功  能	:凌霄飞控起飞函数
*@参  数	:时间累加
*@返回值	:返回1
*@备  注	:--
*@时  间	:2023-04-05
***********************************************************/



u8 API_Take_Off(u16 dt,u16 height_cm)
{
	static u8 return_value; //返回值
	static u8 pattern = 0;
	static u16 dt_ms;
	switch(pattern)
	{
		case 0:
		{
			dt_ms = 0;
			pattern += 1;
			
		}break;
		case 1:
		{
			if(dt_ms<2000){dt_ms+=dt;} //使用按键时保证人员安全
			else{dt_ms=0;pattern++;}
			
		}break;
		case 2:
		{
			LxStringSend(2,(char*)"定点模式");
			pattern += LX_Change_Mode(2);//定点模式
		}break;
		case 3:
		{
			pattern+=FC_Unlock();//解锁
		}break;
		case 4:
		{
			if(dt_ms<2000){dt_ms+=dt;} //延时
			else{dt_ms=0;pattern++;}
		}break;
		
		case 5:
		{
			LxStringSend(2,(char*)"起飞高度150cm");
			height_set(height_cm);
			if(ABS(Loc_fbZ - height_cm) <= 4)
			{
				if(dt_ms<500)
				{
					dt_ms+=dt;
				}
				else
				{
					pattern++;
				}
			}
		}break;
		
		case 6:
		{
			if(dt_ms < 3000) //延时
			{
				dt_ms += dt;
			}
			else
			{
				return_value = 1; //起飞任务完成，返回值1
				LxStringSend(2,(char*)"taking_off_ok");
				dt_ms = 0;
				pattern ++;
			}
		}break;
		default:
			break;
	}
	return return_value;	
}

/***********************************************************
*@函  数	:API_landing
*@功  能	:凌霄飞控下降函数
*@参  数	:时间累加
*@返回值	:返回1
*@备  注	:--
*@时  间	:2023-04-05
***********************************************************/

u8 API_landing(u16 dt)
{
	static u8 return_value; //返回值
	static u8 pattern = 0;
	static u16 dt_ms;
	
	switch(pattern)
	{
		case 0:
		{
			dt_ms = 0;
			pattern += 1;
		}break;
		case 1:
		{
			if(dt_ms < 1000)
			{
				dt_ms += dt;
			}
			else
			{
				dt_ms = 0;
				pattern += 1;
			}
		}break;
		
		case 2:
		{
			height_set(20);
			if(ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)
			{
				if(dt_ms < 500) //悬停1秒
				{
					dt_ms += dt;
					Reset_vel();
				}
				else
				{
					Reset_vel();
					dt_ms = 0;
					pattern ++;
				}
			}
		}break;
		
		
		case 3:
		{
			//执行一键降落
			pattern += OneKey_Land();
		}break;
		case 4:
		{
			if(dt_ms < 1000)
			{
				dt_ms += dt;
			}
			else
			{
				dt_ms = 0;
				pattern += 1;
			}
			
		}break;
		case 5:
		{
			LxStringSend(2,(char*)"上锁");
			FC_Lock();
			return_value = 1;
		}break;
		default:
			break;
	}
	return return_value;
}

/***********************************************************
*@fuction	:Reset_vel
*@brief		:速度清零函数
*@param		:--
*@return	:void
*@author	:--
*@date		:2023-07-04
***********************************************************/
void Reset_vel(void)
{
	/*优化后代码*/
	fc.acc_x = 0;
	fc.acc_y = 0;
	fc.acc_z = 0;
	fc.yaw = 0;
}




//void UserTask_OneKeyCmd(void)
//{
//    //////////////////////////////////////////////////////////////////////
//    //一键起飞/降落例程
//    //////////////////////////////////////////////////////////////////////
//    //用静态变量记录一键起飞/降落指令已经执行。
//    static u8 one_key_takeoff_f = 1, one_key_land_f = 1, one_key_mission_f = 0;
//    static u8 mission_step =0;
//	static u32 time_dt = 0;
//	
//	//     目标坐标（单位：厘米，需根据实际需求设置或通过外部传入）

//    static s16 target_z1 = 112;  // 目标Z高度（天向）
//    static s16 target_z2 = 146;  // 目标Z高度（天向）


//	ZeroYaw_Suppression();

//    //判断有遥控信号才执行
//    if (rc_in.fail_safe == 0)
//    {


//        //判断第4通道拨杆位置 1300<CH_6<1700
//        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 1300 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 1700)
//        {
//            //还没有执行
//            if (one_key_takeoff_f == 0)
//            {
//                //标记已经执行，执行一键起飞
//                one_key_takeoff_f = OneKey_Takeoff(100); //参数单位：厘米； 0：默认上位机设置的高度。
//            }
//        }
//        else
//        {
//            //复位标记，以便再次执行
//            one_key_takeoff_f = 0;
//        }
//        
//		
//        //判断第4通道拨杆位置 800<CH_6<1200
//        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 800 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 1200)
//        {
//            //还没有执行
//            if (one_key_land_f == 0)
//            {
//                //标记已经执行，执行一键降落
//                one_key_land_f = OneKey_Land();
//            }
//        }
//        else
//        {
//            //复位标记，以便再次执行
//            one_key_land_f = 0;
//        }
//		
//		
//        //判断第4通道拨杆位置 1700<CH_6<2000
//        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 1700 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 2200)
//        {
//			if (one_key_mission_f == 0)			//还没有执行
//            {
//                one_key_mission_f = 1;		//标记已经执行
//                mission_step = 0;			//开始流程
//            }
//		}
//        else
//        {
//            one_key_mission_f = 0;            //复位标记，以便再次执行
//        }
//		
//		
//        
//        if (one_key_mission_f == 1)
//        {
//			
//			switch(mission_step)
//			{
//				case 0:
//				{
//					LxStringSend(2,(char*)"PID初始化");
//					PID_init();
//					time_dt = 0;
//					mission_step ++;
//					

//					//在此执行一次变量赋值，得到上电的初始偏航角，用个if语句只执行一次赋值
//				}break;
//				
//				case 1:
//				{
//					time_dt = 0;
//					LxStringSend(2,(char*)"");
//					mission_step += API_Take_Off(20,112);//一键起飞 高度 100

//				}break;
//		
//                case 2: // 飞向目标XYZ坐标
//                {

//					LD_location(0);	   //第一个点位的XY坐标
//					height_set(target_z1);
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}				
//		
//				}break;
//				
//                case 3: // 飞向目标XY坐标
//                {

//					LD_location(1);	   //第二个点位的XY坐标
//					height_set(target_z1);
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}				
//		
//				}break;		
//				
//		
//					
//                case 4: // 飞向目标XY坐标
//                {

//					LD_location(2);	   //第三个点位的XY坐标
//					height_set(target_z1);					
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}						
//				}break;		
//				
//		
//                case 5: // 飞向目标XY坐标
//                {

//					LD_location(3);	   //第四个点位的XY坐标
//					height_set(target_z1);					
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)    ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}							
//				}break;		
//				

//				
//                case 6: // 飞向目标Z坐标
//                {
//					LD_location(4);	   //第四个点位的XY坐标
//					height_set(target_z2);
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}							
//				}break;		


//                case 7: // 飞向目标XY坐标
//                {

//					LD_location(5);	   //第五个点位的XY坐标
//					height_set(target_z2);					
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//		
//				}break;	
//				


//                case 8: // 飞向目标XY坐标
//                {

//					LD_location(6);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}							
//		
//				}break;	

//                case 9: // 飞向目标XY坐标
//                {
//					LD_location(7);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;		

//                case 10: // 飞向目标XY坐标
//                {
//					LD_location(8);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;


//                case 11: // 飞向目标XY坐标
//                {
//					LD_location(9);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;
//				
//                case 12: // 飞向目标XY坐标
//                {
//					LD_location(10);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;
//				
//                case 13: // 飞向目标XY坐标
//                {
//					LD_location(11);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;				
//				
//                case 14: // 飞向目标Z坐标
//                {
//					LD_location(12);	   //第五个点位的XY坐标
//					height_set(target_z1);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停5秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}				
//				}break;	
//				
//                case 15: // 飞向目标XY坐标
//                {
//					LD_location(13);	   //第五个点位的XY坐标
//					height_set(target_z1);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;	
//				
//                case 16: // 飞向目标XY坐标
//                {
//					LD_location(14);	   //第五个点位的XY坐标
//					height_set(target_z1);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;	
//				
//                case 17: // 飞向目标XY坐标
//                {
//					LD_location(15);	   //第五个点位的XY坐标
//					height_set(target_z1);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;					
//				
//                case 18: // 飞向目标XY坐标
//                {
//					LD_location(16);	   //第五个点位的XY坐标
//					height_set(target_z1);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;	
//				
//                case 19: // 飞向目标XY坐标
//                {
//					LD_location(17);	   //第五个点位的XY坐标
//					height_set(target_z1);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}							
//				}break;	
//				
//                case 20: // 飞向目标Z2坐标
//                {

//					LD_location(18);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停5秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}				
//				}break;	
//				
//				
//                case 21: // 飞向目标XY坐标
//                {
//					LD_location(19);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}				
//					}				
//				}break;			
//				
//                case 22: // 飞向目标XY坐标
//                {
//					LD_location(20);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;	
//				
//                case 23: // 飞向目标XY坐标
//                {
//					LD_location(21);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;	
//				
//                case 24: // 飞向目标XY坐标
//                {
//					LD_location(22);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;

//                case 25: // 飞向目标XY坐标
//                {
//					LD_location(23);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}							
//				}break;
//				
//				case 26: // 飞向目标XY坐标
//                {
//					LD_location(24);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}							
//				}break;
//				
//				case 27: // 飞向目标XY坐标
//                {
//					LD_location(25);	   //第五个点位的XY坐标
//					height_set(target_z2);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;
//				
//                case 28: // 飞向Z1目标坐标
//                {
//					LD_location(26);	   //第五个点位的XY坐标
//					height_set(target_z1);	  
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停5秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}				
//				}break;	
//				
//				case 29: // 飞向目标XY坐标
//                {
//					LD_location(27);	   //第五个点位的XY坐标
//					height_set(target_z1);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;
//				
//				case 30: // 飞向目标XY坐标
//                {
//					LD_location(28);	   //第五个点位的XY坐标
//					height_set(target_z1);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}							
//				}break;
//					
//				case 31: // 飞向目标XY坐标
//                {
//					LD_location(29);	   //第五个点位的XY坐标
//					height_set(target_z1);	
//					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4 && ABS(target_speed_xyz[2]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 1200) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}								
//				}break;
//								
//				case 32:
//				{
//					mission_step +=	API_landing(20);//一键降落		
//					
//				}break;
//			}
//        }
//        else
//        {
//            mission_step = 0;
//        }
//    }
//    ////////////////////////////////////////////////////////////////////////
//}



void UserTask_OneKeyCmd(void)
{
    //////////////////////////////////////////////////////////////////////
    //一键起飞/降落例程
    //////////////////////////////////////////////////////////////////////
    //用静态变量记录一键起飞/降落指令已经执行。
    static u8 one_key_takeoff_f = 1, one_key_land_f = 1, one_key_mission_f = 0;
    static u8 mission_step =0;
	static u32 time_dt = 0;
	
	//     目标坐标（单位：厘米，需根据实际需求设置或通过外部传入）

    static s16 target_z1 = 109;  // 目标Z高度（天向）
    static s16 target_z2 = 143;  // 目标Z高度（天向）


	ZeroYaw_Suppression();

    //判断有遥控信号才执行
    if (rc_in.fail_safe == 0)
    {


        //判断第6通道拨杆位置 1300<CH_6<1700
        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 1300 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 1700)
        {
            //还没有执行
            if (one_key_takeoff_f == 0)
            {
                //标记已经执行，执行一键起飞
                one_key_takeoff_f = OneKey_Takeoff(100); //参数单位：厘米； 0：默认上位机设置的高度。
            }
        
			else
			{
				//复位标记，以便再次执行
				one_key_takeoff_f = 0;
			}     
		}
        //判断第6通道拨杆位置 800<CH_6<1200
        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 800 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 1200)
        {
            //还没有执行
            if (one_key_land_f == 0)
            {
                //标记已经执行，执行一键降落
                one_key_land_f = OneKey_Land();
            }
        }
        else
        {
            //复位标记，以便再次执行
            one_key_land_f = 0;
        }
		
		
        //判断第6通道拨杆位置 1700<CH_6<2000
        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 1700 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 2200)
        {
			if (one_key_mission_f == 0)			//还没有执行
            {
                one_key_mission_f = 1;		//标记已经执行
                mission_step = 0;			//开始流程
            }
		}
        else
        {
            one_key_mission_f = 0;            //复位标记，以便再次执行
        }
		
		
        
        if (one_key_mission_f == 1)
        {
			
			switch(mission_step)
			{
				case 0:
				{
					LxStringSend(2,(char*)"PID初始化");
					PID_init();
					time_dt = 0;
					mission_step ++;
					

					//在此执行一次变量赋值，得到上电的初始偏航角，用个if语句只执行一次赋值
				}break;
				
				case 1:
				{
					time_dt = 0;
					LxStringSend(2,(char*)"");
					mission_step += API_Take_Off(20,80);//一键起飞 高度 100

				}break;
		

				
                case 2: // 飞向目标XYZ坐标
                {
					xy_set(100, 0);

   
					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
					{
						if(time_dt < 2000) //悬停2秒
						{
							time_dt += 20;
							Reset_vel();
						}
						else
						{
							Reset_vel();
							time_dt = 0;
							mission_step ++;
						}
					}					
		
				}break;
				
                case 3: // 飞向目标XYZ坐标
                {
					xy_set(100, 100);

   
					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
					{
						if(time_dt < 2000) //悬停2秒
						{
							time_dt += 20;
							Reset_vel();
						}
						else
						{
							Reset_vel();
							time_dt = 0;
							mission_step ++;
						}
					}					
		
				}break;
               
                case 4: // 飞向目标XYZ坐标
                {
					xy_set(0, 100);

   
					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 3)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
					{
						if(time_dt < 2000) //悬停2秒
						{
							time_dt += 20;
							Reset_vel();
						}
						else
						{
							Reset_vel();
							time_dt = 0;
							mission_step ++;
						}
					}					
		
				}break;
				
				
                case 5: // 飞向目标XYZ坐标
                {
					xy_set(0, 0);

   
					if (ABS(target_speed_xyz[0]) < 4 && ABS(target_speed_xyz[1]) < 4)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
					{
						if(time_dt < 2000) //悬停2秒
						{
							time_dt += 20;
							Reset_vel();
						}
						else
						{
							Reset_vel();
							time_dt = 0;
							mission_step ++;
						}
					}					
		
				}break;
				
				case 6:
				{
					mission_step +=	API_landing(20);//一键降落
					
				}break;
			
			}
		}	
		else
		{
			mission_step = 0;
		}
	}
}




//void UserTask_OneKeyCmd(void)
//{
//    //////////////////////////////////////////////////////////////////////
//    //一键起飞/降落例程
//    //////////////////////////////////////////////////////////////////////
//    //用静态变量记录一键起飞/降落指令已经执行。
//    static u8 one_key_takeoff_f = 1, one_key_land_f = 1, one_key_mission_f = 0;
//    static u8 mission_step =0;
//	static u32 time_dt = 0;
//	
//	//     目标坐标（单位：厘米，需根据实际需求设置或通过外部传入）

//    static s16 target_z1 = 109;  // 目标Z高度（天向）
//    static s16 target_z2 = 143;  // 目标Z高度（天向）


//	ZeroYaw_Suppression();

//    //判断有遥控信号才执行
//    if (rc_in.fail_safe == 0)
//    {


//        //判断第6通道拨杆位置 1300<CH_6<1700
//        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 1300 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 1700)
//        {
//            //还没有执行
//            if (one_key_takeoff_f == 0)
//            {
//                //标记已经执行，执行一键起飞
//                one_key_takeoff_f = OneKey_Takeoff(100); //参数单位：厘米； 0：默认上位机设置的高度。
//            }
//        }
//        else
//        {
//            //复位标记，以便再次执行
//            one_key_takeoff_f = 0;
//        }
//        
//		
//        //判断第6通道拨杆位置 800<CH_6<1200
//        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 800 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 1200)
//        {
//            //还没有执行
//            if (one_key_land_f == 0)
//            {
//                //标记已经执行，执行一键降落
//                one_key_land_f = OneKey_Land();
//            }
//        }
//        else
//        {
//            //复位标记，以便再次执行
//            one_key_land_f = 0;
//        }
//		
//		
//        //判断第6通道拨杆位置 1700<CH_6<2000
//        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 1700 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 2200)
//        {
//			if (one_key_mission_f == 0)			//还没有执行
//            {
//                one_key_mission_f = 1;		//标记已经执行
//                mission_step = 0;			//开始流程
//            }
//		}
//        else
//        {
//            one_key_mission_f = 0;            //复位标记，以便再次执行
//        }
//		
//		
//        
//        if (one_key_mission_f == 1)
//        {
//			
//			switch(mission_step)
//			{
//				case 0:
//				{
//					LxStringSend(2,(char*)"PID初始化");
//					PID_init();
//					time_dt = 0;
//					mission_step ++;
//					
//				}break;
//				
//				case 1:
//				{
//					time_dt = 0;
//					LxStringSend(2,(char*)"");
//					mission_step += API_Take_Off(20,80);//一键起飞 高度 100
//				}break;
//				
//                case 2: // 飞向目标XYZ坐标
//                {
//					xy_set(100, 0);
//					s16 dx = 100 - Loc_fbX;
//					s16 dy = 0 - Loc_fbY;
//					if (ABS(dx) < 5 && ABS(dy) < 5)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 2000) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}					
//		
//				}break;
//				
//                case 3: // 飞向目标XYZ坐标
//                {
//					xy_set(100, 100);
//					s16 dx = 100 - Loc_fbX;
//					s16 dy = 100 - Loc_fbY;
//					if (ABS(dx) < 5 && ABS(dy) < 5)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 2000) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}					
//		
//				}break;
//               
//                case 4: // 飞向目标XYZ坐标
//                {
//					xy_set(0, 100);
//					s16 dx = 0 - Loc_fbX;
//					s16 dy = 100 - Loc_fbY;
//					if (ABS(dx) < 5 && ABS(dy) < 5)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 2000) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}					
//				}break;
//				
//				
//                case 5: // 飞向目标XYZ坐标
//                {
//					xy_set(0, 0);

//   					s16 dx = 0 - Loc_fbX;
//					s16 dy = 0 - Loc_fbY;
//					if (ABS(dx) < 5 && ABS(dy) < 5)     ////fabsf(dx) < 8.0f && fabsf(dy) < 8.0f
//					{
//						if(time_dt < 2000) //悬停2秒
//						{
//							time_dt += 20;
//							Reset_vel();
//						}
//						else
//						{
//							Reset_vel();
//							time_dt = 0;
//							mission_step ++;
//						}
//					}					
//		
//				}break;
//				
//				case 6:
//				{
//					mission_step +=	API_landing(20);//一键降落
//					
//				}break;
//			}
//        }
//        else
//        {
//            mission_step = 0;
//        }
//    }
//    ////////////////////////////////////////////////////////////////////////

