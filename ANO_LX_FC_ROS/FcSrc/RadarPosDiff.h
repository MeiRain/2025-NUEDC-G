#ifndef _RADARPOSDIFF_H_
#define _RADARPOSDIFF_H_

#include "stm32f4xx.h"


#define Axis_Num  3
#define Num  20

typedef struct
{
    float position[Axis_Num];//位置估计量
    float speed[Axis_Num];//速度估计量
    float accel_cmpss[Axis_Num];//加速度估计量
    float pos_backups[Axis_Num][Num];//历史惯导位置
    float vel_backups[Axis_Num][Num];//历史惯导速度
    float acce_bias[Axis_Num];//惯导加速度漂移量估计量
    
}SINS_Lite;//捷联式惯性导航系统







#endif

















