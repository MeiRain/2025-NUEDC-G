#ifndef __PID_H
#define __PID_H
#include "SysConfig.h"
#include "Drv_AnoOf.h"
#include "AnoDTRasp.h"

#define Loc_fbX    (-rosData.loc[0])
#define Loc_fbY    (-rosData.loc[1])
#define Loc_fbZ    (ano_of.of_alt_cm)
#define Loc_fbYAW    (fc_att.st_data.yaw_x100/100)


typedef struct {
	float Target;
	float Actual;
	float Out;
	
	float Kp;
	float Ki;
	float Kd;
	
	float Error0;   //当前的误差
	float Error1;   //上一次误差
	float ErrorInt;
	float ErrorInt_Max;
	float ErrorInt_Min;
	float OutMax;
	float OutMin;
} PID_t;

extern u8 halt_Flag;


extern u8 Yaw_Flag;
extern vs16 Yaw_float;


extern PID_t height_PID;
extern PID_t x_PID;
extern PID_t y_PID;
extern PID_t yaw_PID;
extern s16 work_pos_xy[100][2];
extern s16 target_speed_xyz[3];


void PID_init(void);



void height_set(s16 height_Target);
void xy_set(s16 x_Target, s16 y_Target);

//void x_set(s16 x_Target);
//void y_set(s16 y_Target);
void LD_location(u8 point);
void ZeroYaw_Suppression(void);
void yaw_set(s16 yaw_Target);




#endif


