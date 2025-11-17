#ifndef __MOTOR
#define __MOTOR

#include "can.h"

typedef struct Motor{
	int type;
	int id;
	int16_t speed_rpm;
	long 	angle;				//abs angle range:[0,8191]
	long 	last_angle;	  //abs angle range:[0,8191]
	int16_t initAngle;
	long realAngle;
	long signal;
	int orient;
	uint16_t offset_angle;
	int16_t error_sum;
	int16_t last_error;
	int16_t error_sum_x;
	int16_t last_error_x;
	uint8_t cnt;
	double Kp;
	double Ki;
	double Kd;
	double Kp_x;
	double Ki_x;
	double Kd_x;
}Motor;

void motorInit(Motor* motor, uint8_t _id,uint16_t type);
void getMotorInfo(Motor* motor);
void setMotorCurrent(long iq, Motor* motor);   //Only used when id 1~4
void run_at_rate(long ideal_rate, Motor* motor);
uint8_t run_to_angle(float idealAngle, Motor* motor);
void loadMotorInitAngle(Motor* motor);

extern Motor motor;
#endif
