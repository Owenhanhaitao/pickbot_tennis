#include "motor.h"
#include "string.h"
#include "math.h"


const float TOL_ERROR_X = 1000;
const float TOL_ERROR_V = 20;

void getMotorInfo(Motor* motor){
	uint8_t bufId =8 * (motor->id - 1);
	motor->angle=(long)(CAN_RX_BUF[0 + bufId]<<8|CAN_RX_BUF[1 + bufId]);

	if(motor->angle-motor->last_angle<-5000)
	{
		motor->signal += 1;
	}
	if(motor->angle-motor->last_angle>5000)
	{
		motor->signal -= 1;
	}
	motor->last_angle = motor->angle;
	motor->angle += motor->signal * 8191;
	motor->speed_rpm = (int16_t)(CAN_RX_BUF[2 + bufId]<<8|CAN_RX_BUF[3 + bufId]) * motor->orient;
	motor->realAngle = (motor->angle - motor->initAngle) * motor->orient;
}

void setMotorCurrent(long iq, Motor* motor){
	if(motor->type==2006)
	{
	if(iq<-10000)
			iq=-10000;
	if(iq>10000)
			iq=10000;
    }
		else if(motor->type==3508)
	{
	if(iq<-16384)
			iq=-16384;
	if(iq>16384)
			iq=16384;
    }

	int send_id=motor->id;
	HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
	if(send_id <= 4){
		CAN_TX_BUF1[2*(send_id-1)] = iq>>8;
		CAN_TX_BUF1[2*(send_id-1)+1] = iq;
	}
	else{
		CAN_TX_BUF2[2*(send_id-5)] = iq>>8;
		CAN_TX_BUF2[2*(send_id-5)+1] = iq;
	}
	HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
}

void run_at_rate(long ideal_rate, struct Motor* motor)
{
	getMotorInfo(motor);
   // ideal_rate=ideal_rate*36*60;
	long error=ideal_rate-motor->speed_rpm;
	motor->error_sum+=error;

	float Kp_out=motor->Kp*error;
	float Ki_out=motor->Ki*(motor->error_sum);
	float Kd_out=motor->Kd*(error-motor->last_error);

	long iq=(Kp_out+Ki_out+Kd_out) * motor->orient;
	motor->last_error=error;
	setMotorCurrent(iq, motor);
}

uint8_t run_to_angle(float _idealAngle, Motor* motor){
	     long idealAngle;
	     if(motor->type==2006)
		 {
		idealAngle=_idealAngle * 36 * 8191 / 360;		//_idealAngle:输出端的角度，单位为度
		 }
		else if(motor->type==3508)
		 {
		idealAngle=_idealAngle * 19.2 * 8191 / 360;		//_idealAngle:输出端的角度，单位为度
		 }
		long error=idealAngle-motor->realAngle;
		motor->error_sum_x += error;
		long rate = motor->Kp_x * error + motor->Kd_x * (error - motor->last_error_x) + motor->Ki_x * motor->error_sum_x;
		run_at_rate(rate, motor);
		motor->last_error_x = error;
		if((fabs(error) < TOL_ERROR_X) && (fabs(motor->speed_rpm) < TOL_ERROR_V)){
			motor->cnt++;
		}
		else {
			motor->cnt = 0;
		}

		if(motor->cnt > 100) {
			motor->cnt = 101;
			return 1;
		}

		return 0;
}

void loadMotorInitAngle(Motor* motor){
	getMotorInfo(motor);
	motor->initAngle = motor->angle;
}

void motorInit(Motor* motor, uint8_t _id,uint16_t type){
	memset(motor, 0, sizeof(Motor));
	motor->orient = 1;
	motor->id = _id;
	motor->Kp = 5.2;
	motor->Ki = 0.05;
	motor->Kd = 8;
	motor->Kp_x = 0.01;
	motor->Ki_x = 0;
	motor->Kd_x = 0.1;
	motor->type=type;
}