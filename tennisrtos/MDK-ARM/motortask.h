#ifndef MOTORTASK_H
#define MOTORTASK_H

#include "cmsis_os.h"

/* 任务相关参数 */
#define CAR_TASK_INIT_TIME    500    // 任务初始化等待时间，单位ms
#define CAR_CONTROL_TIME_MS   2      // 控制周期，单位ms
extern  Motor motor1;
extern  Motor motor2;
extern  Motor motor3;
extern  Motor motor4;
extern void Motor_task(void const * argument);




#endif