#include "can.h"
#include "cmsis_os.h"
#include "motor.h"
#include "main.h"

#include "motortask.h"


void Motor_task(void const * argument)
{
	while (1)
	{
		run_at_rate(1,&motor1);
		osDelay(5);
	}
}