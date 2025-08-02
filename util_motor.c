/*
Quadcopter Flight Controller
Copyright (C) 2025  Nicholas Maas

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/


#include "util_motor.h"

// Local Functions

// Convert from 0-1 to timer ticks
float convt_to_uS(float input){
	float output = MOTOR_MIN + (MOTOR_MIN * input);

	if(output > MOTOR_MAX){ output = MOTOR_MAX; }  // Limit checking

	return output;
}


// GLOBAL FUNCTIONS


int MOTOR_init(MOTOR_t* motor){

	// Define Timer Handle
	motor->timer = &MOTOR_TIMER;

	// Start HW timers, Return Early if Error!
	int ret = HAL_OK;
	ret += HAL_TIM_PWM_Start(&MOTOR_TIMER, TIM_CHANNEL_1);
	ret += HAL_TIM_PWM_Start(&MOTOR_TIMER, TIM_CHANNEL_2);
	ret += HAL_TIM_PWM_Start(&MOTOR_TIMER, TIM_CHANNEL_3);
	ret += HAL_TIM_PWM_Start(&MOTOR_TIMER, TIM_CHANNEL_4);
	if(ret != HAL_OK){ return MOTOR_ERR; }


	// Write Idle Speed To Motors
	float motors_off[4] = {0};
	ret += MOTOR_arm(motor);
	ret += MOTOR_write(motor, motors_off);
	ret += MOTOR_disarm(motor);
	if(ret != MOTOR_OK){ return MOTOR_ERR; }

	// Return Success
	return MOTOR_OK;
}

// ONLY A WRITE PROTECT FLAG
int MOTOR_arm(MOTOR_t* motor){
	motor->armed = 1;
	return MOTOR_OK;
}

int MOTOR_disarm(MOTOR_t* motor){

	// If already disarmed, raise warning
	if(!motor->armed){ return MOTOR_DISARMED; }

	// If armed, do disarm sequence
	float power_off[4] = {0,0,0,0};
	MOTOR_write(motor, power_off);
	motor->armed = 0;
	return MOTOR_OK;
}

int MOTOR_write(MOTOR_t* motor, float* power){

	// RETURN if motors are disarmed
	if(!motor->armed){ return MOTOR_DISARMED; }

	__HAL_TIM_SetCompare(&MOTOR_TIMER, TIM_CHANNEL_1, convt_to_uS(power[0]));
	__HAL_TIM_SetCompare(&MOTOR_TIMER, TIM_CHANNEL_2, convt_to_uS(power[1]));
	__HAL_TIM_SetCompare(&MOTOR_TIMER, TIM_CHANNEL_3, convt_to_uS(power[2]));
	__HAL_TIM_SetCompare(&MOTOR_TIMER, TIM_CHANNEL_4, convt_to_uS(power[3]));
	return MOTOR_OK;
}


int MOTOR_unit_test(){

	  int ret = HAL_OK;
	  MOTOR_t motor = {0};
	  float power_on[4] = {0.1, 0.1, 0.1, 0.1};  // Not Too Powerful

	  // MOTOR_OK
	  ret = MOTOR_init(&motor);  // Sets ESC to 1000uS

	  // MOTOR_OK
	  ret = MOTOR_arm(&motor);  // Sets write flag

	  // Wait for ESC Boot
	  HAL_Delay(3000);

	  // MOTOR_OK
	  ret = MOTOR_write(&motor, power_on);

	  HAL_Delay(3000);

	  ret = MOTOR_disarm(&motor);

	  if(ret == MOTOR_OK){ return MOTOR_OK; }
	  return MOTOR_ERR;
}
