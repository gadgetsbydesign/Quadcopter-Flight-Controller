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

#include "main.h"

extern TIM_HandleTypeDef htim2;

// DEFINED BY TIMER PERIPHERAL
#define MOTOR_TIMER htim2
#define MOTOR_MIN 16000
#define MOTOR_MAX 32000

#define MOTOR_OK 0
#define MOTOR_ERR 1
#define MOTOR_DISARMED 2
#define MOTOR_NOT_IMPLEMENTED 3


typedef struct MOTOR_t{

	int armed;
	TIM_HandleTypeDef* timer;

} MOTOR_t;

int MOTOR_init(MOTOR_t* motor);
int MOTOR_arm(MOTOR_t* motor);
int MOTOR_disarm(MOTOR_t* motor);
int MOTOR_write(MOTOR_t* motor, float* power);
int MOTOR_unit_test();
