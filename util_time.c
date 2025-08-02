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
#include "util_time.h"

int is_started = 0;
uint64_t prev_sum = 0;


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
	if (htim == &htim3){
		prev_sum += 65535;
	}
}



int TIME_init(TIME_t* t){
	int ret = 0;
	if(!is_started){
		ret = HAL_TIM_Base_Start_IT(&htim3);
	}
	is_started = 1;
	return ret;
}

void TIME_start(TIME_t* t){
	t->start = prev_sum + TIM3->CNT;
}

double TIME_get_elapsed(TIME_t* t){

	uint64_t current = prev_sum + TIM3->CNT;  // Take Current Time
	uint64_t elapsed = current - t->start;  // Determine Difference in Time

	double elapsed_SEC = ((double)elapsed) / 1000000;
	return elapsed_SEC;
}
