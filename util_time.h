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

#ifndef _TIMEH_
#define _TIMEH_

#include "main.h"
extern TIM_HandleTypeDef htim3;

typedef struct TIME_t{
	uint64_t start;
} TIME_t;

int TIME_init(TIME_t* t);

void TIME_start(TIME_t* t);
double TIME_get_elapsed(TIME_t* t);

#endif
