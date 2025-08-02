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

#ifndef _PIDH_
#define _PIDH_

#include "main.h"
#include "util_time.h"

#define PID_OK 0
#define PID_ERR 1

typedef struct PID_t{

	double Kp, Ki, Kd;
	double error;
	double old_error;
	double proportional;
	double integral;
	double derivative;
	double old_derivative;
	double filter_factor;
	double result;
	TIME_t timer;

} PID_t;

int PID_init(PID_t* pid, double Kp, double Ki, double Kd, double filter);
int PID_calc(PID_t* pid, double actual, double setpoint);

#endif
