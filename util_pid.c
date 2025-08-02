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

#include "util_pid.h"



int PID_init(PID_t* pid, double Kp, double Ki, double Kd, double filter){

	// Initialize Timer
	TIME_init(&(pid->timer));
	TIME_start(&(pid->timer));

	// Reset Variables
	pid->result = 0;
	pid->error = 0;
	pid->old_error = 0;

	pid->old_derivative = 0;  // Used for Derivative Filter
	pid->filter_factor = filter;

	pid->proportional = 0;
	pid->integral = 0;
	pid->derivative = 0;

	// Load Kpid Settings
	pid->Kp = Kp;
	pid->Ki = Ki;
	pid->Kd = Kd;

	// Return Success
	return PID_OK;
}

int PID_calc(PID_t* pid, double actual, double setpoint){

	// Get Elapsed Seconds
	double elapsed = TIME_get_elapsed(&(pid->timer));

	// Restart Timer for Next Iteration
	TIME_start(&(pid->timer));

	// Determine Error From Setpoint
	pid->error = setpoint - actual;

	// Calculate P
	pid->proportional = (pid->Kp) * pid->error;

	// Increment I (Midpoint Riemann Sum)
	pid->integral += (pid->Ki) * 0.5*elapsed*(pid->error + pid->old_error);

	// If Sign of Error Changed (aka passed the setpoint), reset the integral
	if((pid->error > 0 && pid->old_error < 0) || (pid->error < 0 && pid->old_error > 0)){
		pid->integral = 0;
	}

	// Calculate D
	pid->derivative = (pid->Kd) * (pid->error - pid->old_error) / elapsed;

	// Apply Derivative Filter
	pid->derivative = (pid->filter_factor * pid->derivative) + ((1-pid->filter_factor)*pid->old_derivative);

	// Save D-term for Next Iteration
	pid->old_derivative = pid->derivative;

	// Sum Components Into Output
	pid->result = pid->proportional + pid->integral + pid->derivative;

	// PID Output Clamping
	if(pid->result > 0.3){
		pid->result = 0.3;
	}else if(pid->result < -0.3){
		pid->result = -0.3;
	}

	// Save Error For Next Iteration
	pid->old_error = pid->error;

	// Return Success
	return PID_OK;
}
