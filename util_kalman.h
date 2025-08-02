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

#ifndef _KALMANH_
#define _KALMANH_

#define VAR_A 2  // Only the good Lord knows what this is for - Originally 3
#define VAR_B 3  // (Both var's are used in determining gain) - Originally 4

#ifndef INC_UTIL_KALMAN_H_
#define INC_UTIL_KALMAN_H_



#endif /* INC_UTIL_KALMAN_H_ */

#include "main.h"
#include "util_time.h"


typedef struct KALMAN_t {
	double angle, uncertainty;
	TIME_t timer;
} KALMAN_t;

void KALMAN_init(KALMAN_t* k);
void kalman(KALMAN_t* k, double dinput_dt, double input);

#endif
