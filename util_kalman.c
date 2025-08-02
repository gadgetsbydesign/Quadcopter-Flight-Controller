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


#include "util_kalman.h"

void KALMAN_init(KALMAN_t* k){
	TIME_init(&(k->timer));
	k->angle = 0;
	k->uncertainty = 0;
}

void kalman(KALMAN_t* k, double dinput_dt, double input){

	double elapsedTime = TIME_get_elapsed(&(k->timer));

	TIME_start(&(k->timer)); // Restart Timer Again for Next Iteration

	k->angle += elapsedTime * dinput_dt;
	k->uncertainty += (elapsedTime * elapsedTime * VAR_B*VAR_B);
	double gain = k->uncertainty / (k->uncertainty + VAR_A*VAR_A);
	k->angle += gain * (input - k->angle);
	k->uncertainty *= (1-gain);

}
