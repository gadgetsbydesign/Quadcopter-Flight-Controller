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

#ifndef INC_UTIL_DEBUG_H_
#define INC_UTIL_DEBUG_H_



#endif /* INC_UTIL_DEBUG_H_ */

#include "main.h"

extern UART_HandleTypeDef huart1;

int DEBUG_Send(char* buf, int len);
