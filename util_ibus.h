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

#define RADIO_OK 			0
#define RADIO_ERR 			1
#define RADIO_TIMEOUT 		2  // Watchdog timed out
#define RADIO_NO_START_CHAR 3
#define RADIO_DISARMED 		4


extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart2_rx;


typedef struct RADIO_t{

  uint16_t ch[16];        // 1 Start Int (2x Bytes), 14 Channels, 1 Checksum Int
  int uart_disconnected;  // 1/0 Depending on If ibus/UART Was Detected
  int valid;              // 1/0 Depending on If ibus Is Sending Real Data
  UART_HandleTypeDef* bus;

} RADIO_t;

// HAL DMA Callback
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

int RADIO_init(RADIO_t* radio, UART_HandleTypeDef* huart);
int RADIO_read(RADIO_t* radio);
