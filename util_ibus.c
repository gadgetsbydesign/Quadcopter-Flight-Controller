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

#include "util_ibus.h"

extern void* memset(void *, int,  unsigned int);
extern void* memcpy(void *, void*,  unsigned int);


uint32_t ibus_timestamp = 0;
uint8_t ibus_raw[64] = {0};  // Unfortunate Required Use of Global Buffer


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){

  ibus_timestamp = uwTick;                    // Update Timestamp of Last ISR Execution
  HAL_UART_Receive_DMA(huart, ibus_raw, 64);  // Restart Trying a DMA Serial Read
}


int RADIO_init(RADIO_t* radio, UART_HandleTypeDef* huart){
	radio->bus = huart;
	int ret = HAL_UART_Receive_DMA(radio->bus, ibus_raw, 64);
	if(ret != HAL_OK){ return RADIO_ERR; }
	return RADIO_OK;
}


int RADIO_read(RADIO_t* radio){

  // VALIDATE WATCHDOG TIMER (WDT)
  uint32_t currentTime = uwTick;                    // Save Current Timestamp
  if(currentTime - ibus_timestamp > 20){            // If UART ISR Hasn't Ran In The Last 10ms,
    radio->valid = 0;                           // ... Set Validity Flag False
    memset(radio->ch, 0, 16*sizeof(uint16_t));      // ... Set All Outputs to ZERO
    return RADIO_TIMEOUT;
  }

  // DETECT START SEQUENCE IN BYTE ARRAY
  int startIndex = 0;                               // Create Variable for Index of First Data Byte
  for(int i = 0; i < 64; i++){                      // Loop Over Every Byte & Look for Start Sequence

    if(ibus_raw[i]   == 0x20 &&                    // If Current Index == 1st Start Char
       ibus_raw[i+1] == 0x40){                     // ...And Next Index == 2nd Start Char

      startIndex = i;                               // Save First Start Character Index
      i = 64;                                       // Exit Loop
    }

    if(i == 63){ startIndex = -1; }                 // If Buffer Contains No Start Seuqence Indicate Error
  }

  // TRANSFER DATA TO STRUCT
  if(startIndex != -1){                             // If A Start Sequence Was Found...
    memcpy(radio->ch, &ibus_raw[startIndex], 32);  // Write Into Memory
  }else{
    radio->valid = 0;                           // If NO Start Sequence,
    memset(radio->ch, 0, 16*sizeof(uint16_t));      // ... Set All Outputs to ZERO
    return RADIO_NO_START_CHAR;
  }

  // CHECK FAILSAFE / ARMED-SWITCH
  if(radio->ch[5] != 2000){                         // If CH5 Switch is NOT Armed...
    radio->valid = 0;                           // ... Set Validity Warning
    memset(radio->ch, 0, 16*sizeof(uint16_t));      // ... Set All Outputs to ZERO
    return RADIO_DISARMED;
  }

  return RADIO_OK;
}
