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
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

#include "stdio.h"
#include "string.h"
#include "math.h"
#include "util_time.h"
#include "util_debug.h"
#include "util_motor.h"
#include "util_mpu.h"
#include "util_ibus.h"
#include "util_pid.h"

void SystemClock_Config(void);

int main(void)
{

  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM3_Init();
  
  // Allocate Wireless Logging Buffer
  char buf[50] = {0};
  volatile int ret = HAL_OK;
  int len = 0;

  // Wait For All Devices To Boot
  HAL_Delay(100);

  // Initialize RC Radio
  RADIO_t radio = {0};
  ret = RADIO_init(&radio, &huart2);
  len = sprintf(buf, "RADIO Status: %i\n", ret);
  DEBUG_Send(buf, len);

  // Initialize Motors
  MOTOR_t motor = {0};
  ret = MOTOR_init(&motor);
  len = sprintf(buf, "MOTOR Status: %i\n", ret);
  DEBUG_Send(buf, len);

  // Initialize MPU6050
  MPU_t mpu = {0};
  ret = MPU_init(&mpu, &hi2c1, 0x68);
  len = sprintf(buf, "MPU Status: %i\n", ret);
  DEBUG_Send(buf, len);

  // Let MPU Stabilize
  len = sprintf(buf, "Calibrating...\n");
  DEBUG_Send(buf, len);
  uint16_t start = uwTick;
  uint16_t duration = 3000;
  while(uwTick < start + duration){
	  MPU_calc(&mpu);
  }


  // Wait for Incoming Signals
  int radio_status = RADIO_read(&radio);
  while(radio_status != RADIO_OK){
	  radio_status = RADIO_read(&radio);

	  len = sprintf(buf, "RADIO NOT READY! Status: %i\n", radio_status);

	  DEBUG_Send(buf, len);
	  HAL_Delay(1000);
  }


  // Arm Motors
  MOTOR_arm(&motor);

  // Start PID Controllers
  float Kp = 0.003;  // Degrees
  float Ki = 0.008;  // Degree Seconds
  float Kd = 0.0007;  // Degrees per Second
  float Filter = 0.1;

  PID_t roll = {0};
  PID_init(&roll, Kp, Ki, Kd, Filter);
  PID_t pitch = {0};
  PID_init(&pitch, Kp, Ki, Kd, Filter);

  // General Timer
  TIME_t t = {0};
  TIME_init(&t);
  TIME_start(&t);

  // Perpetual Loop
  while (1)
  {

	  // Read Radio (Kill if Lost or Disarmed)
	  radio_status = RADIO_read(&radio);
	  if(radio_status != RADIO_OK){
		  MOTOR_disarm(&motor);
		  len = sprintf(buf, "STOPPED! Cause (Radio): %i\n", radio_status);
		  DEBUG_Send(buf, len);
		  while(1){
			  HAL_Delay(2000);
			  len = sprintf(buf, "STOPPED!\n");
			  DEBUG_Send(buf, len);
		  }
	  }

	  // Ch 1: Yaw
	  // Ch 2: Pitch
	  // Ch 3: Throttle

	  uint16_t yaw_raw = radio.ch[1];
	  double yaw = ((double)(yaw_raw-1500)/500);
	  yaw *= 0.05;  // GAIN (Converts to degree target)

	  uint16_t pitch_raw = radio.ch[2];
	  double pitch_target = ((double)(pitch_raw-1500)/500);
	  pitch_target *= -10;  // GAIN (Converts to degree target)

	  uint16_t throttle_raw = radio.ch[3];
	  double throttle = ((double)(throttle_raw-1000))/1000;
	  throttle *= 0.75;  // GAIN (converts to % throttle)


	  MPU_calc(&mpu);
	  PID_calc(&pitch, pitch_target, mpu.pitch.angle);
	  PID_calc(&roll,  0, mpu.roll.angle);


      double front = pitch.result < 0 ? -pitch.result : 0;
      double rear  = pitch.result > 0 ?  pitch.result : 0; 
      double left  = roll.result  < 0 ? -roll.result  : 0;
      double right = roll.result  > 0 ?  roll.result  : 0;

	  float power[4] = {rear + left + throttle - yaw, 
                        rear + right + throttle + yaw, 
                        front + right + throttle - yaw, 
                        front + left + throttle + yaw};

	  MOTOR_write(&motor, power);

	  double currentTime = TIME_get_elapsed(&t);
	  currentTime *= 1000;  // Convert us to ms
	  len = sprintf(buf, "%u, %i\n", (uint16_t) currentTime,(int)(mpu.pitch.angle));
	 
	  DEBUG_Send(buf, len);

	 
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif
