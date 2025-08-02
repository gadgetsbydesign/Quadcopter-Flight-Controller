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

#define MPU_BUS      (&hi2c3) // MPU --- I2C Bus Name
#define MPU_ADDRESS  0x68     // MPU --- I2C Address
#define REG_DATA     0x3B     // MPU --- Start of Acc, Temp, and Gyr Registers
#define MPU_FILTER   0x05     // MPU --- Low Pass Enabled @ 10Hz
#define MPU_ACC_CONF 0x10     // MPU --- +/- 4G's Acceleration
#define MPU_GYR_CONF 0x08     // MPU --- +/- 500°/sec Ang. Vel.
#define ACC_c		 4096.01  // MPU --- Acceleration Coefficient (See Datasheet)
#define GYR_c		 65.5     // MPU --- Gyroscope Coefficient (See Datasheet)
#define OFFSETS		 {105,-78,64,0,-405,52,-2}  // ACC (x,y,z), TEMP, GYR (x,y,z)
#define SCALARS      {ACC_c,ACC_c,ACC_c,1,GYR_c,GYR_c,GYR_c}  // ACC (x,y,z), TEMP, GYR (x,y,z)
#define ACCX		 0
#define ACCY		 1
#define ACCZ		 2
#define TEMP		 3
#define GYRX		 4
#define GYRY		 5
#define GYRZ		 6

#ifndef UTIL_MPU_H_
#define UTIL_MPU_H_
#endif /* UTIL_MPU_H_ */


#include "main.h"
#include "util_kalman.h"


// ----- MPU6050 Struct -----
typedef struct MPU_t {
	I2C_HandleTypeDef* bus;
	uint8_t address;
	int16_t offsets[7];  // ACC_(x,y,z), TEMP, GY_(x,y,z)
	double reading[7];    // ACC_(x,y,z), TEMP, GY_(x,y,z)
	KALMAN_t pitch;
	KALMAN_t roll;
} MPU_t;


// ----- MPU Methods -----
int MPU_init(MPU_t* mpu, I2C_HandleTypeDef* bus, uint8_t device_addr);
int MPU_calc_raw(MPU_t* mpu, uint8_t* buf_input);
int MPU_write(MPU_t* mpu, uint8_t* buf, int len);
int MPU_read_bytes(MPU_t* mpu, uint8_t target_reg, uint16_t length, uint8_t* buffer);
int MPU_calc(MPU_t* mpu);

