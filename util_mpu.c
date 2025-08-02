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

#include "math.h"
#include "util_mpu.h"


// ----- MPU Methods -----
int MPU_init(MPU_t* mpu, I2C_HandleTypeDef* bus, uint8_t address){


	// Set Communication Bus
	mpu->bus = bus;
	mpu->address = address << 1;

	// Apply #define'd Offsets to Struct
	int offsets_local[] = OFFSETS;
	for(int i = 0; i < 7; i++){
		mpu->offsets[i] = offsets_local[i];
	}

	// Load #define'd Settings Into Array
	uint8_t settings[] = {
		0x6B, 0x00, 		// REGISTER: Clock Source Config    | VAL: Internal CLK
		0x1A, MPU_FILTER,   // REGISTER: Low Pass Filter Config | VAL: Low Pass @ 10Hz
		0x1B, MPU_GYR_CONF, // REGISTER: Gyroscope Config       | VAL: +/- 500°/sec
		0x1C, MPU_ACC_CONF  // REGISTER: Accelerometer Config   | VAL: +/- 4G
							// Add More REG, VAL Pairs Here (Sent In Order)
	}; int settings_len = sizeof(settings);


	// Send All Settings To MPU
	int ret = HAL_OK;
	for(int i = 0; i < settings_len; i+=2){
		ret += MPU_write(mpu, &settings[i], 2);
	}

	KALMAN_init(&mpu->roll);
	KALMAN_init(&mpu->pitch);

	// Return Transmission Status
	return ret;
}


// Base I2C Write
int MPU_write(MPU_t* mpu, uint8_t* buf, int len){
	int ret = HAL_I2C_Master_Transmit(mpu->bus, mpu->address, buf, len, HAL_MAX_DELAY);
	return ret;
}

// Request to Fill A Buffer (w/ buffer*) With "length" Number of Bytes @ "dev_addr" Address On Bus "handle_I2C"
int MPU_read_bytes(MPU_t* mpu, uint8_t target_reg, uint16_t length, uint8_t* buffer){
	int ret = HAL_OK;
	ret += HAL_I2C_Master_Transmit(mpu->bus, mpu->address, &target_reg, 1, HAL_MAX_DELAY);  // Write The Target Register To Device Using Its Address
	ret += HAL_I2C_Master_Receive (mpu->bus, mpu->address, buffer, length, HAL_MAX_DELAY);  // Read The Response Bytes from The Device
	return ret;
}

int MPU_calc_raw(MPU_t* mpu, uint8_t* buf){

	// Bring Scalars Into Local Scope
	double scalars[] = SCALARS;

	// Loop Over Floats, Calculate Value from Byte Array
	for(int i = 0; i < 7; i++){
		int byte_index = i + i;  // Faster Way of 2*i
		int16_t raw_val = buf[byte_index] << 8 | buf[byte_index+1];
		raw_val -= mpu->offsets[i];
		mpu->reading[i] = raw_val / scalars[i];
	}

	return HAL_OK;
}


int MPU_calc(MPU_t* mpu){

	uint8_t mpu_bytes[14] = {0};
	static uint8_t target_reg = 0x3B;
	int ret = MPU_read_bytes(mpu, target_reg, 14, mpu_bytes);
	MPU_calc_raw(mpu, mpu_bytes);

	double AnglePitch = atan(mpu->reading[ACCY] / sqrt(mpu->reading[ACCX]*mpu->reading[ACCX] + mpu->reading[ACCZ]*mpu->reading[ACCZ])) * (180/3.1416);
	double AngleRoll  = atan(mpu->reading[ACCX] / sqrt(mpu->reading[ACCY]*mpu->reading[ACCY] + mpu->reading[ACCZ]*mpu->reading[ACCZ])) * (180/3.1416);
	double RateRoll  = -mpu->reading[GYRY];
	double RatePitch =  mpu->reading[GYRX];

	kalman(&mpu->roll,  RateRoll,  AngleRoll);
	kalman(&mpu->pitch, RatePitch, AnglePitch);

	return HAL_OK;
}
