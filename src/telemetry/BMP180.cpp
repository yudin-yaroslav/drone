// BMP180
//
// See the datasheet:
// https://cdn-shop.adafruit.com/datasheets/BST-BMP180-DS000-09.pdf

#include "BMP180.hpp"

#include <iostream>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <thread>
#include <chrono>
#include <cmath>

extern "C" {
	#include <linux/i2c-dev.h>
	#include <i2c/smbus.h>
}

namespace telemetry {

BMP180::BMP180(bool run_update_thread) {
	f_dev = open("/dev/i2c-1", O_RDWR);
	if (f_dev < 0) throw std::runtime_error("BMP180::BMP180(): Failed to open /dev/i2c-1. Please check that I2C is enabled with raspi-config");

	if (ioctl(f_dev, I2C_SLAVE, BMP180_ADDR) < 0) {
		close(f_dev);
		throw std::runtime_error("BMP180::BMP180(): Could not get I2C bus with" + std::to_string(BMP180_ADDR) + "address. Please confirm this address is correct");
	}
	
	uint8_t chip_id = i2c_smbus_read_byte_data(f_dev, BMP180_CHIP_ID_ADDR);
	if (chip_id != BMP180_CHIP_ID_CORRECT) {
		close(f_dev);
		throw std::runtime_error("BMP180::BMP180(): Chip ID mismatch. Please confirm that the correct sensor is connected to this address");
	}
	
	read_calib();

	if (run_update_thread){
		std::thread(&BMP180::update, this).detach();
	}
}

void BMP180::read_calib() {
	uint8_t calib_data[BMP180_CALIB_LENGTH];
	i2c_smbus_read_i2c_block_data(f_dev, BMP180_CALIB_ADDR, BMP180_CALIB_LENGTH, calib_data);

	AC1 = (int16_t)((calib_data[0] << 8) | calib_data[1]);
    AC2 = (int16_t)((calib_data[2] << 8) | calib_data[3]);
    AC3 = (int16_t)((calib_data[4] << 8) | calib_data[5]);
    AC4 = (uint16_t)((calib_data[6] << 8) | calib_data[7]);
    AC5 = (uint16_t)((calib_data[8] << 8) | calib_data[9]);
    AC6 = (uint16_t)((calib_data[10] << 8) | calib_data[11]);
    B1 = (int16_t)((calib_data[12] << 8) | calib_data[13]);
    B2 = (int16_t)((calib_data[14] << 8) | calib_data[15]);
    MB = (int16_t)((calib_data[16] << 8) | calib_data[17]);
    MC = (int16_t)((calib_data[18] << 8) | calib_data[19]);
    MD = (int16_t)((calib_data[20] << 8) | calib_data[21]);
}

bool BMP180::reset() {
	read_calib();
	return false;
}

void BMP180::read_raw_temperature() {
	i2c_smbus_write_byte_data(f_dev, BMP180_CONTROL_ADDR, 0x2e);
	std::this_thread::sleep_for(std::chrono::milliseconds(5));
	
	MSB = i2c_smbus_read_byte_data(f_dev, BMP180_TEMPERATURE_MSB);
	LSB = i2c_smbus_read_byte_data(f_dev, BMP180_TEMPERATURE_LSB);
	
	UT = (MSB << 8) + LSB;
}

void BMP180::read_raw_pressure() {
	i2c_smbus_write_byte_data(f_dev, BMP180_CONTROL_ADDR, (0x34+(osr<<6)));
	std::this_thread::sleep_for(std::chrono::milliseconds(delays[osr]));

	MSB = i2c_smbus_read_byte_data(f_dev, BMP180_PRESSURE_MSB);
	LSB = i2c_smbus_read_byte_data(f_dev, BMP180_PRESSURE_LSB);
	XLSB = i2c_smbus_read_byte_data(f_dev, BMP180_PRESSURE_XLSB);

	UP = ((MSB << 16) + (LSB << 8) + XLSB) >> (8-osr);
}

void BMP180::calc_temperature() {
	X1 = ((UT - AC6) * AC5) >> 15;
	X2 = (MC << 11) / (X1 + MD);
	B5 = X1 + X2;
	T = (B5 + 8) >> 4;
}

void BMP180::calc_pressure() {
	B6 = B5 - 4000;
	X1 = (B2 * (B6*B6 >> 12)) >> 11;
	X2 = (AC2 * B6) >> 11;
	X3 = X1 + X2;
	B3 = (((AC1 * 4 + X3) << osr) + 2) / 4;
	X1 = (AC3 * B6) >> 13;
	X2 = (B1 * (B6 * B6 >> 12)) >> 16;
	X3 = ((X1 + X2) + 2) >> 2;
	B4 = AC4 * (unsigned long)(X3 + 32768) >> 15;
	B7 = ((unsigned long)UP - B3) * (50000 >> osr);
	if (B7 < 0x80000000) {
		p = (B7 * 2) / B4;
	} else {
		p = (B7 / B4) * 2;
	}
	X1 = (p >> 8) * (p >> 8);
	X1 = (X1 * 3038) >> 16;
	X2 = (-7357 * p) >> 16;
	p = p + ((X1 + X2 + 3791) >> 4);
}

void BMP180::update() {
	while (1) {
		read_raw_temperature();
		read_raw_pressure();
		
		calc_temperature();
		calc_pressure();
	}
}

const double BMP180::get_temperature() const {
	return static_cast<double>(T.load()) / 10.0;
}

const double BMP180::get_pressure() const {
	return static_cast<double>(p.load()) / 100.0;
}

const double BMP180::get_altitude() {
	double current_pressure = get_pressure();
	
	if (current_pressure <= 0.0) {
		handle_error("Invalid pressure reading (0.0 or negative). Sensor uninitialized or faulty.");
	}

	return 44300 * (1 - pow(current_pressure / SEA_LEVEL_PRESSURE, 0.19));
}

void BMP180::print_calib() {
	std::cout << "Calibration coefficients:" << std::endl;
	std::cout << "AC1=" << AC1 << std::endl;
	std::cout << "AC2=" << AC2 << std::endl;
	std::cout << "AC3=" << AC3 << std::endl;
	std::cout << "AC4=" << AC4 << std::endl;
	std::cout << "AC5=" << AC5 << std::endl;
	std::cout << "AC6=" << AC6 << std::endl;
	std::cout << "B1=" << B1 << std::endl;
	std::cout << "B2=" << B2 << std::endl;
	std::cout << "MB=" << MB << std::endl;
	std::cout << "MC=" << MC << std::endl;
	std::cout << "MD=" << MD << std::endl;
	std::cout << std::endl;
}

}
