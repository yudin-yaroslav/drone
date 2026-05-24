// BMP180
//
// See the datasheet:
// https://cdn-shop.adafruit.com/datasheets/BST-BMP180-DS000-09.pdf

#pragma once

#include "sensor.hpp"
#include <atomic>
#include <cstdint>

namespace telemetry {

#define BMP180_ADDR 0x77

#define BMP180_CHIP_ID_ADDR 0xd0
#define BMP180_CHIP_ID_CORRECT 0x55
#define BMP180_CONTROL_ADDR 0xf4

#define BMP180_CALIB_ADDR 0xaa
#define BMP180_CALIB_LENGTH 22

// Raw Data Registers
#define BMP180_TEMPERATURE_MSB 0xf6
#define BMP180_TEMPERATURE_LSB 0xf7
#define BMP180_PRESSURE_MSB 0xf6
#define BMP180_PRESSURE_LSB 0xf7
#define BMP180_PRESSURE_XLSB 0xf8

// Oversampling rate
#define BMP180_OSR_1 0b00
#define BMP180_OSR_2 0b01
#define BMP180_OSR_4 0b10
#define BMP180_OSR_8 0b11

#define SEA_LEVEL_PRESSURE 1019.3

class BMP180 : public Sensor {
  public:
	BMP180(bool run_update_thread = true);
	bool reset() override;

	const double get_temperature() const;
	const double get_pressure() const;
	const double get_altitude();

	void print_calib();

  private:
	void read_calib();

	void read_raw_temperature();
	void read_raw_pressure();

	void calc_temperature();
	void calc_pressure();

	void update();

	int f_dev;

	inline static constexpr uint8_t osr = BMP180_OSR_8;
	inline static constexpr int delays[4] = {5, 8, 14, 26};

	uint32_t MSB, LSB, XLSB;
	uint32_t UT, UP;

	int16_t AC1, AC2, AC3;
	uint16_t AC4, AC5, AC6;
	int16_t B1, B2;
	int16_t MB, MC, MD;

	int32_t X1, X2, X3;
	int32_t B3, B5, B6;
	uint32_t B4, B7;

	std::atomic<long> T{0}, p{0};
};

} // namespace telemetry
