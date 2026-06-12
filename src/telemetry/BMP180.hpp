// BMP180
//
// See the datasheet:
// https://cdn-shop.adafruit.com/datasheets/BST-BMP180-DS000-09.pdf

#pragma once

#include "utils.hpp"
#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>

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

class BMP180 {
  public:
	BMP180(bool enabled = true);

	double get_temperature() const;
	double get_pressure() const;
	double get_altitude();

  private:
	void read_calib();

	std::optional<uint32_t> read_raw_temperature();
	std::optional<uint32_t> read_raw_pressure();

	long calc_temperature(uint32_t UT);
	long calc_pressure(uint32_t UT, uint32_t UP);

	void loop();

	int f_dev;
	std::atomic<bool> available = false;
	bool mock_data;

	inline static constexpr uint8_t osr = BMP180_OSR_8;
	static constexpr std::string_view log_name = "BMP180";

	struct Calibration {
		int16_t AC1, AC2, AC3;
		uint16_t AC4, AC5, AC6;
		int16_t B1, B2;
		int16_t MB, MC, MD;
	};

	Calibration calib{};

	mutable std::mutex data_mutex;
	long temperature{0};
	long pressure{0};
};

} // namespace telemetry
