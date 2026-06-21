// BMP180
//
// See the datasheet:
// https://cdn-shop.adafruit.com/datasheets/BST-BMP180-DS000-09.pdf

#pragma once

#include "utils.hpp"

namespace telemetry {

class BMP180 {
  public:
	static constexpr std::uint8_t addr = 0x77;

	static constexpr std::uint8_t chip_id_addr = 0xd0;
	static constexpr std::uint8_t chip_id_correct = 0x55;
	static constexpr std::uint8_t control_addr = 0xf4;

	static constexpr std::uint8_t calib_addr = 0xaa;
	static constexpr std::size_t calib_length = 22;

	static constexpr std::uint8_t temperature_msb = 0xf6;
	static constexpr std::uint8_t temperature_lsb = 0xf7;
	static constexpr std::uint8_t pressure_msb = 0xf6;
	static constexpr std::uint8_t pressure_lsb = 0xf7;
	static constexpr std::uint8_t pressure_xlsb = 0xf8;

	enum class Oversampling : std::uint8_t {
		X1 = 0b00,
		X2 = 0b01,
		X4 = 0b10,
		X8 = 0b11,
	};

	static constexpr Oversampling osr = Oversampling::X8;

	static constexpr std::string_view log_name = "BMP180";

	BMP180(bool enabled, ExceptionChannel &exception_channel);
	~BMP180();

	double get_temperature() const;
	double get_pressure() const;
	double get_altitude();

  private:
	void read_calib();

	std::optional<uint32_t> read_raw_temperature();
	std::optional<uint32_t> read_raw_pressure();

	long calc_temperature(uint32_t UT);
	long calc_pressure(uint32_t UT, uint32_t UP);

	void loop(std::stop_token st);

	int f_dev{-1};
	std::atomic<bool> available{false};
	std::atomic<bool> mock_data{false};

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

	std::jthread worker;
	ExceptionChannel &exception_channel;
};
} // namespace telemetry
