// MPU6050
//
// See the datasheet:
// https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf

#pragma once

#include "utils.hpp"
#include <condition_variable>
#include <gpiod.hpp>

namespace telemetry {

class MPU6050 {
  public:
	enum class GyroRange : std::uint8_t {
		Dps250 = 0,
		Dps500 = 1,
		Dps1000 = 2,
		Dps2000 = 3,
	};

	enum class AccelRange : std::uint8_t {
		G2 = 0,
		G4 = 1,
		G8 = 2,
		G16 = 3,
	};

	static constexpr std::uint8_t addr = 0x68;

	static constexpr std::uint8_t accel_x_msb = 0x3b;
	static constexpr std::uint8_t accel_x_lsb = 0x3c;
	static constexpr std::uint8_t accel_y_msb = 0x3d;
	static constexpr std::uint8_t accel_y_lsb = 0x3e;
	static constexpr std::uint8_t accel_z_msb = 0x3f;
	static constexpr std::uint8_t accel_z_lsb = 0x40;

	static constexpr std::uint8_t gyro_x_msb = 0x43;
	static constexpr std::uint8_t gyro_x_lsb = 0x44;
	static constexpr std::uint8_t gyro_y_msb = 0x45;
	static constexpr std::uint8_t gyro_y_lsb = 0x46;
	static constexpr std::uint8_t gyro_z_msb = 0x47;
	static constexpr std::uint8_t gyro_z_lsb = 0x48;

	static constexpr std::uint8_t pwr_mgmt_1 = 0x6b;
	static constexpr std::uint8_t config = 0x1a;
	static constexpr std::uint8_t smplrt_div = 0x19;
	static constexpr std::uint8_t gyro_config_addr = 0x1b;
	static constexpr std::uint8_t accel_config_addr = 0x1c;
	static constexpr std::uint8_t reset = 0x68;
	static constexpr std::uint8_t reset_bit = 0b00000111;
	static constexpr std::uint8_t wia_addr = 0x75;

	static constexpr GyroRange gyro_range = GyroRange::Dps1000;
	static constexpr AccelRange accel_range = AccelRange::G4;

	static constexpr double gyro_sens = gyro_range == GyroRange::Dps500	   ? 65.5
										: gyro_range == GyroRange::Dps1000 ? 32.8
										: gyro_range == GyroRange::Dps2000 ? 16.4
																		   : 131.0;

	static constexpr std::uint8_t gyro_config = gyro_range == GyroRange::Dps500	   ? 0b00001000
												: gyro_range == GyroRange::Dps1000 ? 0b00010000
												: gyro_range == GyroRange::Dps2000 ? 0b00011000
																				   : 0b00000000;

	static constexpr double accel_sens = accel_range == AccelRange::G4	  ? 8192.0
										 : accel_range == AccelRange::G8  ? 4096.0
										 : accel_range == AccelRange::G16 ? 2048.0
																		  : 16384.0;

	static constexpr std::uint8_t accel_config = accel_range == AccelRange::G4	  ? 0b00001000
												 : accel_range == AccelRange::G8  ? 0b00010000
												 : accel_range == AccelRange::G16 ? 0b00011000
																				  : 0b00000000;
	static constexpr unsigned int int_pin = 17;

	static constexpr std::string_view log_name = "MPU6050";

	MPU6050(bool enabled, ExceptionChannel &exception_channel);
	~MPU6050();

	Vec3 get_accel() const;
	Vec3 get_gyro() const;
	double get_frequency() const { return frequency_hz.load(std::memory_order_relaxed); }
	Vec2 get_gyro_tilt() const;

	void calibrate_accel(bool load_from_file, bool save_to_file);
	void calibrate_gyro();

	std::condition_variable cv;
	mutable bool data_ready{false};
	void wait_for_data();

  private:
	std::optional<Eigen::Vector3i> read_raw_accel();
	std::optional<Eigen::Vector3i> read_raw_gyro();

	Vec3 calc_accel(Vec3 raw_accel) const;
	Vec3 calc_gyro(Vec3 raw_gyro) const;

	void loop(std::stop_token st);

	int f_dev{-1};
	std::atomic<bool> mock_data;
	std::atomic<double> frequency_hz{0.0};

	mutable std::mutex data_mutex;
	Vec3 accel{Vec3::Zero()};
	Vec3 gyro{Vec3::Zero()};

	Mat3 A_accel;
	Vec3 b_accel;
	Vec3 c_gyro;
	std::atomic<bool> calibrated{false};
	void read_calib();
	void write_calib();

	std::jthread worker;
	ExceptionChannel &exception_channel;
};

} // namespace telemetry
