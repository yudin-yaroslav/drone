// MPU6050
//
// See the datasheet:
// https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf

#pragma once

#include "utils.hpp"
#include <fmt/core.h>
#include <gpiod.hpp>
#include <mutex>
#include <optional>
#include <utility>
#include "AK09911C.hpp"

namespace telemetry {

// Data Registers
#define MPU6050_ADDR 0x68

#define MPU6050_ACCEL_X_MSB 0x3b
#define MPU6050_ACCEL_X_LSB 0x3c
#define MPU6050_ACCEL_Y_MSB 0x3d
#define MPU6050_ACCEL_Y_LSB 0x3e
#define MPU6050_ACCEL_Z_MSB 0x3f
#define MPU6050_ACCEL_Z_LSB 0x40

#define MPU6050_GYRO_X_MSB 0x43
#define MPU6050_GYRO_X_LSB 0x44
#define MPU6050_GYRO_Y_MSB 0x45
#define MPU6050_GYRO_Y_LSB 0x46
#define MPU6050_GYRO_Z_MSB 0x47
#define MPU6050_GYRO_Z_LSB 0x48

// Config Registers
#define MPU6050_PWR_MGMT_1 0x6b
#define MPU6050_CONFIG 0x1a
#define MPU6050_SMPLRT_DIV 0x19
#define MPU6050_GYRO_CONFIG_ADDR 0x1b
#define MPU6050_ACCEL_CONFIG_ADDR 0x1c
#define MPU6050_RESET 0x68
#define MPU6050_RESET_BIT 0b00000111
#define MPU6050_WIA 0x75

// Configs
#define MPU6050_GYRO_RANGE 0
//	0	+/- 250 degrees/second
//	1	+/- 500 degrees/second
//	2	+/- 1000 degrees/second
//	3	+/- 2000 degrees/second

#define MPU6050_ACCEL_RANGE 1
//	0	+/- 2g
//	1	+/- 4g
//	2	+/- 8g
//	3	+/- 16g

#if MPU6050_GYRO_RANGE == 1
#define MPU6050_GYRO_SENS 65.5
#define MPU6050_GYRO_CONFIG 0b00001000
#elif MPU6050_GYRO_RANGE == 2
#define MPU6050_GYRO_SENS 32.8
#define MPU6050_GYRO_CONFIG 0b00010000
#elif MPU6050_GYRO_RANGE == 3
#define MPU6050_GYRO_SENS 16.4
#define MPU6050_GYRO_CONFIG 0b00011000
#else
#define MPU6050_GYRO_SENS 131.0
#define MPU6050_GYRO_CONFIG 0b00000000
#endif
#undef MPU6050_GYRO_RANGE

#if MPU6050_ACCEL_RANGE == 1
#define MPU6050_ACCEL_SENS 8192.0
#define MPU6050_ACCEL_CONFIG 0b00001000
#elif MPU6050_ACCEL_RANGE == 2
#define MPU6050_ACCEL_SENS 4096.0
#define MPU6050_ACCEL_CONFIG 0b00010000
#elif MPU6050_ACCEL_RANGE == 3
#define MPU6050_ACCEL_SENS 2048.0
#define MPU6050_ACCEL_CONFIG 0b00011000
#else
#define MPU6050_ACCEL_SENS 16384.0
#define MPU6050_ACCEL_CONFIG 0b00000000
#endif
#undef MPU6050_ACCEL_RANGE

class MPU6050 {
  public:
	MPU6050(bool mock_data = false);

	Vec3 get_accel() const;
	Vec3 get_gyro() const;
	Vec2 get_tilt() const;

	void calibrate_accel(bool load_from_file, bool save_to_file);
	void attach_magnetometer(AK09911C *new_magnetometer);

  private:
	std::optional<Eigen::Vector3i> read_raw_accel();
	std::optional<Eigen::Vector3i> read_raw_gyro();

	Vec3 calc_accel(Vec3 raw_accel) const;
	Vec3 calc_gyro(Vec3 raw_gyro) const;
	Vec2 calc_tilt(Vec3 filtered_accel) const;

	void loop();

	static constexpr std::string log_name = "MPU6050";

	AK09911C *magnetometer = nullptr;

	int f_dev;
	std::atomic<bool> calibrated = false;
	bool available = false;
	bool mock_data;

	mutable std::mutex data_mutex;
	Vec3 accel{Vec3::Zero()};
	Vec3 gyro{Vec3::Zero()};
	Vec2 tilt{Vec2::Zero()};

	Mat3 A_accel;
	Vec3 b_accel;
	Vec3 c_gyro;
	void read_calib();
	void write_calib();

	const unsigned int int_pin = 17;
};

} // namespace telemetry
