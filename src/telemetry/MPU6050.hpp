// MPU6050
//
// See the datasheet:
// https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf

#pragma once

#include "sensor.hpp"
#include <Eigen/Core>
#include <atomic>
#include <cstdint>

#define GRAVITY_ACCEL 9.80665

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

#define MPU6050_ACCEL_RANGE 0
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

class MPU6050 : public Sensor {
  public:
	MPU6050(bool calibrate = false, bool run_update_thread = true);
	bool reset() override;

	const Eigen::Vector3d get_accel() const;
	const Eigen::Vector3d get_gyro() const;

  private:
	void set_config();

	void read_raw_accel();
	void read_raw_gyro();

	void calc_accel();
	void calc_gyro();

	void calc_offsets();
	void write_offsets();
	void read_offsets();

	void update();

	int f_dev;

	uint8_t raw_buf[6];

	float raw_x, raw_y, raw_z;
	std::atomic<double> x{0.0}, y{0.0}, z{0.0};

	float raw_roll, raw_pitch, raw_yaw;
	std::atomic<double> roll{0.0}, pitch{0.0}, yaw{0.0};

	float ax_off = 0.0f;
	float ay_off = 0.0f;
	float az_off = 0.0f;

	float gx_off = 0.0f;
	float gy_off = 0.0f;
	float gz_off = 0.0f;
};

} // namespace telemetry
