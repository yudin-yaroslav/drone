// AK09911C
//
// See the datasheet:
// https://www.allelcoelec.com/datasheets.b7/AK09911C.pdf?srsltid=AfmBOopB7wUiz_fYuzZHQEyx_0QNx4thF6Imxj84beRCzpXRru6FTRlx
//
// BUG: completely unstable compass readings

#pragma once

#include <Eigen/Core>
#include <atomic>
#include <cstdint>
#include <sensor.hpp>

// I2C address
#define AK09911C_ADDR 0x0D

// WHO_AM_I
#define AK09911C_WIA1 0x00
#define AK09911C_WIA2 0x01
#define AK09911C_WIA1_VALUE 0x48
#define AK09911C_WIA2_VALUE 0x05

// Status
#define AK09911C_ST1 0x10
#define AK09911C_ST2 0x18
#define AK09911C_SRST_BIT 0
#define AK09911C_DRDY_BIT 0
#define AK09911C_HOFL_BIT 3

// Data output
#define AK09911C_HXL 0x11
#define AK09911C_HXH 0x12
#define AK09911C_HYL 0x13
#define AK09911C_HYH 0x14
#define AK09911C_HZL 0x15
#define AK09911C_HZH 0x16

// Control
#define AK09911C_CNTL2 0x31
#define AK09911C_CNTL3 0x32

// Modes
#define AK09911C_MODE_POWER_DOWN 0x00
#define AK09911C_MODE_SINGLE_MEAS 0x01
#define AK09911C_MODE_CONT_10HZ 0x02
#define AK09911C_MODE_CONT_20HZ 0x04
#define AK09911C_MODE_CONT_50HZ 0x06
#define AK09911C_MODE_CONT_100HZ 0x08

namespace telemetry {

class AK09911C : public Sensor {
  public:
	AK09911C(bool run_update_thread = true);
	bool reset() override;

	const Eigen::Vector3d get_flux_density() const;

  private:
	bool read_flux_density();

	void read_calib();
	void update();

	int f_dev;

	uint8_t raw_buf[6];

	Eigen::Matrix3d calib_A = Eigen::Matrix3d::Identity();
	Eigen::Vector3d calib_B = Eigen::Vector3d::Zero();

	std::atomic<double> x{0}, y{0}, z{0};

	bool flux_initialized = false;
	Eigen::Vector3d flux_density;
};

} // namespace telemetry
