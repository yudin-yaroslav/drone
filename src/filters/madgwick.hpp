#pragma once

#include "AK09911C.hpp"
#include "MPU6050.hpp"
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "utils.hpp"

namespace filters {

class Madgwick {
  public:
	Madgwick(double beta);

	void loop();
	const Eigen::Quaterniond get_orient() const;

	void attach_accel_gyro(telemetry::MPU6050 *new_accel_gyro);
	void attach_magnetometer(telemetry::AK09911C *new_magnetometer);

  private:
	telemetry::MPU6050 *accel_gyro = nullptr;
	telemetry::AK09911C *magnetometer = nullptr;

	mutable std::mutex data_mutex;

	Vec6 calc_func(const Eigen::Quaterniond &q, const Vec3 &a, const Vec3 &m, double bx, double bz);
	Eigen::Matrix<double, 6, 4> calc_func_jacobian(const Eigen::Quaterniond &q, double bx, double bz);

	const double beta;

	Eigen::Quaterniond orient{0.0, 1.0, 0.0, 0.0};
};

} // namespace filters
