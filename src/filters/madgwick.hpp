#pragma once

#include "AK09911C.hpp"
#include "MPU6050.hpp"
#include "utils.hpp"
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace filters {

class Madgwick {
  public:
	Madgwick(double beta);

	void loop();
	const Quat get_orient() const;

	void attach_accel_gyro(telemetry::MPU6050 *new_accel_gyro);
	void attach_magnetometer(telemetry::AK09911C *new_magnetometer);

  private:
	telemetry::MPU6050 *accel_gyro = nullptr;
	telemetry::AK09911C *magnetometer = nullptr;

	mutable std::mutex data_mutex;

	Eigen::Matrix<double, 6, 1> calc_func(const Quat &q, const Vec3 &a, const Vec3 &b, const Vec3 &m);
	Eigen::Matrix<double, 6, 4> calc_func_jacobian(const Quat &q, const Vec3 &b);

	double get_adaptive_beta(const Vec3 &a);
	const double beta;

	Quat orient{0.0, 1.0, 0.0, 0.0};
};

} // namespace filters
