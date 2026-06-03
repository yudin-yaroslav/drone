#pragma once

#include "AK09911C.hpp"
#include "MPU6050.hpp"
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace filters {

class Madgwick {
  public:
	Madgwick(telemetry::MPU6050 *mpu6050, telemetry::AK09911C *ak09911c, double beta);

	void update();
	const Eigen::Quaterniond get_orient() const { return orient; };
	const double get_heading() const { return heading; }

  private:
	telemetry::MPU6050 *mpu6050;
	telemetry::AK09911C *ak09911c;

	Eigen::Vector3d calc_func(const Eigen::Quaterniond &q, const Eigen::Vector3d &a);
	Eigen::Matrix<double, 3, 4> calc_func_jacobian(const Eigen::Quaterniond &q);

	const double beta;

	Eigen::Quaterniond orient{0.0, 1.0, 0.0, 0.0};
	double heading = 0.0;
};

} // namespace filters
