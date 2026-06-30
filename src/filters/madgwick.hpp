#pragma once

#include "AK09911C.hpp"
#include "MPU6050.hpp"
#include "utils.hpp"
#include <Eigen/Geometry>

namespace filters {

class Madgwick {
  public:
	static constexpr std::string_view log_name = "Madgwick";

	Madgwick(double beta_accel, double beta_mag, telemetry::MPU6050 *accel_gyro, telemetry::AK09911C *magnetometer,
			 ExceptionChannel &exception_channel);

	const Quat get_orient() const;
	const Vec2 get_tilt() const;
	double get_frequency() const { return frequency_hz.load(std::memory_order_relaxed); }

  private:
	telemetry::MPU6050 *accel_gyro = nullptr;
	telemetry::AK09911C *magnetometer = nullptr;

	void initialize_orientation();
	void loop(std::stop_token st);

	Eigen::Matrix<double, 3, 1> calc_func_accel(const Quat &q, const Vec3 &a);
	Eigen::Matrix<double, 3, 1> calc_func_mag(const Quat &q, const Vec3 &b, const Vec3 &m);

	Eigen::Matrix<double, 3, 4> calc_func_jacobian_accel(const Quat &q);
	Eigen::Matrix<double, 3, 4> calc_func_jacobian_mag(const Quat &q, const Vec3 &b);

	double get_adaptive_beta_accel(const Vec3 &a);
	const double beta_accel;
	const double beta_mag;

	Quat orient{1.0, 0.0, 0.0, 0.0};
	mutable std::mutex data_mutex;
	std::atomic<double> frequency_hz{0.0};

	std::jthread worker;
	ExceptionChannel &exception_channel;
};

} // namespace filters
