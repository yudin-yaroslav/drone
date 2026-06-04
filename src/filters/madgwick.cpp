// Madgwick filter
//
// https://pear.wpi.edu/img/teaching/rbe595/fall2023/studentoutputs/p1a/huangsiyuan.pdf
//
// Conventions:
//   - BODY frame: MPU6050 axes.
//   - WORLD frame: right-handed frame with gravity reference along +Z.
//   orient = q_bw, a unit quaternion that rotates BODY/SENSOR vectors into WORLD vectors.

#include "madgwick.hpp"
#include <chrono>
#include <iostream>

using namespace std::chrono;

namespace filters {

Madgwick::Madgwick(double beta) : beta(beta) {
	std::thread(&Madgwick::loop, this).detach();
}

void Madgwick::attach_accel_gyro(telemetry::MPU6050 *new_accel_gyro) {
	std::lock_guard lock(data_mutex);
	accel_gyro = new_accel_gyro;
}

void Madgwick::attach_magnetometer(telemetry::AK09911C *new_magnetometer) {
	std::lock_guard lock(data_mutex);
	magnetometer = new_magnetometer;
}

Eigen::Vector3d Madgwick::calc_func(const Eigen::Quaterniond &q, const Eigen::Vector3d &a) {
	Eigen::Vector3d vec;
	vec << 2 * (q.x() * q.z() - q.w() * q.y()) - a.x(), 2 * (q.w() * q.x() + q.y() * q.z()) - a.y(),
		1 - 2 * (q.x() * q.x() + q.y() * q.y()) - a.z();
	return vec;
}

Eigen::Matrix<double, 3, 4> Madgwick::calc_func_jacobian(const Eigen::Quaterniond &q) {
	Eigen::Matrix<double, 3, 4> mat;
	mat << 2 * q.z(), -2 * q.w(), 2 * q.x(), -2 * q.y(), 2 * q.w(), 2 * q.z(), 2 * q.y(), 2 * q.x(), -4 * q.x(), -4 * q.y(), 0, 0;
	return mat;
}

void Madgwick::loop() {
	while (true) {
		static auto last_start = steady_clock::now();
		auto now = steady_clock::now();
		double dt = duration<double>(now - last_start).count();
		last_start = now;
    	
		if (dt <= 0.0)
			return;
    	
		Eigen::Vector3d accel = accel_gyro->get_accel();
    	
		double norm_a = accel.norm();
		double error = std::abs(norm_a - GRAVITY_ACCEL) / GRAVITY_ACCEL;
    	
		double adaptive_beta = beta;
		if (error > 0.1) {
			adaptive_beta = beta * std::exp(-error * 10);
		}
    	
		Eigen::Vector3d gyro = accel_gyro->get_gyro();
		double yaw = magnetometer->get_yaw();
    	
		Eigen::Quaterniond gyro_q(0, gyro.x(), gyro.y(), gyro.z());
		// Eigen::Quaterniond mag_q(0, mag.x(), mag.y(), mag.z());
    	
		if (accel.norm() > 0)
			accel.normalize();
    	
		Eigen::Vector3d f = calc_func(orient, accel);
		Eigen::Matrix<double, 3, 4> J = calc_func_jacobian(orient);
		Eigen::Vector4d gradient = J.transpose() * f;
		gradient.normalize();
    	
		Eigen::Quaterniond orient_dot_estimated;
		orient_dot_estimated.coeffs() = 0.5 * (orient * gyro_q).coeffs();
    	
		Eigen::Vector4d orient_dot_total = orient_dot_estimated.coeffs() - (adaptive_beta * gradient);
    	
		orient.coeffs() += orient_dot_total * dt;
		orient.normalize();
	}
}

const Eigen::Quaterniond Madgwick::get_orient() const {
	std::lock_guard lock(data_mutex);
	return orient;
}

} // namespace filters
