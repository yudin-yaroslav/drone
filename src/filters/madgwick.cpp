// Madgwick filter
//
// https://pear.wpi.edu/img/teaching/rbe595/fall2023/studentoutputs/p1a/huangsiyuan.pdf
//
// Conventions:
//   - SENSOR frame: MPU6050 axes.
//   - EARTH frame: right-handed frame with gravity reference along +Z.
//   orient = S E q, a unit quaternion that rotates BODY/SENSOR vectors into WORLD vectors.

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

Vec6 Madgwick::calc_func(const Eigen::Quaterniond &q, const Vec3 &a, const Vec3 &m, double bx, double bz) {
	Vec6 vec;

	vec[0] = 2 * (q.x() * q.z() - q.w() * q.y()) - a.x();
	vec[1] = 2 * (q.w() * q.x() + q.y() * q.z()) - a.y();
	vec[2] = 1 - 2 * (q.x() * q.x() + q.y() * q.y()) - a.z();

	vec[3] =
		2 * bx * (0.5 - q.y() * q.y() - q.z() * q.z()) +
		2 * bz * (q.x() * q.z() - q.w() * q.y()) -
		m.x();
	
	vec[4] =
		2 * bx * (q.x() * q.y() - q.w() * q.z()) +
		2 * bz * (q.w() * q.x() + q.y() * q.z()) -
		m.y();
	
	vec[5] =
		2 * bx * (q.w() * q.y() + q.x() * q.z()) +
		2 * bz * (0.5 - q.x() * q.x() - q.y() * q.y()) -
		m.z();

	return vec;
}

Eigen::Matrix<double, 6, 4> Madgwick::calc_func_jacobian(const Eigen::Quaterniond &q, double bx, double bz) {
	Eigen::Matrix<double, 6, 4> J;

	J <<
		// Gravity part
		 2*q.z(),  -2*q.w(),   2*q.x(),   -2*q.y(),
		 2*q.w(),   2*q.z(),   2*q.y(),    2*q.x(),
		-4*q.x(),  -4*q.y(),   0,          0,

		// Magnetic part
		-2*bz*q.y(),
		 2*bz*q.z(),
		-4*bx*q.y() - 2*bz*q.w(),
		-4*bx*q.z() + 2*bz*q.x(),

		-2*bx*q.z() + 2*bz*q.x(),
		 2*bx*q.y() + 2*bz*q.w(),
		 2*bx*q.x() + 2*bz*q.z(),
		-2*bx*q.w() + 2*bz*q.y(),

		 2*bx*q.y(),
		 2*bx*q.z() - 4*bz*q.x(),
		 2*bx*q.w() - 4*bz*q.y(),
		 2*bx*q.x();

	return J;
}

void Madgwick::loop() {
	std::this_thread::sleep_for(std::chrono::seconds(1));

	while (true) {
		static auto last_start = steady_clock::now();
		auto now = steady_clock::now();
		double dt = duration<double>(now - last_start).count();
		last_start = now;
    	
		if (dt <= 0.0)
			continue;
    	
		Vec3 accel = accel_gyro->get_accel();
		Vec3 gyro = accel_gyro->get_gyro();
		Vec3 mag = magnetometer->get_flux();
    	
		double norm_a = accel.norm();
		double norm_m = mag.norm();

		double error = std::abs(norm_a - GRAVITY_ACCEL) / GRAVITY_ACCEL;    	
		double adaptive_beta = beta;
		if (error > 0.1) {
			adaptive_beta = beta * std::exp(-error * 10);
		}
		
		if (norm_a > 0)
			accel.normalize();

		if (norm_m > 0)
			mag.normalize();
    	
		Vec3 h = orient * mag;
		double bx = std::sqrt(h.x() * h.x() + h.y() * h.y());
		double bz = h.z();

		Vec6 f = calc_func(orient, accel, mag, bx, bz);
		Eigen::Matrix<double, 6, 4> J = calc_func_jacobian(orient, bx, bz);
		Eigen::Vector4d gradient = J.transpose() * f;
		gradient.normalize();
    	
		Eigen::Quaterniond gyro_q(0, gyro.x(), gyro.y(), gyro.z());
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
