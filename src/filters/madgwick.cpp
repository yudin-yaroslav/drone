// Madgwick filter
//
// https://web.enib.fr/~kerhoas/iot/reseau-de-capteurs/carte-imu-mpu9250/documents/INVENSENSE/madgwick_internal_report.pdf
//
// Conventions:
//   - SENSOR frame: MPU6050 axes.
//   - EARTH frame: right-handed frame with gravity reference along +Z.
//   orient = S E q, a unit quaternion that rotates BODY/SENSOR vectors into WORLD vectors.

#include "madgwick.hpp"
#include <chrono>

using namespace std::chrono;

namespace filters {

Madgwick::Madgwick(double beta) : beta(beta) { std::thread(&Madgwick::loop, this).detach(); }

void Madgwick::attach_accel_gyro(telemetry::MPU6050 *new_accel_gyro) {
	std::lock_guard lock(data_mutex);
	accel_gyro = new_accel_gyro;
}

void Madgwick::attach_magnetometer(telemetry::AK09911C *new_magnetometer) {
	std::lock_guard lock(data_mutex);
	magnetometer = new_magnetometer;
}

Eigen::Matrix<double, 6, 1> Madgwick::calc_func(const Quat &q, const Vec3 &a, const Vec3 &b, const Vec3 &m) {
	Eigen::Matrix<double, 6, 1> vec;

	vec[0] = 2 * (q.x() * q.z() - q.w() * q.y()) - a.x();
	vec[1] = 2 * (q.w() * q.x() + q.y() * q.z()) - a.y();
	vec[2] = 2 * (0.5 - q.x() * q.x() + q.y() * q.y()) - a.z();

	vec[3] = 2 * b.x() * (0.5 - q.y() * q.y() - q.z() * q.z()) + 2 * b.z() * (q.x() * q.z() - q.w() * q.y()) - m.x();
	vec[4] = 2 * b.x() * (q.x() * q.y() - q.w() * q.z()) + 2 * b.z() * (q.w() * q.x() + q.y() * q.z()) - m.y();
	vec[5] = 2 * b.x() * (q.w() * q.y() + q.x() * q.z()) + 2 * b.z() * (0.5 - q.x() * q.x() - q.y() * q.y()) - m.z();

	return vec;
}

Eigen::Matrix<double, 6, 4> Madgwick::calc_func_jacobian(const Quat &q, const Vec3 &b) {
	Eigen::Matrix<double, 6, 4> J;

	J.row(0) << -2 * q.z(), 2 * q.w(), -2 * q.x(), 2 * q.y();
	J.row(1) << 2 * q.y(), 2 * q.x(), 2 * q.w(), 2 * q.x();
	J.row(2) << 0, -4 * q.y(), -4 * q.z(), 0;

	J.row(3) << -2 * b.z() * q.z(), 2 * b.z() * q.w(), -4 * b.x() * q.z() - 2 * b.z() * q.x(),
		-4 * b.x() * q.w() + 2 * b.z() * q.y();
	J.row(4) << -2 * b.x() * q.w() + 2 * b.z() * q.y(), 2 * b.x() * q.z() + 2 * b.z() * q.x(),
		2 * b.x() * q.y() + 2 * b.z() * q.w(), -2 * b.x() * q.x() + 2 * b.z() * q.z();
	J.row(5) << 2 * b.x() * q.z(), 2 * b.x() * q.w() - 4 * b.z() * q.y(), 2 * b.x() * q.x() - 4 * b.z() * q.z(),
		2 * b.x() * q.y();

	return J;
}

double Madgwick::get_adaptive_beta(const Vec3 &a) {
	double error = std::abs(a.norm() - GRAVITY_ACCEL) / GRAVITY_ACCEL;

	double adaptive_beta = beta;
	if (error > 0.1) {
		adaptive_beta = beta * std::exp(-error * 10);
	}

	return adaptive_beta;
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

		Vec3 accel = accel_gyro->get_accel(); // a
		Vec3 gyro = accel_gyro->get_gyro();	  // w
		Vec3 mag = magnetometer->get_flux();  // m

		double adaptive_beta = get_adaptive_beta(accel);

		if (accel.norm() > 0)
			accel.normalize();

		if (mag.norm() > 0)
			mag.normalize();

		Vec3 h = orient * mag;
		double bx = std::sqrt(h.x() * h.x() + h.y() * h.y());
		double bz = h.z();

		Vec3 earth_mag(bx, 0, bz); // b

		Eigen::Matrix<double, 6, 1> func = calc_func(orient, accel, earth_mag, mag);
		Eigen::Matrix<double, 6, 4> Jacobian = calc_func_jacobian(orient, earth_mag);
		Eigen::Vector4d gradient = Jacobian.transpose() * func;
		gradient.normalize();

		Quat gyro_quat(0, gyro.x(), gyro.y(), gyro.z());
		Quat orient_dot_estimated;
		orient_dot_estimated.coeffs() = 0.5 * (orient * gyro_quat).coeffs();

		Eigen::Vector4d orient_dot_total = orient_dot_estimated.coeffs() - (adaptive_beta * gradient);

		orient.coeffs() += orient_dot_total * dt;
		orient.normalize();
	}
}

const Quat Madgwick::get_orient() const {
	std::lock_guard lock(data_mutex);
	return orient;
}

} // namespace filters
