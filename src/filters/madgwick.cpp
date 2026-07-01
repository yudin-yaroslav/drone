// Madgwick filter
//
// https://web.enib.fr/~kerhoas/iot/reseau-de-capteurs/carte-imu-mpu9250/documents/INVENSENSE/madgwick_internal_report.pdf
//
// Conventions:
//   orient = S E q, a unit quaternion that rotates SENSOR vectors into WORLD vectors.
//   MPU6050 and AK09911C xy planes are aligned. Z+ is downwards.
//   AK09911C +X and MPU6050 +Y are collinear.
//   AK09911C +Y and MPU6050 +X are collinear.

// TODO: frequency management

#include "madgwick.hpp"

using namespace std::chrono;

namespace filters {

Madgwick::Madgwick(double beta_accel, double beta_mag, telemetry::MPU6050 *accel_gyro, telemetry::AK09911C *magnetometer,
				   ExceptionChannel &exception_channel)
	: beta_accel(beta_accel), beta_mag(beta_mag), accel_gyro(accel_gyro), magnetometer(magnetometer),
	  exception_channel(exception_channel) {
	worker = std::jthread(&Madgwick::loop, this);
}

Eigen::Matrix<double, 3, 1> Madgwick::calc_func_accel(const Quat &q, const Vec3 &a) {
	Eigen::Matrix<double, 3, 1> vec;

	vec[0] = 2 * (q.x() * q.z() - q.w() * q.y()) - a.x();
	vec[1] = 2 * (q.w() * q.x() + q.y() * q.z()) - a.y();
	vec[2] = 2 * (0.5 - q.x() * q.x() - q.y() * q.y()) - a.z();

	return vec;
}

Eigen::Matrix<double, 3, 1> Madgwick::calc_func_mag(const Quat &q, const Vec3 &b, const Vec3 &m) {
	Eigen::Matrix<double, 3, 1> vec;

	vec[0] = 2 * b.x() * (0.5 - q.y() * q.y() - q.z() * q.z()) + 2 * b.z() * (q.x() * q.z() - q.w() * q.y()) - m.x();
	vec[1] = 2 * b.x() * (q.x() * q.y() - q.w() * q.z()) + 2 * b.z() * (q.w() * q.x() + q.y() * q.z()) - m.y();
	vec[2] = 2 * b.x() * (q.w() * q.y() + q.x() * q.z()) + 2 * b.z() * (0.5 - q.x() * q.x() - q.y() * q.y()) - m.z();

	return vec;
}

Eigen::Matrix<double, 3, 4> Madgwick::calc_func_jacobian_accel(const Quat &q) {
	Eigen::Matrix<double, 3, 4> J;

	J.row(0) << -2 * q.y(), 2 * q.z(), -2 * q.w(), 2 * q.x();
	J.row(1) << 2 * q.x(), 2 * q.w(), 2 * q.z(), 2 * q.y();
	J.row(2) << 0, -4 * q.x(), -4 * q.y(), 0;

	return J;
}

Eigen::Matrix<double, 3, 4> Madgwick::calc_func_jacobian_mag(const Quat &q, const Vec3 &b) {
	Eigen::Matrix<double, 3, 4> J;

	J.row(0) << -2 * b.z() * q.y(), 2 * b.z() * q.z(), -4 * b.x() * q.y() - 2 * b.z() * q.w(),
		-4 * b.x() * q.z() + 2 * b.z() * q.x();

	J.row(1) << -2 * b.x() * q.z() + 2 * b.z() * q.x(), 2 * b.x() * q.y() + 2 * b.z() * q.w(),
		2 * b.x() * q.x() + 2 * b.z() * q.z(), -2 * b.x() * q.w() + 2 * b.z() * q.y();

	J.row(2) << 2 * b.x() * q.y(), 2 * b.x() * q.z() - 4 * b.z() * q.x(), 2 * b.x() * q.w() - 4 * b.z() * q.y(),
		2 * b.x() * q.x();

	return J;
}

double Madgwick::get_adaptive_beta_accel(const Vec3 &a) {
	double error = std::abs(a.norm() - GRAVITY_ACCEL) / GRAVITY_ACCEL;

	double adaptive_beta = beta_accel;
	if (error > 0.1) {
		adaptive_beta = beta_accel * std::exp(-error * 10);
	}

	return adaptive_beta;
}

void Madgwick::initialize_orientation() {
	if (!accel_gyro || !magnetometer)
		return;

	accel_gyro->wait_for_data();

	Vec3 accel = accel_gyro->get_accel();
	Vec3 mag = magnetometer->get_flux();

	accel = Vec3(accel.x(), -accel.y(), -accel.z());
	mag = Vec3(-mag.y(), -mag.x(), -mag.z());

	if (accel.norm() < 1e-6 || mag.norm() < 1e-6)
		return;

	accel.normalize();
	mag.normalize();

	Vec3 up = accel;

	Vec3 north = mag - up * mag.dot(up);
	if (north.norm() < 1e-6)
		return;

	north.normalize();

	Vec3 west = up.cross(north);
	west.normalize();

	Eigen::Matrix3d R;
	R.col(0) = north;
	R.col(1) = west;
	R.col(2) = up;

	Quat q(R.transpose()); 

	{
		std::lock_guard lock(data_mutex);
		orient = q.normalized();
	}
}

void Madgwick::loop(std::stop_token st) {
	using clock = std::chrono::steady_clock;

	try {
		std::this_thread::sleep_for(std::chrono::seconds(1));

		initialize_orientation();

		std::uint64_t sample_count = 0;
		auto window_start = clock::now();

		while (!st.stop_requested()) {
			static auto last_start = steady_clock::now();
			auto now = steady_clock::now();
			double dt = duration<double>(now - last_start).count();
			last_start = now;

			if (dt <= 0.0) {
				std::this_thread::sleep_for(std::chrono::milliseconds(10));
				cout << format_log("Time went backwards", LogLevel::Warning, log_name) << endl;
				continue;
			}

			if (!accel_gyro || !magnetometer) {
				std::this_thread::sleep_for(std::chrono::milliseconds(100));
				cout << format_log("No sensors attached", LogLevel::Warning, log_name) << endl;
				continue;
			}

			accel_gyro->wait_for_data();

			Vec3 accel = accel_gyro->get_accel(); // a
			Vec3 gyro = accel_gyro->get_gyro();	  // w

			accel = Vec3(accel.x(), -accel.y(), -accel.z());
			gyro = Vec3(gyro.x(), -gyro.y(), -gyro.z());

			double adaptive_beta_accel = get_adaptive_beta_accel(accel);
			double adaptive_beta_mag = beta_mag;

			if (accel.norm() > 1e-6)
				accel.normalize();
			else
				accel.setZero();

			Eigen::Matrix<double, 3, 1> func_a = calc_func_accel(orient, accel);
			Eigen::Matrix<double, 3, 4> Jacobian_a = calc_func_jacobian_accel(orient);
			Eigen::Vector4d grad_a = Jacobian_a.transpose() * func_a;
			Eigen::Vector4d grad_a_xyzw(grad_a(1), grad_a(2), grad_a(3), grad_a(0));

			if (grad_a_xyzw.norm() > 1e-6)
				grad_a_xyzw.normalize();
			else
				grad_a_xyzw.setZero();

			Quat gyro_quat(0, gyro.x(), gyro.y(), gyro.z());
			Quat orient_dot_estimated;
			orient_dot_estimated.coeffs() = 0.5 * (orient * gyro_quat).coeffs();

			Eigen::Vector4d orient_dot_total = orient_dot_estimated.coeffs() - (adaptive_beta_accel * grad_a_xyzw);

			Vec3 h;
			if (magnetometer->data_ready) {
				Vec3 mag = magnetometer->get_flux(); // m
				mag = Vec3(-mag.y(), -mag.x(), -mag.z());
				// cout << "raw mag norm = " << mag.norm() << endl;

				if (mag.norm() > 1e-6)
					mag.normalize();
				else
					mag.setZero();

				// Vec3 h = orient * mag;
				h = orient * mag;
				double bx = std::sqrt(h.x() * h.x() + h.y() * h.y());
				double bz = h.z();

				Vec3 earth_mag(bx, 0, bz); // b

				Eigen::Matrix<double, 3, 1> func_m = calc_func_mag(orient, earth_mag, mag);
				Eigen::Matrix<double, 3, 4> Jacobian_m = calc_func_jacobian_mag(orient, earth_mag);
				Eigen::Vector4d grad_m = Jacobian_m.transpose() * func_m;
				Eigen::Vector4d grad_m_xyzw(grad_m(1), grad_m(2), grad_m(3), grad_m(0));

				// cout << "mag error = " << func_m << endl;
				if (grad_m_xyzw.norm() > 1e-6)
					grad_m_xyzw.normalize();
				else
					grad_m_xyzw.setZero();

				orient_dot_total -= (adaptive_beta_mag * grad_m_xyzw);
			}

			{
				std::lock_guard lock(data_mutex);
				orient.coeffs() += orient_dot_total * dt;
				orient.normalize();
			}

			++sample_count;
			auto freq_now = clock::now();
			auto freq_elapsed = std::chrono::duration<double>(freq_now - window_start).count();
			if (freq_elapsed >= 1.0) {
				frequency_hz.store(sample_count / freq_elapsed, std::memory_order_relaxed);
				sample_count = 0;
				window_start = freq_now;
				cout << h << endl;
			}
		}
	} catch (...) {
		exception_channel.push(std::current_exception());
	}
}

const Quat Madgwick::get_orient() const {
	std::lock_guard lock(data_mutex);
	return orient;
}

const Vec2 Madgwick::get_tilt() const {
	std::lock_guard lock(data_mutex);

	double roll = std::atan2(2.0 * (orient.w() * orient.x() + orient.y() * orient.z()),
							 1.0 - 2.0 * (orient.x() * orient.x() + orient.y() * orient.y()));
	double pitch = std::asin(2.0 * (orient.w() * orient.y() - orient.z() * orient.x()));

	return {roll, pitch};
}

} // namespace filters
