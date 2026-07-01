#include "esc_controller.hpp"

namespace motors {

void ESCController::set_desired_tilt(const Vec2 &new_tilt) {
	std::lock_guard lock(data_mutex);
	desired_tilt = new_tilt;
}

void ESCController::set_base_throttle(double new_base_throttle) {
	std::lock_guard lock(data_mutex);
	base_throttle = new_base_throttle;
}

void ESCController::set_tilt_PID_coeffs(const std::array<double, 3> &coeffs) {
	std::lock_guard lock(data_mutex);
	tilt_K_p = coeffs[0];
	tilt_K_i = coeffs[1];
	tilt_K_d = coeffs[2];
}

void ESCController::set_rate_PID_coeffs(const std::array<double, 3> &coeffs) {
	std::lock_guard lock(data_mutex);
	rate_K_p = coeffs[0];
	rate_K_i = coeffs[1];
	rate_K_d = coeffs[2];
}

Vec2 ESCController::get_desired_tilt() {
	std::lock_guard lock(data_mutex);
	return desired_tilt;
}

double ESCController::get_base_throttle() {
	std::lock_guard lock(data_mutex);
	return base_throttle;
}

std::array<double, 3> ESCController::get_tilt_PID_coeffs() {
	std::lock_guard lock(data_mutex);
	return {tilt_K_p, tilt_K_i, tilt_K_d};
}

std::array<double, 3> ESCController::get_rate_PID_coeffs() {
	std::lock_guard lock(data_mutex);
	return {rate_K_p, rate_K_i, rate_K_d};
}

Vec2 ESCController::get_desired_rate() {
	std::lock_guard lock(data_mutex);
	return desired_rate;
}

std::array<double, 4> ESCController::get_motor_throttles() {
	std::lock_guard lock(data_mutex);
	return motor_throttles;
}

void ESCController::apply_correction() {
	std::array<double, 4> throttles;

	{
		std::lock_guard lock(data_mutex);
		throttles = motor_throttles;
	}

	for (int i = 0; i < 4; ++i) {
		esc_manager->set_throttle(i, throttles[i]);
	}
}

void ESCController::set_halted(bool value) { halted.store(value, std::memory_order_relaxed); }
bool ESCController::is_halted() const { return halted.load(std::memory_order_relaxed); }

void ESCController::loop(std::stop_token st) {
	try {
		auto prev_time = std::chrono::steady_clock::now();

		while (!st.stop_requested()) {
			auto now = std::chrono::steady_clock::now();
			double dt = std::chrono::duration<double>(now - prev_time).count();
			prev_time = now;

			if (dt <= 0.0) {
				cout << format_log("Time went backwards", LogLevel::Warning, log_name) << endl;
				dt = 1e-6;
			}

			if (halted.load(std::memory_order_relaxed)) {
				tilt_integral = Vec2::Zero();
				tilt_prev_error = Vec2::Zero();
				rate_integral = Vec2::Zero();
				rate_prev_error = Vec2::Zero();

				{
					std::lock_guard lock(data_mutex);
					desired_rate = Vec2::Zero();
					correction = Vec2::Zero();
					motor_throttles = {0.0, 0.0, 0.0, 0.0};
				}

				for (int i = 0; i < 4; ++i)
					esc_manager->set_throttle(i, 0.0);
			} else {
				Vec2 local_desired_tilt;
				double local_base_throttle;

				{
					std::lock_guard lock(data_mutex);
					local_desired_tilt = desired_tilt;
					local_base_throttle = base_throttle;
				}

				Vec2 current_tilt = madgwick->get_tilt();

				Vec2 tilt_error = local_desired_tilt - current_tilt;
				tilt_error.x() = wrap_angle(tilt_error.x());
				tilt_error.y() = wrap_angle(tilt_error.y());

				// Vec2 local_desired_rate = update_tilt_pid(tilt_error, dt);
				Vec2 local_desired_rate = {0.0, 3.14159};
				local_desired_rate.x() = std::clamp(local_desired_rate.x(), -max_desired_rate, max_desired_rate);
				local_desired_rate.y() = std::clamp(local_desired_rate.y(), -max_desired_rate, max_desired_rate);

				Vec2 current_rate = gyro->get_gyro_tilt();
				Vec2 rate_error = local_desired_rate - current_rate;

				Vec2 local_correction = update_rate_pid(rate_error, dt);

				const double roll = local_correction.x();
				const double pitch = local_correction.y();

				const double kx = 2.0 * com_offset.x() / arm_length;
				const double ky = 2.0 * com_offset.y() / arm_length;

				std::array<double, 4> desired_thrusts;
				desired_thrusts[0] = local_base_throttle * (1.0 + kx) - pitch;
				desired_thrusts[1] = local_base_throttle * (1.0 + ky) + roll;
				desired_thrusts[2] = local_base_throttle * (1.0 - kx) + pitch;
				desired_thrusts[3] = local_base_throttle * (1.0 - ky) - roll;

				double max_thrust = *std::max_element(desired_thrusts.begin(), desired_thrusts.end());
				double min_thrust = *std::min_element(desired_thrusts.begin(), desired_thrusts.end());

				if (max_thrust > 1.0) {
					double shift = max_thrust - 1.0;
					for (auto &th : desired_thrusts)
						th -= shift;
				}
				if (min_thrust < 0.0) {
					double shift = 0.0 - min_thrust;
					for (auto &th : desired_thrusts)
						th += shift;
				}

				for (int i = 0; i < 4; ++i) {
					double clamped_thrust = std::clamp(desired_thrusts[i], 0.0, 1.0);
					motor_throttles[i] = std::clamp(thrust_to_throttle(clamped_thrust), 0.0, 1.0);
				}

				std::array<double, 4> local_motor_throttles;

				for (int i = 0; i < 4; ++i) {
					double thrust = std::clamp(desired_thrusts[i], 0.0, 1.0);
					local_motor_throttles[i] = std::clamp(thrust_to_throttle(thrust), 0.0, 1.0);
				}

				{
					std::lock_guard lock(data_mutex);

					desired_rate = local_desired_rate;
					correction = local_correction;

					motor_throttles = local_motor_throttles;
				}

				apply_correction();
			}

			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
	} catch (...) {
		exception_channel.push(std::current_exception());
	}
}
double ESCController::throttle_to_thrust(double value) { return quadratic_a * value * value + quadratic_b * value + quadratic_c; }

double ESCController::thrust_to_throttle(double target_thrust) {
	double discriminant = (quadratic_b * quadratic_b) - (4.0 * quadratic_a * (quadratic_c - target_thrust));

	if (discriminant < 0.0)
		return 0.0;

	return (-quadratic_b + std::sqrt(discriminant)) / (2.0 * quadratic_a);
}

Vec2 ESCController::update_tilt_pid(const Vec2 &tilt_error, double dt) {
	tilt_integral += tilt_error * dt;
	clamp_vec(tilt_integral, -tilt_integral_limit, tilt_integral_limit);

	Vec2 derivative = (tilt_error - tilt_prev_error) / dt;
	tilt_prev_error = tilt_error;

	return {tilt_K_p * tilt_error.x() + tilt_K_i * tilt_integral.x() + tilt_K_d * derivative.x(),
			tilt_K_p * tilt_error.y() + tilt_K_i * tilt_integral.y() + tilt_K_d * derivative.y()};
}

Vec2 ESCController::update_rate_pid(const Vec2 &rate_error, double dt) {
	rate_integral += rate_error * dt;
	clamp_vec(rate_integral, -rate_integral_limit, rate_integral_limit);

	Vec2 derivative = (rate_error - rate_prev_error) / dt;
	rate_prev_error = rate_error;

	return {rate_K_p * rate_error.x() + rate_K_i * rate_integral.x() + rate_K_d * derivative.x(),
			rate_K_p * rate_error.y() + rate_K_i * rate_integral.y() + rate_K_d * derivative.y()};
}

} // namespace motors
