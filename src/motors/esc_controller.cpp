#include "esc_controller.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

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
	static std::atomic<bool> safe_forever = false;

	{
		std::lock_guard lock(data_mutex);
		throttles = motor_throttles;
	}

	if (safe_mode) {
		for (double &throttle : throttles) {
			if (throttle > 0.85) {
				cout << format_log("Safe mode activated because throttle > max_throttle", LogLevel::Warning, log_name) << endl;
				safe_forever = true;
				break;
			} else if (throttle > 0.65) {
				cout << format_log("The throttle exceeded the recommended value, throttle=" + std::to_string(throttle), LogLevel::Debug, log_name) << endl;
				throttle = 0.65;
			}
		}
	}

	constexpr double max_roll = M_PI / 2.0;

	double sinr_cosp = 2.0 * (orient.w() * orient.x() + orient.y() * orient.z());
	double cosr_cosp = 1.0 - 2.0 * (orient.x() * orient.x() + orient.y() * orient.y());
	double roll = std::atan2(sinr_cosp, cosr_cosp);
	
	if (std::abs(roll) > max_roll) {
		cout << format_log("Safe mode activated because |roll| > max_roll", LogLevel::Warning, log_name) << endl;
		safe_forever = true;
	}

	if (safe_forever) {
		for (int i = 0; i < 4; ++i) {
			esc_manager->disable_channel(i);
		}
		return;
	}

	for (int i = 0; i < 4; ++i) {
		esc_manager->set_throttle(i, throttles[i]);
	}
}

void ESCController::reset_safe_mode() { safe_mode = false; }

void ESCController::set_halted(bool value) { halted.store(value, std::memory_order_relaxed); }

bool ESCController::is_halted() const { return halted.load(std::memory_order_relaxed); }

void ESCController::loop(std::stop_token st) {
	try {
		auto prev_time = std::chrono::steady_clock::now();
		bool was_halted = true;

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
				rate_integral = Vec2::Zero();

				was_halted = true;

				{
					std::lock_guard lock(data_mutex);
					desired_rate = Vec2::Zero();
					correction = Vec2::Zero();
					motor_throttles = {0.0, 0.0, 0.0, 0.0};
				}

				for (int i = 0; i < 4; ++i) {
					esc_manager->set_throttle(i, 0.0);
				}
			} else {
				Vec2 local_desired_tilt;
				Vec2 local_desired_rate;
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

				if (was_halted) {
					tilt_prev_error = tilt_error;
				}

				Vec2 local_correction;

				if (control_mode.load(std::memory_order_relaxed) == ControlMode::Cascaded) {
					Vec2 desired_rate_cmd = update_tilt_pid(tilt_error, dt);
					desired_rate_cmd.x() = std::clamp(desired_rate_cmd.x(), -max_desired_rate, max_desired_rate);
					desired_rate_cmd.y() = std::clamp(desired_rate_cmd.y(), -max_desired_rate, max_desired_rate);

					Vec2 current_rate = gyro->get_gyro_tilt();
					Vec2 rate_error = desired_rate_cmd - current_rate;

					if (was_halted) {
						rate_prev_error = rate_error;
					}

					local_correction = update_rate_pid(rate_error, dt);
					local_desired_rate = desired_rate_cmd;
				} else {
					local_correction = update_tilt_pid(tilt_error, dt);
					local_desired_rate = Vec2::Zero();
				}

				was_halted = false;

				const double roll = local_correction.x();
				const double pitch = local_correction.y();

				const double kx = 2.0 * com_offset.x() / arm_length;
				const double ky = 2.0 * com_offset.y() / arm_length;

				std::array<double, 4> local_motor_throttles = {
					(local_base_throttle * (1.0 + kx)) - pitch, (local_base_throttle * (1.0 + ky)) + roll,
					(local_base_throttle * (1.0 - kx)) + pitch, (local_base_throttle * (1.0 - ky)) - roll};

				double max_throttle = local_motor_throttles[0];
				double min_throttle = local_motor_throttles[0];
				for (int i = 1; i < 4; ++i) {
					max_throttle = std::max(max_throttle, local_motor_throttles[i]);
					min_throttle = std::min(min_throttle, local_motor_throttles[i]);
				}

				if (max_throttle > 1.0) {
					double overflow = max_throttle - 1.0;
					for (int i = 0; i < 4; ++i) {
						local_motor_throttles[i] -= overflow;
					}
				}

				min_throttle = local_motor_throttles[0];
				for (int i = 1; i < 4; ++i) {
					min_throttle = std::min(min_throttle, local_motor_throttles[i]);
				}

				if (min_throttle < 0.0) {
					double underflow = 0.0 - min_throttle;
					for (int i = 0; i < 4; ++i) {
						local_motor_throttles[i] += underflow;
					}
				}

				for (int i = 0; i < 4; ++i) {
					local_motor_throttles[i] = std::clamp(local_motor_throttles[i], 0.0, 1.0);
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

double ESCController::throttle_to_thrust(double throttle) {
    if (throttle <= 0.0) return 0.0;

    // Thrust = a*throttle^2 + b*throttle + c
    double thrust = (quadratic_a * throttle * throttle) + 
                    (quadratic_b * throttle) + 
                    quadratic_c;

    return std::max(0.0, thrust);
}

double ESCController::thrust_to_throttle(double thrust) {
    if (thrust <= 0.0) return 0.0;

    // Throttle = (-b + sqrt(b^2 - 4a(c - thrust))) / (2a)
    constexpr double b_sq_minus_4ac = (quadratic_b * quadratic_b) - (4.0 * quadratic_a * quadratic_c);
    constexpr double two_a          = 2.0 * quadratic_a;
    constexpr double four_a         = 4.0 * quadratic_a;

    double discriminant = b_sq_minus_4ac + (four_a * thrust);
    if (discriminant <= 0.0) return 0.0;

    double throttle = (-quadratic_b + std::sqrt(discriminant)) / two_a;

    return std::clamp(throttle, 0.0, 1.0);
}

Vec2 ESCController::update_tilt_pid(const Vec2 &tilt_error, double dt) {
	constexpr double dt_min = 1e-9;
	if (dt <= dt_min) {
		return {0.0, 0.0};
	}

	auto update_axis = [&](double error, double prev_error, double &integral) -> double {
		double derivative = (error - prev_error) / dt;

		double p = tilt_K_p * error;
		double i = tilt_K_i * integral;
		double d = tilt_K_d * derivative;

		double pid_unsat = p + i + d;
		double total_unsat = base_throttle + pid_unsat;
		double total_sat = std::clamp(total_unsat, 0.0, 1.0);

		bool saturating_high = (total_unsat >= 1.0) && (error > 0.0);
		bool saturating_low = (total_unsat <= 0.0) && (error < 0.0);

		if (!saturating_high && !saturating_low) {
			integral += error * dt;
			integral = std::clamp(integral, -tilt_integral_limit, tilt_integral_limit);
		}

		double output = tilt_K_p * error + tilt_K_i * integral + tilt_K_d * derivative;

		(void)total_sat;
		return output;
	};

	Vec2 output;
	output.x() = update_axis(tilt_error.x(), tilt_prev_error.x(), tilt_integral.x());
	output.y() = update_axis(tilt_error.y(), tilt_prev_error.y(), tilt_integral.y());

	tilt_prev_error = tilt_error;

	cout << tilt_integral << endl;
	return output;
}

Vec2 ESCController::update_rate_pid(const Vec2 &rate_error, double dt) {
	rate_integral += rate_error * dt;
	clamp_vec(rate_integral, -rate_integral_limit, rate_integral_limit);

	Vec2 derivative = (rate_error - rate_prev_error) / dt;
	rate_prev_error = rate_error;

	return {rate_K_p * rate_error.x() + rate_K_i * rate_integral.x() + rate_K_d * derivative.x(),
			rate_K_p * rate_error.y() + rate_K_i * rate_integral.y() + rate_K_d * derivative.y()};
}

void ESCController::set_control_mode(ControlMode mode) { control_mode.store(mode, std::memory_order_relaxed); }

ControlMode ESCController::get_control_mode() const { return control_mode.load(std::memory_order_relaxed); }

} // namespace motors
