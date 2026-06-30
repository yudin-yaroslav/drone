#include "esc_controller.hpp"

namespace motors {

void ESCController::set_target_tilt(const Vec2 &new_tilt) {
	std::lock_guard lock(data_mutex);
	target_tilt = new_tilt;
}

Vec2 ESCController::get_target_tilt() {
	std::lock_guard lock(data_mutex);
	return target_tilt;
}

void ESCController::set_base_throttle(double new_base_throttle) {
	std::lock_guard lock(data_mutex);
	base_throttle = new_base_throttle;
}

void ESCController::set_PID_coeffs(std::array<float, 3> new_PID_coeffs) {
	std::lock_guard lock(data_mutex);
	K_p = new_PID_coeffs[0];
	K_i = new_PID_coeffs[1];
	K_d = new_PID_coeffs[2];
}

double ESCController::get_base_throttle() {
	std::lock_guard lock(data_mutex);
	return base_throttle;
}

Vec2 ESCController::get_correction() {
	std::lock_guard lock(data_mutex);
	return correction;
}

std::array<double, 4> ESCController::get_motor_throttles() {
	std::lock_guard lock(data_mutex);
	return motor_throttles;
}

std::array<double, 3> ESCController::get_PID_coeffs() {
	std::lock_guard lock(data_mutex);
	return {K_p, K_i, K_d};
}

std::array<double, 6> ESCController::get_PID_gains() {
	std::lock_guard lock(data_mutex);
	return {P_gain.x(), P_gain.y(), I_gain.x(), I_gain.y(), D_gain.x(), D_gain.y()};
}

void ESCController::apply_correction() {
	std::lock_guard lock(data_mutex);

	esc_manager->set_throttle(0, motor_throttles[0]);
	esc_manager->set_throttle(1, motor_throttles[1]);
	esc_manager->set_throttle(2, motor_throttles[2]);
	esc_manager->set_throttle(3, motor_throttles[3]);
}

void ESCController::update_coeffs_ziegler_nichols(double K_u, double T_u) {
	K_p = 0.6*K_u;
	
	double T_i = T_u/2;
	double T_d = T_u/8;

	K_i = K_p / T_i;
	K_d = K_p * T_d;
}

void ESCController::loop(std::stop_token st) {
	try {
		Vec2 prev_error = Vec2::Zero();
		Vec2 integral = Vec2::Zero();

		auto prev_time = std::chrono::steady_clock::now();

		while (!st.stop_requested()) {
			auto now = std::chrono::steady_clock::now();
			double dt = std::chrono::duration<double>(now - prev_time).count();
			prev_time = now;

			if (dt <= 0.0) {
				dt = 1e-3;
			}

			Vec2 error = target_tilt - madgwick->get_tilt();
			error.x() = wrap_angle(error.x());
			error.y() = wrap_angle(error.y());

			integral += error * dt;

			Vec2 delta_error = error - prev_error;
			delta_error.x() = wrap_angle(delta_error.x());
			delta_error.y() = wrap_angle(delta_error.y());

			Vec2 derivative = delta_error / dt;
			{
				std::lock_guard lock(data_mutex);

				P_gain = K_p * error;
				I_gain = K_i * integral;
				D_gain = K_d * derivative;

				correction = P_gain + I_gain + D_gain;
			}
			prev_error = error;

			{
				std::lock_guard lock(data_mutex);

				const double roll = correction.x();
				const double pitch = correction.y();

				const double kx = 2.0 * com_offset.x() / arm_length;
				const double ky = 2.0 * com_offset.y() / arm_length;

				motor_throttles[0] = base_throttle * (1.0 + kx) + roll;	 // Front [t, 0]
				motor_throttles[1] = base_throttle * (1.0 + ky) + pitch; // Left  [0, t]
				motor_throttles[2] = base_throttle * (1.0 - kx) - roll;	 // Rear  [-t, 0]
				motor_throttles[3] = base_throttle * (1.0 - ky) - pitch; // Right [0, -t]

				double max_throttle = *std::max_element(motor_throttles.begin(), motor_throttles.end());
				double min_throttle = *std::min_element(motor_throttles.begin(), motor_throttles.end());

				if (max_throttle > 1.0) {
					double shift = max_throttle - 1.0;
					for (auto &th : motor_throttles)
						th -= shift;
				}
				if (min_throttle < 0.0) {
					double shift = 0.0 - min_throttle;
					for (auto &th : motor_throttles)
						th += shift;
				}

				for (auto &th : motor_throttles) {
					th = std::clamp(th, 0.0, 1.0);
				}
			}

			if (halted.load(std::memory_order_relaxed)) {
				for (int i = 0; i < 4; ++i)
					esc_manager->set_throttle(i, 0.0);
			} else {
				apply_correction();
			}

			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
	} catch (...) {
		exception_channel.push(std::current_exception());
	}
}

} // namespace motors
