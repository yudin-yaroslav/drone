#include "esc_controller.hpp"

namespace motors {

void ESCController::set_target_tilt(const Vec2 &tilt) {
	std::lock_guard lock(data_mutex);
	target_tilt = tilt;
}

void ESCController::set_base_throttle(double new_base_throttle) {
	std::lock_guard lock(data_mutex);
	base_throttle = new_base_throttle;
}

Vec2 ESCController::get_correction() {
	std::lock_guard lock(data_mutex);
	return correction;
}

void ESCController::apply_correction() {
	std::lock_guard lock(data_mutex);

	const double roll = correction.x();
	const double pitch = correction.y();

	const double m4 = base_throttle - pitch + roll; // FL
	const double m5 = base_throttle - pitch - roll; // FR
	const double m7 = base_throttle + pitch + roll; // RL
	const double m6 = base_throttle + pitch - roll; // RR

	esc_manager->set_throttle(4, m4);
	esc_manager->set_throttle(5, m5);
	esc_manager->set_throttle(6, m6);
	esc_manager->set_throttle(7, m7);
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

			Vec2 P = K_p * error;
			Vec2 I = K_i * integral;
			Vec2 D = K_d * derivative;

			prev_error = error;

			{
				std::lock_guard lock(data_mutex);
				correction = P + I + D;
			}

			apply_correction();

			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}
	} catch (...) {
		exception_channel.push(std::current_exception());
	}
}

} // namespace motors
