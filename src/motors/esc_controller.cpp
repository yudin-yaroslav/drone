#include "esc_controller.hpp"

namespace motors {

void ESCController::set_target_tilt(const Vec2 &tilt) { target_tilt = tilt; }

void ESCController::loop() {
	using clock = std::chrono::steady_clock;

	Vec2 prev_error = Vec2::Zero();
	Vec2 integral = Vec2::Zero();

	auto prev_time = clock::now();

	while (true) {
		auto now = clock::now();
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

		Vec2 correction = P + I + D;
		cout << "BRUH " << correction.x() << " " << correction.y() << endl;

		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}
}

} // namespace motors
