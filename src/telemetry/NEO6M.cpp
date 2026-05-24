#include "NEO6M.hpp"
#include <chrono>
#include <thread>

namespace telemetry {

NEO6M::NEO6M(bool run_update_thread) : gen(rd()), dist(-0.5f, 0.5f) {
	log_name = "MPU6050";

	state = HealthState::OK;

	if (run_update_thread) {
		std::thread(&NEO6M::update, this).detach();
	}
}

void NEO6M::update() {
	while (1) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));

		x = dist(gen);
		y = dist(gen);
	}
}

bool NEO6M::reset() { return true; }

const Eigen::Vector2d NEO6M::get_location() const { return Eigen::Vector2d(x, y); }

} // namespace telemetry
