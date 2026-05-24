#include "sensor.hpp"

// TODO: send to the telemetry logger
// TODO: return to OK mode
// TODO: shared static dt

namespace telemetry {

void Sensor::handle_warning(const std::string &msg) {
	std::cout << "\033[33m" << "WARNING at " + log_name + ": " + msg << "\033[0m" << std::endl;

	state = HealthState::WARNING;

	if (!reset()) {
		handle_error(msg);
	}
}

void Sensor::handle_error(const std::string &msg) {
	std::cout << "\033[31m" << "ERROR at " + log_name + ": " + msg << "\033[0m" << std::endl;

	state = HealthState::ERROR;

	exit(1);
}

} // namespace telemetry
