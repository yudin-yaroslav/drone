#include "sensor.hpp"

// TODO: send to the telemetry logger
// TODO: return to OK mode

namespace telemetry {

void Sensor::handle_warning(const std::string& msg) {
	std::cout << "\033[33m" <<
		"WARNING at " + log_name + ": " + msg <<
	"\033[0m" << std::endl;

	state = HealthState::WARNING;

	reset();
}

void Sensor::handle_error(const std::string& msg) {
	std::cout << "\033[31m" <<
		"ERROR at " + log_name + ": " + msg <<
	"\033[0m" << std::endl;

	state = HealthState::ERROR;
}

}
