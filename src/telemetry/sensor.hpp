#pragma once

#include <string>
#include <iostream>
#include <atomic>

//NOTE: is log_name touched by many threads?

namespace telemetry {

enum class HealthState {
    OK,
    WARNING,
    ERROR
};

class Sensor {
public:
	virtual bool reset() = 0;

	std::atomic<HealthState> state{HealthState::OK};
	std::string log_name;

	void handle_warning(const std::string& msg);
	void handle_error(const std::string& msg);
};

}
