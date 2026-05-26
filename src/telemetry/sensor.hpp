#pragma once

#include <atomic>
#include <iostream>
#include <string>

// NOTE: is log_name touched by many threads?
// TODO: make log_name a virtual method
// TODO: make it universal(not sensor only)

namespace telemetry {

enum class HealthState { OK, WARNING, ERROR };

class Sensor {
  public:
	virtual bool reset() = 0;

	std::atomic<HealthState> state{HealthState::OK};
	std::string log_name;

	void handle_warning(const std::string &msg);
	void handle_error(const std::string &msg);
};

} // namespace telemetry
