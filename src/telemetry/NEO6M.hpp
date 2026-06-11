#pragma once

#include "utils.hpp"
#include <atomic>
#include <mutex>

namespace telemetry {

struct RMC {
	int hour;
	int minute;
	int second;

	bool valid;

	double latitude;
	double longitude;

	double speed_knots;

	int day;
	int month;
	int year;
};

class NEO6M {
  public:
	NEO6M(bool mock_data = false);

	Vec2 get_location() const;
	bool get_valid() const {
		std::lock_guard<std::mutex> lock(data_mutex);
		return rmc.valid;
	};

  private:
	void loop();

	RMC parse_rmc(const std::string &line);

	static constexpr std::string_view log_name = "NEO6M";

	int f_dev;
	RMC rmc{};
	bool mock_data;

	mutable std::mutex data_mutex;
	Vec2 location{Vec2::Zero()};
};

} // namespace telemetry
