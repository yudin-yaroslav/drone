#pragma once

#include "utils.hpp"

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
	static constexpr std::string_view log_name = "NEO6M";

	NEO6M(bool enabled, ExceptionChannel &exception_channel);
	~NEO6M();

	Vec2 get_location() const;
	bool get_valid() const {
		std::lock_guard<std::mutex> lock(data_mutex);
		return rmc.valid;
	};

  private:
	void loop(std::stop_token st);

	RMC parse_rmc(const std::string &line);

	int f_dev;
	RMC rmc{};
	std::atomic<bool> mock_data;

	mutable std::mutex data_mutex;
	Vec2 location{Vec2::Zero()};

	std::jthread worker;
	ExceptionChannel &exception_channel;
};

} // namespace telemetry
