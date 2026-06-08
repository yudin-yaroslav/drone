#pragma once

#include "utils.hpp"
#include <atomic>
#include <mutex>

namespace telemetry {

class NEO6M {
  public:
	NEO6M(bool mock_data = false);

	Vec2 get_location() const;
	bool is_fix() const { return fix; };

  private:
	void loop();

	static constexpr std::string log_name = "NEO6M";

	int f_dev;
	std::atomic<bool> fix = false;
	bool mock_data;

	mutable std::mutex data_mutex;
	Vec2 location{Vec2::Zero()};
};

} // namespace telemetry
