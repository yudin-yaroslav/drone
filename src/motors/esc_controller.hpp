#pragma once

#include "madgwick.hpp"
#include <thread>

namespace motors {

class ESCController {
  public:
	ESCController(filters::Madgwick *madgwick) : madgwick(madgwick) { std::thread(&ESCController::loop, this).detach(); }

	void set_target_tilt(const Vec2 &tilt);
	Vec2 get_correction();

  private:
	Vec2 get_target_tilt();

	void loop();

	filters::Madgwick *madgwick = nullptr;
	static constexpr std::string_view log_name = "ESCController";
	mutable std::mutex data_mutex;

	Quat orient;
	Vec2 target_tilt{Vec2::Zero()};
	Vec2 correction{Vec2::Zero()};

	static constexpr double K_p = 0.2;
	static constexpr double K_i = 0.0005;
	static constexpr double K_d = 0.01;
};

} // namespace motors
