#pragma once

#include "madgwick.hpp"
#include <thread>

namespace motors {

class ESCController {
  public:
	ESCController(filters::Madgwick *madgwick) : madgwick(madgwick) { std::thread(&ESCController::loop, this).detach(); }

	void set_target_tilt(const Vec2 &tilt);

  private:
	Vec2 get_target_tilt();

	void loop();

	filters::Madgwick *madgwick = nullptr;
	static constexpr std::string_view log_name = "ESCController";

	Quat orient;
	Vec2 target_tilt{Vec2::Zero()};

	static constexpr double K_p = 0.5;
	static constexpr double K_i = 0.0;
	static constexpr double K_d = 0.05;
};

} // namespace motors
