#pragma once

#include "madgwick.hpp"
#include "pwm_manager.hpp"

namespace motors {

class ESCController {
  public:
	static constexpr double K_p = 0.2;
	static constexpr double K_i = 0.0005;
	static constexpr double K_d = 0.01;

	static constexpr std::string_view log_name = "ESCController";

	ESCController(filters::Madgwick *madgwick, ESCManager *esc_manager, ExceptionChannel &exception_channel)
		: madgwick(madgwick), esc_manager(esc_manager), exception_channel(exception_channel) {
		worker = std::jthread(&ESCController::loop, this);
	}

	void set_target_tilt(const Vec2 &tilt);
	void set_base_throttle(double new_base_throttle);

	double get_base_throttle();
	Vec2 get_target_tilt();
	Vec2 get_correction();
	std::array<double, 4> get_motor_throttles();
	std::array<double, 3> get_PID_coeffs();
	std::array<double, 6> get_PID_gains();

	void apply_correction();

  private:
	void loop(std::stop_token st);

	filters::Madgwick *madgwick = nullptr;
	ESCManager *esc_manager = nullptr;

	Quat orient;
	Vec2 target_tilt{Vec2::Zero()};
	Vec2 correction{Vec2::Zero()};
	double base_throttle{0.2};
	std::array<double, 4> motor_throttles;
	Vec2 P_gain{Vec2::Zero()}, I_gain{Vec2::Zero()}, D_gain{Vec2::Zero()};
	mutable std::mutex data_mutex;

	std::jthread worker;
	ExceptionChannel &exception_channel;
};

} // namespace motors
