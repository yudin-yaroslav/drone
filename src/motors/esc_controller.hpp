#pragma once

#include "madgwick.hpp"
#include "pwm_manager.hpp"

namespace motors {

class ESCController {
  public:
	static constexpr std::string_view log_name = "ESCController";

	static constexpr double quadratic_a = 320.45455;
	static constexpr double quadratic_b = 90.65152;
	static constexpr double quadratic_c = -2.03333;

	ESCController(filters::Madgwick *madgwick, ESCManager *esc_manager, ExceptionChannel &exception_channel)
		: madgwick(madgwick), esc_manager(esc_manager), exception_channel(exception_channel) {
		// update_coeffs_ziegler_nichols(1.6, 0.58);

		worker = std::jthread(&ESCController::loop, this);
	}

	void set_target_tilt(const Vec2 &new_tilt);
	void set_base_throttle(double new_base_throttle);
	void set_PID_coeffs(std::array<float, 3> new_PID_coeffs);

	Vec2 get_target_tilt();
	double get_base_throttle();
	std::array<double, 3> get_PID_coeffs();
	std::array<double, 6> get_PID_gains();
	Vec2 get_correction();
	std::array<double, 4> get_motor_throttles();

	void apply_correction();

	void set_halted(bool value) { halted.store(value, std::memory_order_relaxed); }
	bool is_halted() const { return halted.load(std::memory_order_relaxed); }

	void update_coeffs_ziegler_nichols(double K_u, double T_u);

  private:
	double throttle_to_thrust(double value);
	double thrust_to_throttle(double target_thrust);

	void loop(std::stop_token st);

	filters::Madgwick *madgwick = nullptr;
	ESCManager *esc_manager = nullptr;

	double K_p = 1.25;
	double K_i = 0.001;
	double K_d = 0.07;

	const Vec2 com_offset{0.0, 0.0};
	const double arm_length = 20.0;

	Quat orient;
	Vec2 target_tilt{Vec2::Zero()};
	Vec2 correction{Vec2::Zero()};
	double base_throttle{0.0};
	std::array<double, 4> motor_throttles;
	Vec2 P_gain{Vec2::Zero()}, I_gain{Vec2::Zero()}, D_gain{Vec2::Zero()};
	std::atomic<bool> halted{true};
	mutable std::mutex data_mutex;

	std::jthread worker;
	ExceptionChannel &exception_channel;
};

} // namespace motors
