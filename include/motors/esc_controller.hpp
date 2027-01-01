#pragma once

#include "madgwick.hpp"
#include "pwm_manager.hpp"

namespace motors {

enum class ControlMode { Cascaded, SingleLoop };

class ESCController {
  public:
	static constexpr std::string_view log_name = "ESCController";

	static constexpr double quadratic_a = 0.606961;
	static constexpr double quadratic_b = 0.393039;
	static constexpr double quadratic_c = 0.0;

	ESCController(filters::Madgwick *madgwick, sensors::MPU6050 *gyro, ESCManager *esc_manager,
				  ExceptionChannel &exception_channel)
		: madgwick(madgwick), gyro(gyro), esc_manager(esc_manager), exception_channel(exception_channel) {
		worker = std::jthread([this](std::stop_token st) { loop(st); });
	}

	void set_desired_tilt(const Vec2 &new_tilt);
	void set_base_throttle(double new_base_throttle);
	void set_tilt_PID_coeffs(const std::array<double, 3> &coeffs);
	void set_rate_PID_coeffs(const std::array<double, 3> &coeffs);
	void set_control_mode(ControlMode mode);

	double get_base_throttle();
	Vec2 get_desired_tilt();
	Vec2 get_desired_rate();
	std::array<double, 3> get_tilt_PID_coeffs();
	std::array<double, 3> get_rate_PID_coeffs();
	std::array<double, 4> get_motor_throttles();
	ControlMode get_control_mode() const;

	void apply_correction();

	void set_halted(bool value);
	bool is_halted() const;

	void reset_safe_mode();

  private:
	double throttle_to_thrust(double value);
	double thrust_to_throttle(double target_thrust);

	static void clamp_vec(Vec2 &v, double lo, double hi) {
		v.x() = std::clamp(v.x(), lo, hi);
		v.y() = std::clamp(v.y(), lo, hi);
	}

	Vec2 update_tilt_pid(const Vec2 &tilt_error, double dt);
	Vec2 update_rate_pid(const Vec2 &rate_error, double dt);

	void loop(std::stop_token st);

	filters::Madgwick *madgwick = nullptr;
	ESCManager *esc_manager = nullptr;
	sensors::MPU6050 *gyro = nullptr;

	std::atomic<ControlMode> control_mode{ControlMode::SingleLoop};

	// TODO: save in a text file
	// TODO: send to ground control station on startup
	//
	// Outer loop: tilt controller
	double tilt_K_p = 0.330;
	double tilt_K_i = 0.04;
	double tilt_K_d = 0.08;

	// NOTE: remove, old feature
	// Inner loop: rate controller
	double rate_K_p = 0.0;
	double rate_K_i = 0.0;
	double rate_K_d = 0.0;

	const Vec2 com_offset{-1.2, -1.3};
	const double arm_length = 20.0;

	Quat orient;

	Vec2 desired_tilt{-0.045, 0.045};
	Vec2 desired_rate{Vec2::Zero()};
	Vec2 correction{Vec2::Zero()};

	double base_throttle{0.0};
	std::array<double, 4> motor_throttles;

	Vec2 tilt_integral{Vec2::Zero()};
	Vec2 tilt_prev_error{Vec2::Zero()};

	Vec2 rate_integral{Vec2::Zero()};
	Vec2 rate_prev_error{Vec2::Zero()};

	const double tilt_integral_limit = 1.0;
	const double rate_integral_limit = 0.5;
	const double max_desired_rate = 3.0;

	std::atomic<bool> halted{true};
	std::atomic<bool> safe_mode{false};
	mutable std::mutex data_mutex;

	std::jthread worker;
	ExceptionChannel &exception_channel;
};

} // namespace motors
