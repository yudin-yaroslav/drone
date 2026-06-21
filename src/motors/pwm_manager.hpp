#pragma once

#include "utils.hpp"
#include <PiPCA9685/PCA9685.h>

namespace motors {

class PWMManager {
  public:
	static constexpr std::string_view log_name = "PWMManager";

	static constexpr double FREQ = 50.0;
	static constexpr double TICKS_PER_CYCLE = 4096.0;
	static constexpr double US_PER_COUNT = (1e6 / FREQ) / TICKS_PER_CYCLE;

	PWMManager(bool enabled = true);

	void set_pwm(int channel, double min_us, double max_us, double coeff);
	void set_pwm_off(int channel);

  private:
	PiPCA9685::PCA9685 *pca = nullptr;
};

class ServoManager {
  public:
	static constexpr std::string_view log_name = "ServoManager";

	static constexpr double MIN_US = 365.0;
	static constexpr double MAX_US = 2720.0;
	static constexpr double RANGE_DEG = 205.0;

	ServoManager(PWMManager *pwm, std::vector<int> channels) : pwm(pwm), channels(std::move(channels)) {};

	void set_angle(int channel_index, double angle) {
		pwm->set_pwm(channels.at(channel_index), MIN_US, MAX_US, angle / RANGE_DEG);
	}

  private:
	PWMManager *pwm;
	std::vector<int> channels;
};

class ESCManager {
  public:
	static constexpr std::string_view log_name = "ESCManager";

	static constexpr double MIN_US = 1000.0;
	static constexpr double MAX_US = 2000.0;

	ESCManager(PWMManager *pwm, std::vector<int> channels) : pwm(pwm), channels(std::move(channels)) {};
	~ESCManager();

	void set_throttle(int channel, double coeff) { pwm->set_pwm(channel, MIN_US, MAX_US, coeff); }
	void calibrate(int channel);
	void arm(int channel);

	void set_throttle_all(double coeff) {
		for (int channel : channels) {
			set_throttle(channel, coeff);
		}
	}
	void calibrate_all();
	void arm_all();

  private:
	void disable_channel(int channel) { pwm->set_pwm_off(channel); }

	PWMManager *pwm;
	std::vector<int> channels;
};

} // namespace motors
