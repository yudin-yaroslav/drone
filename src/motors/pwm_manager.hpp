#pragma once

#include "utils.hpp"
#include <PiPCA9685/PCA9685.h>

namespace motors {

class PWMManager {
  public:
	PWMManager() { pca.set_pwm_freq(50.0); };

	void set_pwm(int channel, double min_us, double max_us, double coeff);
	void set_pwm_off(int channel);

  private:
	PiPCA9685::PCA9685 pca{};

	static constexpr std::string_view log_name = "PWMManager";

	static constexpr double FREQ = 50.0;
	static constexpr double TICKS_PER_CYCLE = 4096.0;
	static constexpr double US_PER_COUNT = (1e6 / FREQ) / TICKS_PER_CYCLE;
};

class ServoManager {
  public:
	ServoManager(PWMManager *pwm, std::vector<int> channels) : pwm(pwm), channels(std::move(channels)) {};

	void set_angle(int channel_index, double angle);

  private:
	PWMManager *pwm;
	std::vector<int> channels;

	static constexpr std::string_view log_name = "ServoManager";

	static constexpr double MIN_US = 365.0;
	static constexpr double MAX_US = 2720.0;
	static constexpr double RANGE_DEG = 205.0;
};

class ESCManager {
  public:
	ESCManager(PWMManager *pwm, std::vector<int> channels) : pwm(pwm), channels(std::move(channels)) {};

	void calibrate(int channel_index);
	void normal_startup(int channel_index);

	void set_throttle(int channel_index, double coeff);

  private:
	void disable_channel(int channel_index);

	PWMManager *pwm;
	std::vector<int> channels;

	static constexpr std::string_view log_name = "ESCManager";

	static constexpr double MIN_US = 1000.0;
	static constexpr double MAX_US = 2000.0;
};

} // namespace motors
