#pragma once

#include <PiPCA9685/PCA9685.h>

namespace motors {

class ServoManager {
  public:
	ServoManager() { pca.set_pwm_freq(60.0); }

	void set_angle(int channel, double angle);

  private:
	PiPCA9685::PCA9685 pca{};

	static constexpr double MIN_US = 365.0;
	static constexpr double MAX_US = 2720.0;
	static constexpr double RANGE_DEG = 205.0;

	static constexpr double FREQ = 60.0;
	static constexpr double TICKS_PER_CYCLE = 4096.0;

	static constexpr double US_PER_COUNT = (1e6 / FREQ) / TICKS_PER_CYCLE;
};

} // namespace motors
