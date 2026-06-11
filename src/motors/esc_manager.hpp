#pragma once
#include "utils.hpp"

namespace motors {

class ESCManager {
  public:
	ESCManager();

	void calibrate(int target_channel);
	void arm(int target_channel);
	void stop(int target_channel);

	void set_servo_pulsewidth(int channel, int width_us);

  private:
	static constexpr double MIN_US = 1000.0;
	static constexpr double MAX_US = 2000.0;
	static constexpr double FREQ = 50.0;

	std::vector<int> channels{0, 1, 2, 3};

	const std::string log_name = "ESCManager";
	const std::string pwmchip_path = "/sys/class/pwm/pwmchip0";

	void write_sysfs(const std::string &file, int value, int channel);
};

} // namespace motors
