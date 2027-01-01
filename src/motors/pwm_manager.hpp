// TODO: revoke operation (add logic to arm and calibration, then add user interface)

#pragma once

#include "utils.hpp"
#include <PiPCA9685/PCA9685.h>
#include <condition_variable>
#include <map>

namespace motors {

class ServoManager {
  public:
	static constexpr std::string_view log_name = "ServoManager";

	static constexpr double FREQ = 50.0;

	static constexpr double MIN_US = 365.0;
	static constexpr double MAX_US = 2720.0;
	static constexpr double RANGE_DEG = 205.0;

	ServoManager(std::vector<int> channels);
	~ServoManager();

	void set_angle(int channel_index, double angle);
	void disable_channel(int channel_index);

  private:
	static constexpr double TICKS_PER_CYCLE = 4096.0;
	static constexpr double US_PER_COUNT = (1e6 / FREQ) / TICKS_PER_CYCLE;

	void set_pwm(int channel, double min_us, double max_us, double coeff);

	PiPCA9685::PCA9685 *pca = nullptr;
	std::vector<int> channels;
};

class ESCManager {
  public:
	static constexpr std::string_view log_name = "ESCManager";

	static constexpr double FREQ = 50.0;

	static constexpr double PERIOD_NS = 1e9 / FREQ;
	static constexpr double MIN_NS = 1'000'000;
	static constexpr double MAX_NS = 2'000'000;

	const std::string PWM_CHIP = "/sys/class/pwm/pwmchip0";

	ESCManager(std::vector<int> channels);
	~ESCManager();

	void set_throttle(int logical_channel, double coeff);
	void set_throttle_all(double coeff);
	void disable_channel(int logical_channel);

	void calibrate(bool async, std::optional<int> logical_channel = std::nullopt);
	void arm(bool async, std::optional<int> logical_channel = std::nullopt);

	void test_esc(double max_throttle);

	void confirm_operation();
	void revoke_operation();
	void wait_for_confirmation();

  private:
	void set_pwm(int logical_channel, double pulse_width_us);

	bool set_duty_ns(int logical_channel, int duty_ns);
	bool write_sysfs(int logical_channel, const std::string &path, const std::string &value);

	void arm_impl(int channel_index);
	void arm_all_impl();
	void calibrate_impl(int channel_index);
	void calibrate_all_impl();

	std::vector<int> channels;
	std::unordered_map<int, int> duty_fds;
	const std::unordered_map<int, std::string> logical_to_pwm_base = {
		{0, "/sys/class/pwm/pwmchip2/pwm0"}, // GPIO19
		{1, "/sys/class/pwm/pwmchip3/pwm0"}, // GPIO18
		{2, "/sys/class/pwm/pwmchip4/pwm0"}, // GPIO13
		{3, "/sys/class/pwm/pwmchip1/pwm0"}, // GPIO25
	};

	std::mutex confirm_mutex;
	std::condition_variable confirm_cv;
	bool confirmed = false;
};

} // namespace motors
