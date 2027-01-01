#include "pwm_manager.hpp"
#include <algorithm>
#include <chrono>
#include <thread>

namespace motors {

ServoManager::ServoManager(std::vector<int> channels) {
	pca = new PiPCA9685::PCA9685();
	pca->set_pwm_freq(50.0);
}

void ServoManager::set_pwm(int channel, double min_us, double max_us, double coeff) {
	if (pca == nullptr)
		return;

	if (channel < 0 || channel > 15) {
		throw std::runtime_error(format_log("Channel out of range (0-15)", LogLevel::Error, log_name));
	}

	coeff = std::clamp(coeff, 0.0, 1.0);

	double pulse_us = min_us + (max_us - min_us) * coeff;
	int pulse_counts = static_cast<int>(pulse_us / US_PER_COUNT);

	pca->set_pwm(channel, 0, pulse_counts);
}

void ServoManager::disable_channel(int channel) {
	if (pca == nullptr)
		return;
	pca->set_pwm(channel, 0, 0);
}

void ServoManager::set_angle(int channel_index, double angle) {
	set_pwm(channels.at(channel_index), MIN_US, MAX_US, angle / RANGE_DEG);
}

ESCManager::ESCManager(std::vector<int> channels) : channels(std::move(channels)) {
	for (auto logical_channel : this->channels) {
		auto it = logical_to_pwm_base.find(logical_channel);
		if (it == logical_to_pwm_base.end()) continue;

		const std::string& pwm_base = it->second;

		if (access(pwm_base.c_str(), F_OK) != 0) {
			std::ofstream export_file(pwm_base.substr(0, pwm_base.find_last_of('/')) + "/export");
			if (!export_file.is_open()) {
				std::cerr << format_log("Failed to open export for " + pwm_base, LogLevel::Error, log_name) << std::endl;
				continue;
			}
			export_file << 0;
			export_file.close();
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
		}

		bool ok = true;
		ok &= write_sysfs(logical_channel, "enable", "0");
		ok &= write_sysfs(logical_channel, "polarity", "normal");
		ok &= write_sysfs(logical_channel, "period", std::to_string(static_cast<uint64_t>(PERIOD_NS)));
		ok &= write_sysfs(logical_channel, "duty_cycle", std::to_string(static_cast<uint64_t>(MIN_NS)));
		ok &= write_sysfs(logical_channel, "enable", "1");

		if (!ok) {
			std::cerr << format_log("Failed to initialize PWM channel " + std::to_string(logical_channel), LogLevel::Error, log_name)
					  << std::endl;
		}

		int fd = open((pwm_base + "/duty_cycle").c_str(), O_WRONLY);
		if (fd < 0) {
			std::cerr << format_log("Failed to open duty_cycle for channel " + std::to_string(logical_channel) + ": " +
										std::strerror(errno),
									LogLevel::Error, log_name)
					  << std::endl;
		} else {
			duty_fds[logical_channel] = fd;
		}
	}
}

ESCManager::~ESCManager() {
	for (int logical_channel : channels) {
		if (logical_to_pwm_base.find(logical_channel) == logical_to_pwm_base.end())
			continue;

		try {
			disable_channel(logical_channel);
		} catch (...) {
			std::cout << format_log(
				"Failed to disable ESC on channel " + std::to_string(logical_channel),
				LogLevel::Warning,
				log_name
			) << std::endl;
		}
	}
}

bool ESCManager::write_sysfs(int logical_channel, const std::string& property, const std::string& value) {
	auto it = logical_to_pwm_base.find(logical_channel);
	if (it == logical_to_pwm_base.end()) return false;

	std::string path = it->second + "/" + property;

	std::ofstream file(path);
	if (!file.is_open()) {
		std::cerr << format_log("Failed to open: " + path + " (" + strerror(errno) + ")", LogLevel::Error, log_name) << std::endl;
		return false;
	}

	file << value;
	file.flush();
	if (!file) {
		std::cerr << format_log("Kernel rejected write '" + value + "' to " + path + " (" + strerror(errno) + ")", LogLevel::Error, log_name) << std::endl;
		return false;
	}

	return true;
}

bool ESCManager::set_duty_ns(int logical_channel, int duty_ns) {
	auto it = duty_fds.find(logical_channel);
	if (it == duty_fds.end() || it->second < 0) {
		std::cerr << format_log("Invalid duty fd for channel " + std::to_string(logical_channel), LogLevel::Error, log_name) << std::endl;
		return false;
	}

	std::string value = std::to_string(static_cast<uint64_t>(duty_ns));

	if (lseek(it->second, 0, SEEK_SET) < 0) {
		std::cerr << format_log("lseek failed for channel " + std::to_string(logical_channel) + ": " + std::strerror(errno), LogLevel::Error, log_name) << std::endl;
		return false;
	}

	ssize_t n = write(it->second, value.c_str(), value.size());
	if (n < 0) {
		std::cerr << format_log("Failed to write duty_cycle for channel " + std::to_string(logical_channel) + ": " + std::strerror(errno),
								LogLevel::Error, log_name) << std::endl;
		return false;
	}

	return true;
}

void ESCManager::calibrate_impl(int channel) {
	cout << format_log("Starting calibration sequence", LogLevel::Info, log_name) << endl;

	std::string input;

	set_throttle(channel, 1.0);

	cout << format_log("Disconnect ESC power. Press Enter once the ESC is disconnected...", LogLevel::Info, log_name) << endl;
	wait_for_confirmation();

	cout << format_log("Connect ESC power NOW while throttle is MAX.\n"
					   "Wait until the ESCs finish their calibration tones, then press Enter.",
					   LogLevel::Info, log_name)
		 << endl;
	wait_for_confirmation();

	set_throttle(channel, 0.0);

	cout << format_log("Throttle set to MIN. Wait until startup is complete, then press Enter.", LogLevel::Info, log_name)
		 << endl;
	wait_for_confirmation();

	cout << format_log("Calibration complete.", LogLevel::Info, log_name) << endl;
}

void ESCManager::calibrate_all_impl() {
	cout << format_log("Starting calibration sequence", LogLevel::Info, log_name) << endl;

	std::string input;

	set_throttle_all(1.0);

	cout << format_log("Disconnect ESC power. Press Enter once the ESC is disconnected...", LogLevel::Info, log_name) << endl;
	wait_for_confirmation();

	cout << format_log("Connect ESC power NOW while throttle is MAX.\n"
					   "Wait until the ESCs finish their calibration tones, then press Enter.",
					   LogLevel::Info, log_name)
		 << endl;
	wait_for_confirmation();

	set_throttle_all(0.0);

	cout << format_log("Throttle set to MIN. Wait until startup is complete, then press Enter.", LogLevel::Info, log_name)
		 << endl;
	wait_for_confirmation();

	cout << format_log("Calibration complete.", LogLevel::Info, log_name) << endl;
}

void ESCManager::calibrate(bool async, std::optional<int> logical_channel) {
	auto task = [this, logical_channel] {
		if (logical_channel) {
			calibrate_impl(*logical_channel);
		} else {
			calibrate_all_impl();
		}
	};

	if (async)
		std::thread(std::move(task)).detach();
	else
		task();
}

void ESCManager::arm_impl(int channel) {
	std::string input_buffer;

	cout << format_log("Starting arming sequence", LogLevel::Debug, log_name) << endl;

	set_throttle(channel, 0.0);

	std::this_thread::sleep_for(std::chrono::milliseconds(100));

	cout << format_log("Arming complete.", LogLevel::Debug, log_name) << endl;
}

void ESCManager::arm_all_impl() {
	std::string input_buffer;

	cout << format_log("Starting arming sequence", LogLevel::Debug, log_name) << endl;

	set_throttle_all(0.0);

	std::this_thread::sleep_for(std::chrono::milliseconds(100));

	cout << format_log("Arming complete.", LogLevel::Debug, log_name) << endl;
}

void ESCManager::arm(bool async, std::optional<int> logical_channel) {
	auto task = [this, logical_channel] {
		if (logical_channel) {
			arm_impl(*logical_channel);
		} else {
			arm_all_impl();
		}
	};

	if (async)
		std::thread(std::move(task)).detach();
	else
		task();
}

void ESCManager::test_esc(double max_throttle) {
	max_throttle = std::clamp(max_throttle, 0.0, 1.0);

	for (double throttle = 0.0; throttle <= max_throttle + 1e-9; throttle += 0.1) {
		set_throttle_all(throttle);
		std::cout << "Throttle: " << throttle << '\n';
		std::this_thread::sleep_for(std::chrono::seconds(2));
	}

	set_throttle_all(0.0);
}
void ESCManager::disable_channel(int logical_channel) {
	if (logical_to_pwm_base.find(logical_channel) == logical_to_pwm_base.end())
		return;

	auto it = duty_fds.find(logical_channel);
	if (it != duty_fds.end() && it->second >= 0) {
		set_duty_ns(logical_channel, MIN_NS);

		std::this_thread::sleep_for(std::chrono::milliseconds(200));

		close(it->second);
		it->second = -1;
	}

	write_sysfs(logical_channel, "enable", "0");
}

void ESCManager::set_pwm(int channel, double pulse_width_ns) {
	pulse_width_ns = std::clamp(pulse_width_ns, MIN_NS, MAX_NS);
	const int duty_ns = static_cast<int>(std::lround(pulse_width_ns));

	if (!set_duty_ns(channel, duty_ns)) {
		std::cerr << format_log("Failed to set PWM duty cycle for channel " + std::to_string(channel)) << '\n';
	}
}

void ESCManager::confirm_operation() {
	{
		std::lock_guard<std::mutex> lock(confirm_mutex);
		confirmed = true;
	}
	confirm_cv.notify_all();
}

void ESCManager::revoke_operation() {
	std::lock_guard<std::mutex> lock(confirm_mutex);
	confirmed = false;
}

void ESCManager::wait_for_confirmation() {
	std::unique_lock<std::mutex> lock(confirm_mutex);
	confirm_cv.wait(lock, [this] { return confirmed; });
	confirmed = false;
}

void ESCManager::set_throttle(int channel, double throttle) {
	throttle = std::clamp(throttle, 0.0, 1.0);

	double pulse_ns = MIN_NS + throttle * (MAX_NS - MIN_NS);
	set_pwm(channel, pulse_ns);
}

void ESCManager::set_throttle_all(double throttle) {
	for (int channel : channels) {
		set_throttle(channel, throttle);
	}
}

} // namespace motors
