#include "pwm_manager.hpp"
#include <algorithm>
#include <chrono>
#include <thread>

namespace motors {

PWMManager::PWMManager(bool enabled) {
	if (!enabled)
		return;

	pca = new PiPCA9685::PCA9685();
	pca->set_pwm_freq(50.0);
}

void PWMManager::set_pwm(int channel, double min_us, double max_us, double coeff) {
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

void PWMManager::set_pwm_off(int channel) {
	if (pca == nullptr)
		return;
	pca->set_pwm(channel, 0, 0);
}

ESCManager::~ESCManager() {
	for (int channel : channels) {
		try {
			pwm->set_pwm_off(channel);
		} catch (...) {
			cout << format_log("Failed to disable ESC on channel " + std::to_string(channel), LogLevel::Warning, log_name)
				 << endl;
		}
	}
}

void ESCManager::calibrate(int channel) {
	cout << format_log("Starting calibration sequence", LogLevel::Info, log_name) << endl;

	std::string input_buffer;

	disable_channel(channel);

	cout << format_log("Disconnect ESC power. Press Enter once the ESC is disconnected...", LogLevel::Info, log_name) << endl;

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		cout << format_log("ESC calibration terminated", LogLevel::Warning, log_name) << endl;
		return;
	}

	set_throttle(channel, 1.0);

<<<<<<< Updated upstream
	cout << format_log("Connect ESC power. Press Enter once the ESC is connected...", LogLevel::Info, log_name) << endl;

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		cout << format_log("ESC calibration terminated", LogLevel::Warning, log_name) << endl;
		return;
	}
=======
	log("Connect ESC power now, then wait for calibration tones.", LogLevel::Info, log_name);
	std::this_thread::sleep_for(std::chrono::seconds(5));
>>>>>>> Stashed changes

	set_throttle(channel, 0.0);

	std::this_thread::sleep_for(std::chrono::seconds(4));

	cout << format_log("Calibration complete.", LogLevel::Info, log_name) << endl;
}

void ESCManager::arm(int channel) {
	std::string input_buffer;

	cout << format_log("Starting arming sequence", LogLevel::Info, log_name) << endl;

	set_throttle(channel, 0.0);
	cout << format_log("Connect ESC power. Press Enter once the ESC is connected...", LogLevel::Info, log_name) << endl;

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		cout << format_log("ESC arming terminated", LogLevel::Warning, log_name) << endl;
		return;
	}

	cout << format_log("Arming complete.", LogLevel::Info, log_name) << endl;
}

void ESCManager::calibrate_all() {
	cout << format_log("Starting calibration sequence", LogLevel::Info, log_name) << endl;

	std::string input;

	set_throttle_all(1.0);

	cout << format_log("Disconnect ESC power. Press Enter once the ESC is disconnected...", LogLevel::Info, log_name) << endl;

	std::getline(std::cin, input);

	cout << format_log(
		"Connect ESC power NOW while throttle is MAX.\n"
		"Wait until the ESCs finish their calibration tones,\n"
		"then press Enter.",
		LogLevel::Info,
		log_name
	) << endl;

	std::getline(std::cin, input);

	set_throttle_all(0.0);

	log(
		"Throttle set to MIN. Wait until startup is complete, then press Enter.",
		LogLevel::Info,
		log_name
	);

	std::getline(std::cin, input);

	cout << format_log("Calibration complete.", LogLevel::Info, log_name) << endl;
}

void ESCManager::arm_all() {
	std::string input_buffer;

	cout << format_log("Starting arming sequence", LogLevel::Info, log_name) << endl;

	set_throttle_all(0.0);
	cout << format_log("Connect ESC power. Press Enter once the ESC is connected...", LogLevel::Info, log_name) << endl;

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		cout << format_log("ESC arming terminated", LogLevel::Warning, log_name) << endl;
		return;
	}

	cout << format_log("Arming complete.", LogLevel::Info, log_name) << endl;
}

} // namespace motors
