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
		log("Channel out of range (0-15)", LogLevel::Error, log_name);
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
			log("Failed to disable ESC on channel " + std::to_string(channel), LogLevel::Warning, log_name);
		}
	}
}

void ESCManager::calibrate(int channel) {
	log("Starting calibration sequence", LogLevel::Info, log_name);

	std::string input_buffer;

	disable_channel(channel);

	log("Disconnect ESC power. Press Enter once the ESC is disconnected...", LogLevel::Info, log_name);

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		log("ESC calibration terminated", LogLevel::Warning, log_name);
		return;
	}

	set_throttle(channel, 1.0);

	log("Connect ESC power. Press Enter once the ESC is connected...", LogLevel::Info, log_name);

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		log("ESC calibration terminated", LogLevel::Warning, log_name);
		return;
	}

	set_throttle(channel, 0.0);

	std::this_thread::sleep_for(std::chrono::seconds(4));

	log("Calibration complete.", LogLevel::Info, log_name);
}

void ESCManager::arm(int channel) {
	std::string input_buffer;

	log("Starting arming sequence", LogLevel::Info, log_name);

	set_throttle(channel, 0.0);
	log("Connect ESC power. Press Enter once the ESC is connected...", LogLevel::Info, log_name);

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		log("ESC arming terminated", LogLevel::Warning, log_name);
		return;
	}

	log("Arming complete.", LogLevel::Info, log_name);
}

void ESCManager::calibrate_all() {
	log("Starting calibration sequence", LogLevel::Info, log_name);

	std::string input_buffer;

	for (int channel : channels) {
		disable_channel(channel);
	}

	log("Disconnect ESC power. Press Enter once the ESC is disconnected...", LogLevel::Info, log_name);

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		log("ESC calibration terminated", LogLevel::Warning, log_name);
		return;
	}

	set_throttle_all(1.0);

	log("Connect ESC power. Press Enter once the ESC is connected...", LogLevel::Info, log_name);

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		log("ESC calibration terminated", LogLevel::Warning, log_name);
		return;
	}

	set_throttle_all(0.0);

	std::this_thread::sleep_for(std::chrono::seconds(4));

	log("Calibration complete.", LogLevel::Info, log_name);
}

void ESCManager::arm_all() {
	std::string input_buffer;

	log("Starting arming sequence", LogLevel::Info, log_name);

	set_throttle_all(0.0);
	log("Connect ESC power. Press Enter once the ESC is connected...", LogLevel::Info, log_name);

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		log("ESC arming terminated", LogLevel::Warning, log_name);
		return;
	}

	log("Arming complete.", LogLevel::Info, log_name);
}

} // namespace motors
