#include "pwm_manager.hpp"
#include <algorithm>
#include <chrono>
#include <thread>

namespace motors {

void PWMManager::set_pwm(int channel, double min_us, double max_us, double coeff) {
	if (channel < 0 || channel > 15) {
		throw std::out_of_range("Channel out of range (0-15)");
	}

	coeff = std::clamp(coeff, 0.0, 1.0);

	double pulse_us = min_us + (max_us - min_us) * coeff;
	int pulse_counts = static_cast<int>(pulse_us / US_PER_COUNT);

	pca.set_pwm(channel, 0, pulse_counts);
}

void PWMManager::set_pwm_off(int channel) { pca.set_pwm(channel, 0, 0); }

void ServoManager::set_angle(int channel_index, double angle) {
	pwm->set_pwm(channels.at(channel_index), MIN_US, MAX_US, angle / RANGE_DEG);
}

void ESCManager::set_throttle(int channel_index, double coeff) {
	pwm->set_pwm(channels.at(channel_index), MIN_US, MAX_US, coeff);
}

void ESCManager::disable_channel(int channel_index) { pwm->set_pwm_off(channels.at(channel_index)); }

void ESCManager::arm(int channel_index) {
	log("Arming ESC", LogLevel::Info, log_name);
	set_throttle(channel_index, 0.0);
	std::this_thread::sleep_for(std::chrono::seconds(1));
	log("ESC armed", LogLevel::Info, log_name);
}

void ESCManager::calibrate(int channel_index) {
	std::string input_buffer;

	disable_channel(channel_index);
	log("Disconnect ESC power and press Enter", LogLevel::Info, log_name);
	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		return;
	}

	set_throttle(channel_index, 1.0);
	log("Applying maximum throttle and reconnect ESC power. Wait for calibration tones, then press Enter", LogLevel::Info,
		log_name);

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		return;
	}

	log("Calibration sequence started", LogLevel::Info, log_name);
	set_throttle(channel_index, 0.0);
	std::this_thread::sleep_for(std::chrono::seconds(7));

	log("Waiting for calibration confirmation", LogLevel::Info, log_name);
	std::this_thread::sleep_for(std::chrono::seconds(5));

	disable_channel(channel_index);
	log("Calibration complete, disabling output", LogLevel::Info, log_name);
	std::this_thread::sleep_for(std::chrono::seconds(2));

	arm(channel_index);
	log("ESC calibration successful", LogLevel::Info, log_name);
}

} // namespace motors
