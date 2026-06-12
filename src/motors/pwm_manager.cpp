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

void ESCManager::normal_startup(int channel_index) {
	std::string input_buffer;

	log("Starting Normal Start-up Sequence", LogLevel::Info, log_name);

	// 1. Move throttle stick to bottom position
	set_throttle(channel_index, 0.0);
	log("Throttle set to minimum (0.0).", LogLevel::Info, log_name);

	// 2. Connect ESC with battery
	log("Connect ESC power (battery) now.", LogLevel::Info, log_name);
	log("You should hear short beeps (LiPo cells) followed by a readiness tone (long/short).", LogLevel::Info, log_name);
	log("Press Enter once the ESC is ready...", LogLevel::Info, log_name);

	std::getline(std::cin, input_buffer);

	log("Normal start-up complete. ESC is ready for working now.", LogLevel::Info, log_name);
}

void ESCManager::calibrate(int channel_index) {
	std::string input_buffer;

	disable_channel(channel_index);

	log("Disconnect ESC power and press Enter to begin calibration...",
		LogLevel::Info, log_name);

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		return;
	}

	// 1. Move throttle stick to top position
	set_throttle(channel_index, 1.0);

	log("Maximum throttle active. Connect ESC power now.",
		LogLevel::Info, log_name);
	log("Wait ~2 seconds for 2 short 'BEEP-BEEP' (full throttle memorized).",
		LogLevel::Info, log_name);
	log("Press Enter IMMEDIATELY after hearing 'BEEP-BEEP'...",
		LogLevel::Info, log_name);

	std::getline(std::cin, input_buffer);
	if (!input_buffer.empty()) {
		return;
	}

	// 2. Move throttle stick to bottom position
	log("Switching to minimum throttle signal (0.0).",
		LogLevel::Info, log_name);
	set_throttle(channel_index, 0.0);

	// 3. Wait for zero throttle memorized & readiness tones
	log("Waiting for ESC calibration confirmation...",
		LogLevel::Info, log_name);
	
	std::this_thread::sleep_for(std::chrono::seconds(4));

	log("Calibration sequence finished. ESC is ready for working now.",
		LogLevel::Info, log_name);
}
} // namespace motors
