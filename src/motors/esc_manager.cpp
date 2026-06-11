#include "esc_manager.hpp"
#include <chrono>
#include <fstream>
#include <thread>

namespace motors {

ESCManager::ESCManager(PiPCA9685::PCA9685 *pca) : pca(pca) {}

ESCManager::ESCManager() {
	for (int channel : channels) {
		std::ofstream export_file(pwmchip_path + "/export");

		if (export_file.is_open()) {
			export_file << channel;

			log("Exported PWM channel " + std::to_string(channel), LogLevel::Info, log_name);
		} else {
			log("Failed to export PWM channel " + std::to_string(channel), LogLevel::Error, log_name);
		}
	}

	std::this_thread::sleep_for(std::chrono::milliseconds(100));

	for (int channel : channels) {
		write_sysfs("period", 20'000'000, channel);

		log("Configured 20 ms PWM period on channel " + std::to_string(channel), LogLevel::Debug, log_name);
	}
}

void ESCManager::write_sysfs(const std::string &file, int value, int channel) {
	std::ofstream fs(pwmchip_path + "/pwm" + std::to_string(channel) + "/" + file);

	if (fs.is_open()) {
		fs << value;
	} else {
		log("Failed to write '" + file + "' for PWM channel " + std::to_string(channel), LogLevel::Error, log_name);
	}
}

void ESCManager::set_servo_pulsewidth(int channel, int width_us) {
	if (width_us <= 0) {
		write_sysfs("enable", 0, channel);
		write_sysfs("duty_cycle", 0, channel);

		log("Disabled PWM output on channel " + std::to_string(channel), LogLevel::Debug, log_name);

		return;
	}

	int duty_ns = width_us * 1000;

	write_sysfs("duty_cycle", duty_ns, channel);
	write_sysfs("enable", 1, channel);

	log("Set pulse width to " + std::to_string(width_us) + " us on channel " + std::to_string(channel), LogLevel::Debug,
		log_name);
}

void ESCManager::calibrate(int target_channel) {
	std::string input_buffer;

	set_servo_pulsewidth(target_channel, 0);
	log("Disconnect ESC power and press Enter", LogLevel::Info, log_name);
	std::getline(std::cin, input_buffer);

	if (!input_buffer.empty()) {
		return;
	}

	set_servo_pulsewidth(target_channel, MAX_US);

	log("Apply maximum throttle and reconnect ESC power. "
		"Wait for calibration tones, then press Enter",
		LogLevel::Info, log_name);

	std::getline(std::cin, input_buffer);

	if (!input_buffer.empty()) {
		return;
	}

	log("Calibration sequence started", LogLevel::Info, log_name);
	set_servo_pulsewidth(target_channel, MIN_US);
	std::this_thread::sleep_for(std::chrono::seconds(7));

	log("Waiting for calibration confirmation", LogLevel::Info, log_name);
	std::this_thread::sleep_for(std::chrono::seconds(5));

	set_servo_pulsewidth(target_channel, 0);
	log("Calibration complete, disabling output", LogLevel::Info, log_name);
	std::this_thread::sleep_for(std::chrono::seconds(2));

	log("Arming ESC", LogLevel::Info, log_name);
	set_servo_pulsewidth(target_channel, MIN_US);
	std::this_thread::sleep_for(std::chrono::seconds(1));

	log("ESC calibration successful", LogLevel::Info, log_name);
}

void ESCManager::arm(int target_channel) {
	log("Connect ESC power and press Enter", LogLevel::Info, log_name);

	std::string input_buffer;
	std::getline(std::cin, input_buffer);

	if (!input_buffer.empty()) {
		return;
	}

	set_servo_pulsewidth(target_channel, MIN_US);
	log("Sending minimum throttle", LogLevel::Debug, log_name);
	std::this_thread::sleep_for(std::chrono::seconds(2));

	log("ESC armed", LogLevel::Info, log_name);
}

void ESCManager::stop(int target_channel) {
	log("Stopping ESC on channel " + std::to_string(target_channel), LogLevel::Info, log_name);

	set_servo_pulsewidth(target_channel, 0);

	std::ofstream unexport_file(pwmchip_path + "/unexport");

	if (unexport_file.is_open()) {
		unexport_file << target_channel;

		log("Unexported PWM channel " + std::to_string(target_channel), LogLevel::Info, log_name);
	} else {
		log("Failed to unexport PWM channel " + std::to_string(target_channel), LogLevel::Error, log_name);
	}
}

} // namespace motors
