#include "servo_manager.hpp"
#include <algorithm>
#include <stdexcept>

namespace motors {

void ServoManager::set_angle(int channel, double angle) {
	if (channel < 0 || channel > 15) {
		throw std::runtime_error("Channel out of range (0-15)");
	}

	angle = std::clamp(angle, 0.0, RANGE_DEG);

	double pulse_us = MIN_US + (MAX_US - MIN_US) * (angle / RANGE_DEG);
	int pulse_counts = static_cast<int>(pulse_us / US_PER_COUNT);

	pca.set_pwm(channel, 0, pulse_counts);
}

} // namespace motors
