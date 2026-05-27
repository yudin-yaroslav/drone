#pragma once

#include "madgwick.hpp"
#include "servo_manager.hpp"

#define SERVO_PIN 0

namespace motors {

class CameraController {

  public:
	static constexpr int SERVO_CHANNEL_YAW = 0;
	static constexpr int SERVO_CHANNEL_PITCH = 0;

	static constexpr int SERVO_INITIAL_YAW = 90;
	static constexpr int SERVO_INITIAL_PITCH = 30;

	inline static const Eigen::Vector3d target_world{0.0, 0.0, -1.0};

	CameraController(filters::Madgwick *madgwick, ServoManager *servo_manager);

  private:
	filters::Madgwick *madgwick;
	ServoManager *servo_manager;

	void update();
};

} // namespace motors
