#pragma once

#include "madgwick.hpp"
#include "servo_manager.hpp"

#define SERVO_PIN 0

namespace motors {

class CameraController {

  public:
	static constexpr int SERVO_CHANNEL_YAW = 1;
	static constexpr int SERVO_CHANNEL_PITCH = 0;

	static constexpr double SERVO_INITIAL_YAW = 115; // deg
	static constexpr double SERVO_INITIAL_PITCH = 48; // deg

	inline static const Eigen::Vector3d target_world{1.0, 0.0, 0.0};

	CameraController(filters::Madgwick *madgwick, ServoManager *servo_manager);
	void update();

  private:
	filters::Madgwick *madgwick;
	ServoManager *servo_manager;

};

} // namespace motors
