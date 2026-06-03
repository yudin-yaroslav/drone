#include "camera_controller.hpp"
#include <iostream>

namespace motors {

CameraController::CameraController(filters::Madgwick *madgwick, ServoManager *servo_manager)
	: madgwick(madgwick), servo_manager(servo_manager) {}

void CameraController::update() {
	Eigen::Quaterniond orient = madgwick->get_orient();
	std::cout << orient << std::endl;

	Eigen::Vector3d target_body = orient.conjugate() * target_world;

	double yaw = std::atan2(target_body.y(), target_body.x());
	double pitch = std::atan2(-target_body.z(), std::hypot(target_body.x(), target_body.y()));

	double yaw1 = SERVO_INITIAL_YAW - yaw * 180.0 / M_PI;
	double pitch1 = SERVO_INITIAL_PITCH - pitch * 180.0 / M_PI;

	double yaw2 = yaw1 - 180.0;
	double pitch2 = 2.0 * SERVO_INITIAL_PITCH - pitch1;
	
	auto in_bounds = [](double a) {
		return 0.0 <= a && a <= 205.0;
	};
	
	double yaw_deg = 0.0, pitch_deg = 0.0;
	if (in_bounds(yaw1) && in_bounds(pitch1)) {
		yaw_deg = yaw1;
		pitch_deg = pitch1;
	} else if (in_bounds(yaw2) && in_bounds(pitch2)) {
		yaw_deg = yaw2;
		pitch_deg = pitch2;
	} else {
		std::cout << "Skipped servo rotation" << std::endl;
	}

	servo_manager->set_angle(SERVO_CHANNEL_YAW, yaw_deg);
	servo_manager->set_angle(SERVO_CHANNEL_PITCH, pitch_deg);
}

} // namespace motors
