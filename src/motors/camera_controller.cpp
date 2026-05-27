#include "camera_controller.hpp"

namespace motors {

CameraController::CameraController(filters::Madgwick *madgwick, ServoManager *servo_manager)
	: madgwick(madgwick), servo_manager(servo_manager) {}

void CameraController::update() {
	Eigen::Quaterniond orient = madgwick->get_orient();

	Eigen::Vector3d target_body = orient.conjugate() * target_world;

	double yaw = std::atan2(target_body.y(), target_body.x());
	double pitch = std::atan2(-target_body.z(), std::hypot(target_body.x(), target_body.y()));

	servo_manager->set_angle(SERVO_CHANNEL_YAW, SERVO_INITIAL_YAW + yaw);
	servo_manager->set_angle(SERVO_CHANNEL_PITCH, SERVO_INITIAL_PITCH + pitch);
}

} // namespace motors
