#include "esc_controller.hpp"

namespace motors {

void ESCController::attach_madgwick(filters::Madgwick *new_madgwick) {
	std::lock_guard lock(data_mutex);
	madgwick = new_madgwick;
}

} // namespace motors
