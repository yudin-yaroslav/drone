#include "optical_flow.hpp"
#include <algorithm>
#include <thread>

namespace telemetry {

OpticalFlowTracker::OpticalFlowTracker(filters::Madgwick *madgwick, bool enable_visualization, int src, bool run_update_thread)
	: enable_visualization(enable_visualization), camera_source(src), madgwick(madgwick) {
	log_name = "OpticalFlowTracker";

	if (!cap.open(src)) {
		handle_error("Could not open video source");
	}

	set_config();

	cv::Mat frame;
	cap >> frame;
	if (frame.empty()) {
		handle_error("Failed to read initial frame from camera");
	}

	cv::cvtColor(frame, prev_gray, cv::COLOR_BGR2GRAY);
	current_frame = frame.clone();

	cv::goodFeaturesToTrack(prev_gray, prev_pts, max_corners, quality_level, min_distance, cv::Mat(), block_size);

	state = HealthState::OK;

	if (run_update_thread) {
		std::thread(&OpticalFlowTracker::update, this).detach();
	}
}

void OpticalFlowTracker::set_config() {
	cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);
	cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);

	max_corners = 100;
	quality_level = 0.3;
	min_distance = 7.0;
	block_size = 7;
	win_size = cv::Size(15, 15);

	position_scale = 1.0f;
}

bool OpticalFlowTracker::reset() {
	if (!cap.isOpened()) {
		if (!cap.open(camera_source)) {
			handle_error("Unable to reopen camera device.");
			return false;
		}
	}

	set_config();
	reset_position();

	state = HealthState::OK;
	return true;
}

void OpticalFlowTracker::draw_tracking(cv::Mat &frame, const std::vector<cv::Point2f> &old_pts,
									   const std::vector<cv::Point2f> &new_pts, const std::vector<uchar> &status) {
	for (size_t i = 0; i < old_pts.size(); i++) {
		if (!status[i]) {
			continue;
		}

		cv::line(frame, old_pts[i], new_pts[i], cv::Scalar(0, 255, 0), 2);

		cv::circle(frame, new_pts[i], 3, cv::Scalar(0, 0, 255), -1);
	}
}

void OpticalFlowTracker::calculate_position(const std::vector<cv::Point2f> &old_pts, const std::vector<cv::Point2f> &new_pts,
											const std::vector<uchar> &status) {
	std::vector<float> dx_vectors;
	std::vector<float> dy_vectors;

	dx_vectors.reserve(old_pts.size());
	dy_vectors.reserve(old_pts.size());

	double yaw = madgwick->get_heading();

	if (!yaw_initialized) {
		previous_yaw = yaw;
		yaw_initialized = true;
		return;
	}

	double delta_yaw = yaw - previous_yaw;
	previous_yaw = yaw;

	if (delta_yaw > M_PI) {
		delta_yaw -= 2.0 * M_PI;
	} else if (delta_yaw < -M_PI) {
		delta_yaw += 2.0 * M_PI;
	}

	const cv::Point2f center(current_frame.cols * 0.5f, current_frame.rows * 0.5f);
	const float c = std::cos(delta_yaw);
	const float s = std::sin(delta_yaw);

	for (size_t i = 0; i < old_pts.size(); i++) {
		if (status[i] == 1) {
			cv::Point2f p = old_pts[i] - center;

			cv::Point2f p_rot(p.x * c - p.y * s, p.x * s + p.y * c);

			cv::Point2f expected = p_rot + center;

			dx_vectors.push_back(new_pts[i].x - expected.x);
			dy_vectors.push_back(new_pts[i].y - expected.y);
		}
	}

	if (!dx_vectors.empty()) {
		std::sort(dx_vectors.begin(), dx_vectors.end());
		std::sort(dy_vectors.begin(), dy_vectors.end());

		size_t n = dx_vectors.size();
		float median_dx = 0.0f;
		float median_dy = 0.0f;

		if (n % 2 == 0) {
			median_dx = (dx_vectors[n / 2 - 1] + dx_vectors[n / 2]) / 2.0f;
			median_dy = (dy_vectors[n / 2 - 1] + dy_vectors[n / 2]) / 2.0f;
		} else {
			median_dx = dx_vectors[n / 2];
			median_dy = dy_vectors[n / 2];
		}

		float camera_dx = median_dx * position_scale;
		float camera_dy = median_dy * position_scale;

		float yaw = madgwick->get_heading();

		float world_dx = camera_dx * cos(yaw) - camera_dy * sin(yaw);
		float world_dy = camera_dx * sin(yaw) + camera_dy * cos(yaw);

		pos_x = pos_x + median_dx * position_scale;
		pos_y = pos_y + median_dy * position_scale;
	}
}

bool OpticalFlowTracker::capture_frame(cv::Mat &frame, cv::Mat &gray) {
	cap >> frame;

	if (frame.empty()) {
		handle_warning("Empty camera frame dropped in update loop.");
		return false;
	}

	cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
	return true;
}

void OpticalFlowTracker::initialize_tracking(const cv::Mat &gray) {
	cv::goodFeaturesToTrack(gray, prev_pts, max_corners, quality_level, min_distance, cv::Mat(), block_size);

	prev_gray = gray.clone();
}

void OpticalFlowTracker::process_optical_flow(cv::Mat &frame, const cv::Mat &gray) {
	std::vector<cv::Point2f> next_pts;
	std::vector<uchar> status;
	std::vector<float> err;

	cv::calcOpticalFlowPyrLK(prev_gray, gray, prev_pts, next_pts, status, err, win_size, 2);

	calculate_position(prev_pts, next_pts, status);

	std::vector<cv::Point2f> good_new;

	for (size_t i = 0; i < prev_pts.size(); i++) {
		if (!status[i]) {
			continue;
		}

		good_new.push_back(next_pts[i]);
	}

	if (enable_visualization) {
		draw_tracking(frame, prev_pts, next_pts, status);
	}

	if (good_new.size() < 20) {
		cv::goodFeaturesToTrack(gray, good_new, max_corners, quality_level, min_distance, cv::Mat(), block_size);
	}

	prev_pts = std::move(good_new);
	prev_gray = gray.clone();

	std::lock_guard<std::mutex> lock(frame_mutex);
	current_frame = frame.clone();
}

void OpticalFlowTracker::update() {
	cv::Mat frame, gray;

	while (true) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));

		if (!capture_frame(frame, gray)) {
			continue;
		}

		if (prev_pts.empty()) {
			initialize_tracking(gray);
			continue;
		}

		process_optical_flow(frame, gray);
	}
}

cv::Mat OpticalFlowTracker::get_frame() {
	std::lock_guard<std::mutex> lock(frame_mutex);
	return current_frame.clone();
}

} // namespace telemetry
