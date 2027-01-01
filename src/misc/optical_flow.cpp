#if 0

#include "optical_flow.hpp"
#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>

namespace misc {

static std::string get_session_directory() {
	static const std::string session_dir = [] {
		auto now = std::chrono::system_clock::now();
		std::time_t t = std::chrono::system_clock::to_time_t(now);

		std::tm tm{};
		localtime_r(&t, &tm);

		std::ostringstream oss;
		oss << "images/" << std::put_time(&tm, "%Y-%m-%d_%H-%M-%S");

		std::filesystem::create_directories(oss.str());
		return oss.str();
	}();

	return session_dir;
}

static std::string make_timestamp_filename() {
	std::string dir = get_session_directory();

	int index = 1;
	while (std::filesystem::exists(dir + "/" + std::to_string(index) + ".png")) {
		++index;
	}

	return dir + "/" + std::to_string(index) + ".png";
}

OpticalFlowTracker::OpticalFlowTracker(filters::Madgwick *madgwick, bool is_rpi, bool run_update_thread)
	: is_rpi(is_rpi), madgwick(madgwick) {
	log_name = "OpticalFlowTracker";

	if (is_rpi) {
		pipeline = "libcamerasrc ! "
				   "video/x-raw,width=640,height=480,framerate=30/1,format=NV12 ! "
				   "videoconvert ! "
				   "video/x-raw,format=BGR ! "
				   "appsink drop=true sync=false";
	} else {
		pipeline = "v4l2src device=/dev/video0 ! "
				   "video/x-raw,width=640,height=480,framerate=30/1 ! "
				   "videoconvert ! "
				   "video/x-raw,format=BGR ! "
				   "appsink drop=true sync=false";
	}

	if (!cap.open(pipeline, cv::CAP_GSTREAMER)) {
		handle_error("Could not open the camera");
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

	position_scale = 0.1f;
}

bool OpticalFlowTracker::reset() {
	if (!cap.isOpened()) {
		if (!cap.open(pipeline, cv::CAP_GSTREAMER)) {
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
	if (old_pts.empty() || new_pts.empty() || status.empty()) {
		return;
	}

	const double yaw = (madgwick != nullptr) ? madgwick->get_heading() : 0.0;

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

	const double c = std::cos(static_cast<double>(delta_yaw));
	const double s = std::sin(static_cast<double>(delta_yaw));

	std::vector<double> dx_vectors;
	std::vector<double> dy_vectors;
	dx_vectors.reserve(old_pts.size());
	dy_vectors.reserve(old_pts.size());

	const size_t n = std::min({old_pts.size(), new_pts.size(), status.size()});

	for (size_t i = 0; i < n; ++i) {
		if (!status[i]) {
			continue;
		}

		const cv::Point2f p = old_pts[i] - center;
		const cv::Point2f p_rot(p.x * c - p.y * s, p.x * s + p.y * c);

		const cv::Point2f expected = p_rot + center;

		dx_vectors.push_back(new_pts[i].x - expected.x);
		dy_vectors.push_back(new_pts[i].y - expected.y);
	}

	if (dx_vectors.empty()) {
		return;
	}

	std::sort(dx_vectors.begin(), dx_vectors.end());
	std::sort(dy_vectors.begin(), dy_vectors.end());

	const size_t m = dx_vectors.size();

	double median_dx = 0.0f;
	double median_dy = 0.0f;

	if (m % 2 == 0) {
		median_dx = (dx_vectors[m / 2 - 1] + dx_vectors[m / 2]) * 0.5f;
		median_dy = (dy_vectors[m / 2 - 1] + dy_vectors[m / 2]) * 0.5f;
	} else {
		median_dx = dx_vectors[m / 2];
		median_dy = dy_vectors[m / 2];
	}

	const double camera_dx = median_dx * position_scale;
	const double camera_dy = median_dy * position_scale;

	const double heading = (madgwick != nullptr) ? madgwick->get_heading() : 0.0;
	const double ch = std::cos(static_cast<double>(heading));
	const double sh = std::sin(static_cast<double>(heading));

	const double world_dx = camera_dx * ch - camera_dy * sh;
	const double world_dy = camera_dx * sh + camera_dy * ch;

	pos_x -= world_dx;
	pos_y -= world_dy;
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

void OpticalFlowTracker::initialize_tracking(const cv::Mat &gray, const cv::Mat &frame) {
	cv::goodFeaturesToTrack(gray, prev_pts, max_corners, quality_level, min_distance, cv::Mat(), block_size);

	prev_gray = gray.clone();

	std::lock_guard<std::mutex> lock(frame_mutex);
	current_frame = frame.clone();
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

	draw_tracking(frame, prev_pts, next_pts, status);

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

	std::filesystem::create_directories("images");

	auto last_save = std::chrono::steady_clock::now();

	// BUG: while true watchdog
	while (true) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));

		if (!capture_frame(frame, gray)) {
			continue;
		}

		if (prev_pts.empty()) {
			initialize_tracking(gray, frame);
			continue;
		}

		process_optical_flow(frame, gray);

		auto now = std::chrono::steady_clock::now();
		if (now - last_save >= std::chrono::seconds(5)) {
			cv::Mat to_save;
			{
				std::lock_guard<std::mutex> lock(frame_mutex);
				to_save = current_frame.clone();
			}

			if (!to_save.empty()) {
				cv::imwrite(make_timestamp_filename(), to_save);
			}

			last_save = now;
		}
	}
}

cv::Mat OpticalFlowTracker::get_frame() {
	std::lock_guard<std::mutex> lock(frame_mutex);
	return current_frame.clone();
}

} // namespace misc

#endif
