#pragma once

#include "madgwick.hpp"
#include "sensor.hpp"
#include <opencv2/opencv.hpp>
#include <vector>

namespace telemetry {

class OpticalFlowTracker : Sensor {
  public:
	OpticalFlowTracker(filters::Madgwick *madgwick, bool enable_visualization = true, int src = 0, bool run_update_thread = true);

	bool reset() override;

	cv::Mat get_frame();

	Eigen::Vector2d get_location() const { return {pos_x, pos_y}; }
	float get_pos_x() const { return pos_x; }
	float get_pos_y() const { return pos_y; }
	void reset_position() {
		pos_x.store(0.0f);
		pos_y.store(0.0f);
	}

  private:
	filters::Madgwick *madgwick;

	void update();

	bool capture_frame(cv::Mat &frame, cv::Mat &gray);
	void initialize_tracking(const cv::Mat &gray, const cv::Mat &frame);
	void process_optical_flow(cv::Mat &frame, const cv::Mat &gray);

	void draw_tracking(cv::Mat &frame, const std::vector<cv::Point2f> &old_pts, const std::vector<cv::Point2f> &new_pts,
					   const std::vector<uchar> &status);

	void calculate_position(const std::vector<cv::Point2f> &old_pts, const std::vector<cv::Point2f> &new_pts,
							const std::vector<uchar> &status);

	void set_config();

	cv::VideoCapture cap;

	cv::Mat prev_gray;
	std::vector<cv::Point2f> prev_pts;

	cv::Mat current_frame;

	int camera_source;
	std::mutex frame_mutex;

	int max_corners;
	double quality_level;
	double min_distance;
	int block_size;
	cv::Size win_size;

	std::atomic<float> pos_x{0.0f};
	std::atomic<float> pos_y{0.0f};
	float position_scale{1.0f};

	double previous_yaw = 0.0;
	bool yaw_initialized = false;
	bool enable_visualization;
};

} // namespace telemetry
