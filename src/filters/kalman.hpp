#pragma once

#include "BMP180.hpp"
#include "MPU6050.hpp"
#include "NEO6M.hpp"
#include "madgwick.hpp"
#include "optical_flow.hpp"
#include <arpa/inet.h>

// TODO: make it suitable for both GPS and optical flow at the same time

namespace filters {

class Kalman {
  public:
	static constexpr double PROCESS_NOISE_POSITION = 0.001;
	static constexpr double PROCESS_NOISE_VELOCITY = 0.001;
	static constexpr double PROCESS_NOISE_ACCEL_BIAS = 0.0001;

	static constexpr double OBSERVATION_NOISE_BAROM = 50.0;
	static constexpr double OBSERVATION_NOISE_GPS = 10.0;

	static constexpr int STATE_DIM = 9;	  // p_x, p_y, p_z, v_x, v_y, v_z, b_ax, b_ay, b_az
	static constexpr int CONTROL_DIM = 3; // a_x, a_y, a_z
	static constexpr int OBSERV_DIM = 3;  // p_x, p_y, p_z

	inline static const Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();

	// Kalman(filters::Madgwick *madgwick, telemetry::MPU6050 *mpu6050, telemetry::BMP180 *bmp180, telemetry::NEO6M *neo6m);
	Kalman(filters::Madgwick *madgwick, telemetry::MPU6050 *mpu6050, telemetry::BMP180 *bmp180,
		   telemetry::OpticalFlowTracker *optical_flow_tracker);

	void update();
	void print_estimate();

	const Eigen::Vector3d get_position() const;
	const Eigen::Vector3d get_velocity() const;

  private:
	filters::Madgwick *madgwick;
	telemetry::MPU6050 *mpu6050;
	telemetry::BMP180 *bmp180;
	// telemetry::NEO6M *neo6m;
	telemetry::OpticalFlowTracker *optical_flow_tracker;

	void predict_phase(double dt, const Eigen::Vector3d &control_vector, const Eigen::Matrix3d &rotation_matrix,
					   Eigen::Matrix<double, STATE_DIM, 1> &priori_state_estimate,
					   Eigen::Matrix<double, STATE_DIM, STATE_DIM> &priori_estimate_covariance);
	void update_phase(const Eigen::Vector3d &observation_vector, const Eigen::Matrix<double, STATE_DIM, 1> &priori_state_estimate,
					  const Eigen::Matrix<double, STATE_DIM, STATE_DIM> &priori_estimate_covariance);

	Eigen::Vector3d calc_func();

	Eigen::Matrix<double, STATE_DIM, 1> posteriori_state_estimate;
	Eigen::Matrix<double, STATE_DIM, STATE_DIM> posteriori_estimate_covariance;

	Eigen::Matrix<double, STATE_DIM, STATE_DIM> process_covariance;
	Eigen::Matrix<double, OBSERV_DIM, OBSERV_DIM> observation_covariance;
	Eigen::Matrix<double, OBSERV_DIM, STATE_DIM> observation_model;

	bool is_initialized = false;
};

} // namespace filters
