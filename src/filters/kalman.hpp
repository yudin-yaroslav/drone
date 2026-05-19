#pragma once

#include "MPU6050.hpp"
#include "BMP180.hpp"
#include "NEO6M.hpp"
#include "madgwick.hpp"
#include <chrono>
#include <arpa/inet.h>

namespace filters {

const Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();

class Kalman {
public:
	static constexpr double PROCESS_NOISE_POSITION = 0.001;
	static constexpr double PROCESS_NOISE_VELOCITY = 0.001;
	static constexpr double PROCESS_NOISE_ACCEL_BIAS = 0.0001;

	static constexpr double OBSERVATION_NOISE_BAROM = 50.0;
	static constexpr double OBSERVATION_NOISE_GPS = 10.0;

	static constexpr int STATE_DIM = 9; // p_x, p_y, p_z, v_x, v_y, v_z, b_ax, b_ay, b_az
	static constexpr int CONTROL_DIM = 3; // a_x, a_y, a_z
	static constexpr int OBSERV_DIM = 3; // p_x, p_y, p_z

	Kalman(
		filters::Madgwick *madgwick,
		telemetry::MPU6050 *mpu6050,
		telemetry::BMP180 *bmp180,
		telemetry::NEO6M *neo6m
	);
	
	void update();
	void print_estimate();

	const Eigen::Vector3d get_position() const;
	const Eigen::Vector3d get_velocity() const;
private:
	filters::Madgwick *madgwick;
	telemetry::MPU6050 *mpu6050;
	telemetry::BMP180 *bmp180;
	telemetry::NEO6M *neo6m;
	
	void predict_phase(double dt);
	void update_phase();

	Eigen::Vector3d calc_func();

	Eigen::Matrix3d rotation_matrix;

	Eigen::Matrix<double, STATE_DIM, STATE_DIM> state_transition_model; // A
	Eigen::Matrix<double, STATE_DIM, CONTROL_DIM> control_input_model; // B

	Eigen::Matrix<double, STATE_DIM, 1> priori_state_estimate; // x_k^-
	Eigen::Matrix<double, STATE_DIM, 1> posteriori_state_estimate; // x_k

	Eigen::Matrix<double, CONTROL_DIM, 1> control_vector; // u_k
	
	Eigen::Matrix<double, STATE_DIM, STATE_DIM> priori_estimate_covariance; // P_k^-
	Eigen::Matrix<double, STATE_DIM, STATE_DIM> posteriori_estimate_covariance; // P_k
	
	Eigen::Matrix<double, STATE_DIM, STATE_DIM> process_covariance; // Q
	Eigen::Matrix<double, OBSERV_DIM, OBSERV_DIM> observation_covariance; // R
	
	Eigen::Matrix<double, STATE_DIM, OBSERV_DIM> kalman_gain; // K
	Eigen::Matrix<double, OBSERV_DIM, STATE_DIM> observation_model; // H
	
	Eigen::Matrix<double, OBSERV_DIM, 1> observation_vector; // y_k

	bool is_initialized = false;
};

}
