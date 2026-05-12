#include <iostream>
#include <iomanip>
#include <chrono>
#include <cmath>
#include <Eigen/Dense>

using namespace std::chrono;

namespace filters {

Kalman::Kalman(
		filters::Madgwick *madgwick,
		telemetry::MPU6050 *mpu6050,
		telemetry::BMP180 *bmp180
	)
	: madgwick(madgwick), mpu6050(mpu6050), bmp180(bmp180) {
	state_transition_model.setIdentity();
	control_input_model.setZero();

	priori_state_estimate.setZero();
	posteriori_state_estimate.setZero();

	control_vector.setZero();

	priori_estimate_covariance.setZero();
	posteriori_estimate_covariance.setZero();

	Eigen::Matrix<double, STATE_DIM, 1> process_temp{
	    PROCESS_NOISE_POSITION, PROCESS_NOISE_POSITION, PROCESS_NOISE_POSITION,
		PROCESS_NOISE_VELOCITY, PROCESS_NOISE_VELOCITY, PROCESS_NOISE_VELOCITY,
	    PROCESS_NOISE_ACCEL_BIAS, PROCESS_NOISE_ACCEL_BIAS, PROCESS_NOISE_ACCEL_BIAS
	};
	process_covariance = process_temp.asDiagonal();

	Eigen::Matrix<double, OBSERV_DIM, 1> observation_temp{
		OBSERVATION_NOISE_GPS, OBSERVATION_NOISE_GPS, OBSERVATION_NOISE_BAROM
	};
	observation_covariance = observation_temp.asDiagonal();

	observation_model.setZero();
	observation_model.block<OBSERV_DIM,OBSERV_DIM>(0,0) = \
		Eigen::Matrix<double, OBSERV_DIM, OBSERV_DIM>::Identity();
}

void Kalman::predict_phase() {
	static auto last_start = steady_clock::time_point{};
	auto now = steady_clock::now();

	duration<double> dt_temp;
	if (last_start == steady_clock::time_point{}) {
		dt_temp = duration<double>(0);
	} else {
		dt_temp = now - last_start;
	}
	last_start = now;

	double dt = dt_temp.count();

	state_transition_model.block<3,3>(0,3) = dt * I3;
	state_transition_model.block<3,3>(0,6) = -0.5 * dt * dt * rotation_matrix;
	state_transition_model.block<3,3>(3,6) = -dt * rotation_matrix;

	control_input_model.block<3,3>(0,0) = 0.5 * dt * dt * I3;
	control_input_model.block<3,3>(3,0) = dt * I3;

	priori_state_estimate = \
		state_transition_model*posteriori_state_estimate + control_input_model*control_vector;

	priori_estimate_covariance = \
		state_transition_model*posteriori_estimate_covariance*state_transition_model.transpose() + process_covariance;
}

void Kalman::update_phase() {
	Eigen::Matrix<double, STATE_DIM, OBSERV_DIM> kalman_gain_nominator = priori_estimate_covariance*observation_model.transpose();
	Eigen::Matrix<double, OBSERV_DIM, OBSERV_DIM> kalman_gain_denominator = observation_model*kalman_gain_nominator + observation_covariance;
	kalman_gain = kalman_gain_nominator * kalman_gain_denominator.inverse();

	Eigen::Vector3d predicted_observation = observation_model * priori_state_estimate;
	Eigen::Vector3d innovation;
	for(size_t i = 0; i < OBSERV_DIM; ++i) {
		innovation(i) = observation_vector(i) - predicted_observation(i);
	}

	posteriori_state_estimate = priori_state_estimate + kalman_gain*innovation;

	static const Eigen::Matrix<double, STATE_DIM, STATE_DIM> I = Eigen::Matrix<double, STATE_DIM, STATE_DIM>::Identity();
	posteriori_estimate_covariance = (I - kalman_gain*observation_model)*priori_estimate_covariance;
}

Vector3d Kalman::calc_control_vec() {
	static Eigen::Vector3d gravity_vec = Eigen::Vector3d(0.0, 0.0, -GRAVITY_ACCEL);

	Eigen::Quaterniond orient = madgwick->get_orient();
	Eigen::Vector3d accel = mpu6050->get_accel();

	Eigen::Vector3d control_vec = orient * accel + gravity_vec;
	return control_vec;
}

void Kalman::update() {
	Eigen::Vector3d control_vec;
	
	double height = bmp180->get_altitude();
	double latitude = 0.0;
	double longitude = 0.0;

	observation_vector << latitude, longitude, height;

	predict_phase();
	update_phase();
}

void Kalman::print_estimate() {
	static const Eigen::IOFormat fmt(Eigen::StreamPrecision, Eigen::DontAlignCols, ", ", ", ", "", "", "(", ")");
	using namespace std;

	cout << fixed << setprecision(4);
	cout << "State estimate (position): " << posteriori_state_estimate.format(fmt) <<  endl;
	cout << endl;
}

const Eigen::Vector3d Kalman::get_position() const {
	return Eigen::Vector3d(posteriori_state_estimate[0], posteriori_state_estimate[1], posteriori_state_estimate[2]);
}

const Eigen::Vector3d Kalman::get_velocity() const {
	return Eigen::Vector3d(posteriori_state_estimate[3], posteriori_state_estimate[4], posteriori_state_estimate[5]);
}

}
