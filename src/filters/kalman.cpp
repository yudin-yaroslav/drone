#include <iostream>
#include <iomanip>
#include <chrono>
#include <cmath>
#include <Eigen/Dense>

#include "kalman.hpp"

using namespace std::chrono;

namespace filters {

Kalman::Kalman(
		filters::Madgwick *madgwick,
		telemetry::MPU6050 *mpu6050,
		telemetry::BMP180 *bmp180,
		telemetry::NEO6M *neo6m
	)
	: madgwick(madgwick), mpu6050(mpu6050), bmp180(bmp180), neo6m(neo6m) {
	state_transition_model.setIdentity();
	control_input_model.setZero();

	priori_state_estimate.setZero();
	posteriori_state_estimate.setZero();

	control_vector.setZero();

	priori_estimate_covariance.setIdentity();
    posteriori_estimate_covariance.setIdentity();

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

void Kalman::predict_phase(double dt) {
	rotation_matrix = madgwick->get_orient().toRotationMatrix();

	state_transition_model.block<3,3>(0,3) = dt * I3;
	state_transition_model.block<3,3>(0,6) = -0.5 * dt * dt * rotation_matrix;
	state_transition_model.block<3,3>(3,6) = -dt * rotation_matrix;

	control_input_model.block<3,3>(0,0) = 0.5 * dt * dt * rotation_matrix;
	control_input_model.block<3,3>(3,0) = dt * rotation_matrix;

	priori_state_estimate = \
		state_transition_model*posteriori_state_estimate + control_input_model*control_vector;

	priori_estimate_covariance = \
		state_transition_model*posteriori_estimate_covariance*state_transition_model.transpose() + (process_covariance*dt);
}

void Kalman::update_phase() {
	Eigen::Matrix<double, STATE_DIM, OBSERV_DIM> kalman_gain_nominator = priori_estimate_covariance*observation_model.transpose();
	Eigen::Matrix<double, OBSERV_DIM, OBSERV_DIM> kalman_gain_denominator = observation_model*kalman_gain_nominator + observation_covariance;
	kalman_gain = kalman_gain_nominator * kalman_gain_denominator.inverse();

	Eigen::Vector3d innovation = observation_vector - (observation_model * priori_state_estimate);

	posteriori_state_estimate = priori_state_estimate + kalman_gain*innovation;

	static const Eigen::Matrix<double, STATE_DIM, STATE_DIM> I = Eigen::Matrix<double, STATE_DIM, STATE_DIM>::Identity();
	posteriori_estimate_covariance = (I - kalman_gain*observation_model)*priori_estimate_covariance;
}

void Kalman::update() {
    static auto last_start = steady_clock::now();
    auto now = steady_clock::now();
    double dt = duration<double>(now - last_start).count();
    last_start = now;

    if (dt <= 0.0) return;

    Eigen::Vector3d accel = mpu6050->get_accel();
    double altitude = bmp180->get_altitude();
    Eigen::Vector2d location = neo6m->get_location();

    observation_vector << location.x(), location.y(), altitude;
	if (!is_initialized) {
		if (location.x() != 0.0 && altitude < 10000.0) {
			posteriori_state_estimate(0) = location.x();
            posteriori_state_estimate(1) = location.y();
            posteriori_state_estimate(2) = altitude;
		}
		is_initialized = true;
	}

    // u = a_measured + R_transpose * G
    Eigen::Vector3d gravity_nav(0.0, 0.0, -GRAVITY_ACCEL);
    rotation_matrix = madgwick->get_orient().toRotationMatrix();
    control_vector = accel + rotation_matrix.transpose() * gravity_nav;

	// std::cout << accel.norm() << std::endl;
	// std::cout << (rotation_matrix * accel).norm() << std::endl;
	// std::cout << (rotation_matrix * accel - gravity_nav).norm() << std::endl;
	// std::cout << std::endl;

    predict_phase(dt);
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
