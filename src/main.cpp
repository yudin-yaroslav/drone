// TODO: servos negative feedback
// TODO: kalman position
// TODO: incorporate altitude into optical flow position estimation

#include "AK09911C.hpp"
#include "BMP180.hpp"
#include "MPU6050.hpp"
#include "NEO6M.hpp"
#include "kalman.hpp"
#include "madgwick.hpp"
#include "optical_flow.hpp"
#include "udp.hpp"

#include <chrono>
#include <iostream>
#include <thread>

using namespace std;
using namespace telemetry;
using namespace filters;
using namespace udp;

#define RPI_HARDWARE true

int main() {
	if (RPI_HARDWARE) {
		AK09911C compass = AK09911C();
		MPU6050 accel_gyro = MPU6050();
		BMP180 barometer = BMP180();
		// NEO6M gps = NEO6M();

		Madgwick madgwick = Madgwick(&accel_gyro, &compass, 0.1);
		OpticalFlowTracker optical_flow = OpticalFlowTracker(&madgwick, true);
		Kalman kalman = Kalman(&madgwick, &accel_gyro, &barometer, &optical_flow);

		UDP udp = UDP(5005);

		Eigen::Quaterniond orientation;

		Eigen::Vector3d angular_velocity;
		Eigen::Vector3d acceleration;
		Eigen::Vector3d flux_density;
		Eigen::Vector3d position;

		Eigen::Vector2d location;

		double heading;
		double altitude;
		double temperature;
		double pressure;

		std::cout << "\033[33m";
		std::cout << "[INIT] Waiting for barometer to stabilize..." << std::endl;
		while (true) {
			if (barometer.get_pressure() > 0.0) {
				std::cout << "[INIT] Barometer online. Pressure: " << barometer.get_pressure() << " hPa" << std::endl;
				break;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}

		std::cout << "[INIT] Warming up orientation filter..." << std::endl;
		for (int i = 0; i < 200; ++i) {
			madgwick.update();
			std::this_thread::sleep_for(std::chrono::milliseconds(2));
		}
		std::cout << "[INIT] System ready. Starting real-time estimation loop." << std::endl;
		std::cout << "\033[0m" << std::endl;

		int counter = 0;
		while (1) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			madgwick.update();
			kalman.update();

			if (counter % 100 == 0) {
				orientation = madgwick.get_orient();
				position = kalman.get_position();

				location = optical_flow.get_location();
				altitude = barometer.get_altitude();

				angular_velocity = accel_gyro.get_gyro();
				acceleration = accel_gyro.get_accel();

				flux_density = compass.get_flux_density();

				heading = madgwick.get_heading();
				temperature = barometer.get_temperature();
				pressure = barometer.get_pressure();

				udp.send_telemetry(telemetry_field("orientation", orientation), telemetry_field("position", position),

								   telemetry_field("location", location), telemetry_field("altitude", altitude),

								   telemetry_field("angular_velocity", angular_velocity),
								   telemetry_field("acceleration", acceleration),

								   telemetry_field("flux_density", flux_density),

								   telemetry_field("heading", heading), telemetry_field("temperature", temperature),
								   telemetry_field("pressure", pressure));
			}

			counter++;
		}
	} else {
		// OpticalFlowTracker tracker = OpticalFlowTracker();
		// double pos_x, pos_y;
		//
		// cv::Mat display_frame;
		// while (true) {
		// 	display_frame = tracker.get_frame();
		//
		// 	if (!display_frame.empty()) {
		// 		cv::imshow("Real-Time Optical Flow", display_frame);
		// 	}
		//
		// 	pos_x = tracker.get_pos_x();
		// 	pos_y = tracker.get_pos_y();
		//
		// 	cout << pos_x << " " << pos_y << endl;
		//
		// 	char key = (char)cv::waitKey(1);
		// 	if (key == 'q' || key == 'Q') {
		// 		break;
		// 	}
		// }
	}

	return 0;
}
