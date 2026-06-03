// TODO: servos negative feedback
// TODO: kalman position
// TODO: incorporate altitude into optical flow position estimation

#include "AK09911C.hpp"
#include "BMP180.hpp"
#include "MPU6050.hpp"
#include "NEO6M.hpp"
#include "camera_controller.hpp"
#include "kalman.hpp"
#include "madgwick.hpp"
#include "optical_flow.hpp"
#include "radio.hpp"
#include "udp.hpp"
#include "xmacro.hpp"

#include <chrono>
#include <iostream>
#include <thread>

using namespace std;
using namespace telemetry;
using namespace filters;
using namespace communication;
using namespace motors;

int main() {
	// AK09911C compass{};
	MPU6050 accel_gyro{false};
	BMP180 barometer{};
	// NEO6M gps{};

	Madgwick madgwick{&accel_gyro, nullptr, 0.5};
	// OpticalFlowTracker optical_flow{&madgwick, true};
	// Kalman kalman{&madgwick, &accel_gyro, &barometer, &optical_flow};

	// ServoManager servo_manager{};
	// CameraController camera_controller{&madgwick, &servo_manager};

	UDPClient udp{"100.64.115.113", 5005};
	// RadioClient radio{22, 0};

	State state;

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

	auto last_send = std::chrono::steady_clock::now();

	while (true) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
		madgwick.update();
		// kalman.update();

		auto now = std::chrono::steady_clock::now();
		if (now - last_send >= std::chrono::milliseconds(100)) {
			last_send = now;
			// camera_controller.update();

			state.orientation = madgwick.get_orient();
			// state.position = kalman.get_position();
			// state.location_optical = optical_flow.get_location();
			// state.location_gps = gps.get_location();
			// state.altitude_barometer = barometer.get_altitude();
			state.angular_velocity_gyro = accel_gyro.get_gyro();
			state.acceleration_accel = accel_gyro.get_accel();
			// state.flux_density_compass = compass.get_flux_density();
			// state.heading_compass = madgwick.get_heading();
			// state.temperature = barometer.get_temperature();
			// state.pressure = barometer.get_pressure();

			std::string json_payload = communication::serialize_to_json(state);

			udp.send(json_payload.data(), json_payload.size());
			// radio.send(json_payload.data(), json_payload.size());
		}
	}

	return 0;
}
