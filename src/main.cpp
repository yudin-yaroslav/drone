// TODO: servos negative feedback
// TODO: kalman position
// TODO: incorporate altitude into optical flow position estimation

#include "MPU6050.hpp"
#include "xmacro.hpp"
// #include "AK09911C.hpp"
// #include "BMP180.hpp"
// #include "NEO6M.hpp"
// #include "camera_controller.hpp"
// #include "kalman.hpp"
// #include "madgwick.hpp"
// #include "optical_flow.hpp"
// #include "radio.hpp"
// #include "udp.hpp"

#include <chrono>
#include <thread>

using namespace std;
using namespace telemetry;
// using namespace filters;
using namespace communication;
// using namespace motors;

#define RPI_HARDWARE true

int main() {
	MPU6050 accel_gyro{!RPI_HARDWARE};
	// accel_gyro.calibrate_accel(true, false);

	// AK09911C compass{};
	// MPU6050 accel_gyro{false};
	// BMP180 barometer{};
	// NEO6M gps{};

	// Madgwick madgwick{&accel_gyro, nullptr, 0.5};
	// OpticalFlowTracker optical_flow{&madgwick, true};
	// Kalman kalman{&madgwick, &accel_gyro, &barometer, &optical_flow};

	// ServoManager servo_manager{};
	// CameraController camera_controller{&madgwick, &servo_manager};

	// UDPClient udp{"100.64.115.113", 5005};
	// RadioClient radio{22, 0};

	State state;

	while (true) {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));

		// camera_controller.update();

		// state.orientation = madgwick.get_orient();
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

		// std::string json_payload = communication::serialize_to_json(state);

		// udp.send(json_payload.data(), json_payload.size());
		// radio.send(json_payload.data(), json_payload.size());

		print_state(state);
		// cout << state.acceleration_accel.norm() << endl;
	}

	return 0;
}
