// TODO: servos negative feedback
// TODO: kalman position
// TODO: incorporate altitude into optical flow position estimation

#include "AK09911C.hpp"
#include "MPU6050.hpp"
#include "xmacro.hpp"
// #include "BMP180.hpp"
// #include "NEO6M.hpp"
// #include "camera_controller.hpp"
// #include "kalman.hpp"
#include "madgwick.hpp"
// #include "optical_flow.hpp"
// #include "radio.hpp"
// #include "udp.hpp"

#include <chrono>
#include <thread>

using namespace std;
using namespace telemetry;
using namespace filters;
using namespace communication;
// using namespace motors;

#define RPI_HARDWARE true
#define CALIBRATED true

int main() {
	MPU6050 accel_gyro{!RPI_HARDWARE};
	AK09911C magnetometer{!RPI_HARDWARE};

	Madgwick madgwick{0.1};

	if (!CALIBRATED) {
		accel_gyro.calibrate_accel(true, false);
		magnetometer.calibrate_flux(true, false);
	}

	accel_gyro.attach_magnetometer(&magnetometer);

	madgwick.attach_accel_gyro(&accel_gyro);
	madgwick.attach_magnetometer(&magnetometer);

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

		state.orientation = madgwick.get_orient();
		// state.position = kalman.get_position();
		// state.location_optical = optical_flow.get_location();
		// state.location_gps = gps.get_location();
		// state.altitude_barometer = barometer.get_altitude();
		state.angular_velocity_gyro = accel_gyro.get_gyro();
		state.acceleration_accel = accel_gyro.get_accel();
		state.flux = magnetometer.get_flux();
		state.heading_compass = magnetometer.get_yaw();
		// state.temperature = barometer.get_temperature();
		// state.pressure = barometer.get_pressure();

		// std::string json_payload = communication::serialize_to_json(state);

		// udp.send(json_payload.data(), json_payload.size());
		// radio.send(json_payload.data(), json_payload.size());

		print_state(state);
	}

	return 0;
}
