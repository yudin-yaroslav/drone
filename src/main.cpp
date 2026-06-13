#include "AK09911C.hpp"
#include "BMP180.hpp"
#include "MPU6050.hpp"
#include "NEO6M.hpp"
#include "esc_controller.hpp"
#include "madgwick.hpp"
#include "pwm_manager.hpp"
#include "radio.hpp"
#include "state.hpp"
#include "udp.hpp"

#include <chrono>
#include <thread>

using namespace std;
using namespace telemetry;
using namespace filters;
using namespace communication;
using namespace motors;

#define RPI_HARDWARE true
#define CALIBRATED true

int main() {
	// telemetry
	MPU6050 accel_gyro{RPI_HARDWARE};
	AK09911C magnetometer{RPI_HARDWARE};
	// NEO6M gps{RPI_HARDWARE};
	BMP180 barometer{RPI_HARDWARE};

	// filters
	Madgwick madgwick{0.1, 0.01, &accel_gyro, &magnetometer};

	// motors
	PWMManager pwm_manager{RPI_HARDWARE};
	ServoManager servo_manager{&pwm_manager, {0, 1}};
	ESCManager esc_manager{&pwm_manager, {4, 5, 6, 7}};
	ESCController esc_pid{&madgwick};

	// communication
	UDPClient udp{"192.168.0.101", 5005, true};
	// RadioClient radio{22, 0, RPI_HARDWARE};
	State state;

	if (!CALIBRATED) {
		accel_gyro.calibrate_accel(true, false);
		magnetometer.calibrate_flux(true, false);
		esc_manager.calibrate_all();
	}
	// if (RPI_HARDWARE) {
	// 	esc_manager.arm_all();
	// }

	while (true) {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));

		state.orientation = madgwick.get_orient();
		// state.position = kalman.get_position();
		// state.location_optical = optical_flow.get_location();
		// state.location_gps = gps.get_location();
		state.altitude_barometer = barometer.get_altitude();
		state.angular_velocity_gyro = accel_gyro.get_gyro();
		state.acceleration_accel = accel_gyro.get_accel();
		state.flux = magnetometer.get_flux();
		state.temperature = barometer.get_temperature();
		state.pressure = barometer.get_pressure();

		std::string json_payload = communication::serialize_to_json(state);

		udp.send(json_payload.data(), json_payload.size());
		// radio.send(json_payload.data(), json_payload.size());

		cout << esc_pid.get_correction() << endl;

		// print_state(state);
	}

	return 0;
}
