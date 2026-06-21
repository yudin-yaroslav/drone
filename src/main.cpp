// TODO: save config files elsewhere, not in build/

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

using namespace std;
using namespace telemetry;
using namespace filters;
using namespace communication;
using namespace motors;

#define RPI_HARDWARE true
#define SENSORS_CALIBRATED true
#define ESC_CALIBRATED true

void test_esc(ESCManager* esc, double max_throttle)
{
	max_throttle = std::clamp(max_throttle, 0.0, 1.0);

	for (double throttle = 0.0; throttle <= max_throttle + 1e-9; throttle += 0.1) {
		esc->set_throttle_all(throttle);
		std::cout << "Throttle: " << throttle << '\n';
		std::this_thread::sleep_for(std::chrono::seconds(2));
	}

	esc->set_throttle_all(0.0);
}

int main() {
	ExceptionChannel exception_channel;
	State state{};

	// Sensors
	MPU6050 accel_gyro{RPI_HARDWARE, exception_channel};
	AK09911C magnetometer{RPI_HARDWARE, exception_channel};
	NEO6M gps{RPI_HARDWARE, exception_channel};
	BMP180 barometer{RPI_HARDWARE, exception_channel};

	// Communication
	UDPClient udp{"192.168.0.101", 5005, true};
	RadioClient radio{22, 0, RPI_HARDWARE};

	// Actuators
	PWMManager pwm_manager{RPI_HARDWARE};
	ServoManager servo_manager{&pwm_manager, {8, 9}};
	ESCManager esc_manager{&pwm_manager, {0, 1, 2, 3}};

	// Filters
	Madgwick madgwick{0.1, 0.01, &accel_gyro, &magnetometer, exception_channel};

	// Control
	ESCController esc_pid{&madgwick, &esc_manager, exception_channel};

	if (RPI_HARDWARE) {
		if (!SENSORS_CALIBRATED) {
			accel_gyro.calibrate_accel(true, false);
			magnetometer.calibrate_flux(true, false);
		}

		if (!ESC_CALIBRATED) {
			esc_manager.calibrate_all();
		} else {
			esc_manager.arm_all();
		}
	}

	double speed = 0.0;
	std::string inp;

	while (true) {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));

		while (auto eptr = exception_channel.pop()) {
			rethrow_exception(*eptr);
		}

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

		// print_state(state);

		esc_manager.set_throttle_all(speed);

		std::getline(std::cin, inp);
		if (inp == "q") {
			speed -= 0.1;
			std::cout << "speed = " << speed << "\n";
		} else if (inp == "e") {
			speed += 0.1;
			std::cout << "speed = " << speed << "\n";
		} else if (inp == "d") {
			speed += 0.01;
			std::cout << "speed = " << speed << "\n";
		} else if (inp == "a") {
			speed -= 0.01;
			std::cout << "speed = " << speed << "\n";
		} else if (inp == "stop") {
			break;
		}
	}

	return 0;
}
