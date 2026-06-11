#include "AK09911C.hpp"
#include "MPU6050.hpp"
#include "NEO6M.hpp"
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

#define RPI_HARDWARE false
#define CALIBRATED true

int main() {
	MPU6050 accel_gyro{!RPI_HARDWARE};
	AK09911C magnetometer{!RPI_HARDWARE};
	NEO6M gps{!RPI_HARDWARE};

	Madgwick madgwick{0.1, 0.005};

	if (!CALIBRATED) {
		accel_gyro.calibrate_accel(true, false);
		magnetometer.calibrate_flux(true, false);
	}

	madgwick.attach_accel_gyro(&accel_gyro);
	madgwick.attach_magnetometer(&magnetometer);

	PWMManager pwm_manager{};
	ServoManager servo_manager{&pwm_manager, {0, 1}};
	ESCManager esc_manager{&pwm_manager, {4, 5, 6, 7}};

	UDPClient udp{"192.168.0.101", 5005};
	RadioClient radio{22, 0, RPI_HARDWARE};

	State state;

	int speed = 1200;
	std::string inp;

	while (true) {
		// std::this_thread::sleep_for(std::chrono::milliseconds(100));
		//
		// state.orientation = madgwick.get_orient();
		// // state.position = kalman.get_position();
		// // state.location_optical = optical_flow.get_location();
		// state.location_gps = gps.get_location();
		// // state.altitude_barometer = barometer.get_altitude();
		// state.angular_velocity_gyro = accel_gyro.get_gyro();
		// state.acceleration_accel = accel_gyro.get_accel();
		// state.flux = magnetometer.get_flux();
		// // state.temperature = barometer.get_temperature();
		// // state.pressure = barometer.get_pressure();
		//
		// std::string json_payload = communication::serialize_to_json(state);
		//
		// udp.send(json_payload.data(), json_payload.size());
		// radio.send(json_payload.data(), json_payload.size());
		//
		// print_state(state);

		// esc_manager.set_servo_pulsewidth(0, speed);
		//
		// std::getline(std::cin, inp);
		// if (inp == "q") {
		// 	speed -= 100;
		// 	std::cout << "speed = " << speed << "\n";
		// } else if (inp == "e") {
		// 	speed += 100;
		// 	std::cout << "speed = " << speed << "\n";
		// } else if (inp == "d") {
		// 	speed += 10;
		// 	std::cout << "speed = " << speed << "\n";
		// } else if (inp == "a") {
		// 	speed -= 10;
		// 	std::cout << "speed = " << speed << "\n";
		// } else if (inp == "stop") {
		// 	esc_manager.stop(0);
		// 	esc_manager.stop(1);
		// 	esc_manager.stop(2);
		// 	esc_manager.stop(3);
		// 	break;
		// }
	}

	return 0;
}
