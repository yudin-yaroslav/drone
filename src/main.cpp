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
#include <csignal>

using namespace std;
using namespace telemetry;
using namespace filters;
using namespace communication;
using namespace motors;

#define RPI_HARDWARE true
#define SENSORS_CALIBRATED true
#define ESC_CALIBRATED true

std::atomic<bool> running = true;

void signal_handler(int) { running = false; }

int main() {
	std::signal(SIGINT, signal_handler);

	ExceptionChannel exception_channel;
	State state{};
	std::mutex state_mutex;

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
	Madgwick madgwick{0.1, 0.04, &accel_gyro, &magnetometer, exception_channel};

	// Control
	ESCController esc_pid{&madgwick, &esc_manager, exception_channel};

	if (RPI_HARDWARE) {
		if (!SENSORS_CALIBRATED) {
			accel_gyro.calibrate_accel(true, false);
			accel_gyro.calibrate_gyro();
			magnetometer.calibrate_flux(true, false);
		}

		if (!ESC_CALIBRATED) {
			esc_manager.calibrate_all();
		} else {
			esc_manager.arm_all();
		}
	}

	std::jthread filter_thread([&](std::stop_token st) {
		while (!st.stop_requested()) {
			std::this_thread::sleep_for(std::chrono::milliseconds(5));

			State local_state;

			{
				std::lock_guard lock(state_mutex);

				state.orientation = madgwick.get_orient().cast<float>();
				// state.position = kalman.get_position();

				local_state = state;
			}

			radio.send(local_state.orientation, PacketType::orientation);
		}
	});

	std::jthread telemetry_thread([&](std::stop_token st) {
		while (!st.stop_requested()) {
			std::this_thread::sleep_for(std::chrono::milliseconds(20));

			State local_state;

			{
				std::lock_guard lock(state_mutex);

				// state.location_optical = optical_flow.get_location();
				// state.location_gps = gps.get_location().cast<float>();
				state.altitude_barometer = static_cast<float>(barometer.get_altitude());
				state.angular_velocity_gyro = accel_gyro.get_gyro().cast<float>();
				state.acceleration_accel = accel_gyro.get_accel().cast<float>();
				state.flux = magnetometer.get_flux().cast<float>();
				// state.temperature = static_cast<float>(barometer.get_temperature());
				// state.pressure = static_cast<float>(barometer.get_pressure());

				local_state = state;
			}

			radio.send(local_state.altitude_barometer, PacketType::altitude_barometer);
			radio.send(local_state.angular_velocity_gyro, PacketType::angular_velocity_gyro);
			radio.send(local_state.acceleration_accel, PacketType::acceleration_accel);
			radio.send(local_state.flux, PacketType::flux);
			// radio.send(local_state.temperature, PacketType::temperature);
			// radio.send(local_state.pressure, PacketType::pressure);
		}
	});

	std::jthread PID_thread([&](std::stop_token st) {
		while (!st.stop_requested()) {
			std::this_thread::sleep_for(std::chrono::milliseconds(20));

			State local_state;

			{
				std::lock_guard lock(state_mutex);
				state.motor_throttles = to_float_array(esc_pid.get_motor_throttles());
				state.base_throttle = static_cast<float>(esc_pid.get_base_throttle());
				state.correction = esc_pid.get_correction().cast<float>();
				state.PID_coeffs = to_float_array(esc_pid.get_PID_coeffs());
				state.PID_gains = to_float_array(esc_pid.get_PID_gains());

				local_state = state;
			}

			radio.send(local_state.motor_throttles, PacketType::motor_throttles);
			radio.send(local_state.base_throttle, PacketType::base_throttle);
			radio.send(local_state.correction, PacketType::correction);
			radio.send(local_state.PID_coeffs, PacketType::PID_coeffs);
			radio.send(local_state.PID_gains, PacketType::PID_gains);
		}
	});

	while (running) {
		std::this_thread::sleep_for(std::chrono::milliseconds(10));

		while (auto eptr = exception_channel.pop()) {
			rethrow_exception(*eptr);
		}
	}

	return 0;
}
