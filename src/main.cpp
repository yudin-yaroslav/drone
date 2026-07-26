#include "AK09911C.hpp"
#include "BMP180.hpp"
#include "MPU6050.hpp"
#include "NEO6M.hpp"
#include "csv_logger.hpp"
#include "esc_controller.hpp"
#include "madgwick.hpp"
#include "network.hpp"
#include "pwm_manager.hpp"
#include "radio.hpp"
#include "state.hpp"
#include "transport.hpp"
#include <csignal>

using namespace std;
using namespace telemetry;
using namespace filters;
using namespace communication;
using namespace motors;

#define RPI_HARDWARE true
#define SENSORS_CALIBRATED true
#define RADIO_AVAILABLE false
#define GPS_AVAILABLE false

std::atomic<bool> running = true;

void signal_handler(int) { running = false; }

int main() {
	std::signal(SIGINT, signal_handler);

	ExceptionChannel exception_channel;
	State state{};
	std::mutex state_mutex;

	// Communication
	TransportManager transport_manager{exception_channel};
	NetworkChannel network{"192.168.4.7", 5005, false};
	RadioChannel radio{25, 0, RPI_HARDWARE && RADIO_AVAILABLE, exception_channel};

	TransportStreamBuf transport_stream(std::cout.rdbuf(), &transport_manager);
	std::cout.rdbuf(&transport_stream);

	CsvLogger csv_telemetry_logger{"telemetry_"};

	// Sensors
	MPU6050 accel_gyro{RPI_HARDWARE, exception_channel};
	AK09911C magnetometer{RPI_HARDWARE, exception_channel};
	NEO6M gps{RPI_HARDWARE && GPS_AVAILABLE, exception_channel};
	BMP180 barometer{RPI_HARDWARE, exception_channel};

	// Actuators
	PWMManager pwm_manager{RPI_HARDWARE};
	ServoManager servo_manager{&pwm_manager, {8, 9}};
	ESCManager esc_manager{&pwm_manager, {0, 1, 2, 3}};

	// Filters
	Madgwick madgwick{0.01, 0.01, &accel_gyro, &magnetometer, exception_channel};

	// Control
	ESCController esc_pid{&madgwick, &accel_gyro, &esc_manager, exception_channel};

	transport_manager.add_transport_channel(&network);
	if (RADIO_AVAILABLE)
		transport_manager.add_transport_channel(&radio);
	transport_manager.set_pid_controller(&esc_pid);
	transport_manager.set_esc_manager(&esc_manager);

	// accel_gyro.calibrate_gyro();
	// magnetometer.calibrate_flux(true, false);

	using namespace std::chrono;
	std::this_thread::sleep_for(milliseconds(500));

	std::jthread radio_thread([&](std::stop_token st) {
		auto next_orientation = steady_clock::now();
		auto next_telemetry = next_orientation;

		while (!st.stop_requested()) {
			const auto now = steady_clock::now();

			if (now >= next_orientation) {
				next_orientation += milliseconds(5);

				State local_state;

				{
					std::lock_guard lock(state_mutex);

					state.orientation = madgwick.get_orient().cast<float>();
					local_state = state;
				}

				transport_manager.transmit(local_state.orientation, PacketType::orientation);
			}

			if (now >= next_telemetry) {
				next_telemetry += milliseconds(20);

				State local_state;

				{
					std::lock_guard lock(state_mutex);

					state.altitude_barometer = static_cast<float>(barometer.get_altitude());
					state.angular_velocity_gyro = accel_gyro.get_gyro().cast<float>();
					state.acceleration_accel = accel_gyro.get_accel().cast<float>();
					state.flux = magnetometer.get_flux().cast<float>();
					// state.temperature = static_cast<float>(barometer.get_temperature());
					// state.pressure = static_cast<float>(barometer.get_pressure());

					state.motor_throttles = to_float_array(esc_pid.get_motor_throttles());
					state.base_throttle = static_cast<float>(esc_pid.get_base_throttle());
					state.desired_tilt = esc_pid.get_desired_tilt().cast<float>();
					state.desired_rate = esc_pid.get_desired_rate().cast<float>();
					state.outer_PID_coeffs = to_float_array(esc_pid.get_tilt_PID_coeffs());
					state.inner_PID_coeffs = to_float_array(esc_pid.get_rate_PID_coeffs());
					// state.PID_gains = to_float_array(esc_pid.get_PID_gains());

					local_state = state;
				}
				cerr << local_state.desired_tilt << endl;

				transport_manager.transmit(local_state.altitude_barometer, PacketType::altitude_barometer);
				transport_manager.transmit(local_state.angular_velocity_gyro, PacketType::angular_velocity_gyro);
				transport_manager.transmit(local_state.acceleration_accel, PacketType::acceleration_accel);
				transport_manager.transmit(local_state.flux, PacketType::flux);
				// transport_manager.transmit(local_state.temperature, PacketType::temperature);
				// transport_manager.transmit(local_state.pressure, PacketType::pressure);

				transport_manager.transmit(local_state.motor_throttles, PacketType::motor_throttles);
				transport_manager.transmit(local_state.base_throttle, PacketType::base_throttle);
				transport_manager.transmit(local_state.desired_tilt, PacketType::desired_tilt);
				transport_manager.transmit(local_state.desired_rate, PacketType::desired_rate);
				transport_manager.transmit(local_state.outer_PID_coeffs, PacketType::outer_PID_coeffs);
				transport_manager.transmit(local_state.inner_PID_coeffs, PacketType::inner_PID_coeffs);

				csv_telemetry_logger.log(local_state);
			}

			std::this_thread::sleep_for(milliseconds(1));
		}
	});

	// std::jthread frequency_thread([&](std::stop_token st) {
	// 	using namespace std::chrono;
	//
	// 	while (!st.stop_requested()) {
	// 		std::this_thread::sleep_for(milliseconds(1000));
	//
	// 		cout << "Madgwick frequency: " << madgwick.get_frequency() << " Hz;  ";
	// 		cout << "Accel and Gyro frequency: " << accel_gyro.get_frequency() << " Hz;  ";
	// 		cout << "Magnetometer frequency: " << magnetometer.get_frequency() << " Hz\n";
	// 	}
	// });

	try {
		while (running) {
			std::this_thread::sleep_for(std::chrono::milliseconds(10));

			while (auto eptr = exception_channel.pop()) {
				std::rethrow_exception(*eptr);
			}
		}
	} catch (const NormalShutdown &) {
		cout << format_log("Flight termination requested by remote controller. Initiating graceful shutdown.", LogLevel::Info)
			 << endl;
		return 0;
	} catch (const std::exception &e) {
		std::cerr << e.what() << '\n';
		return 1;
	}

	return 0;
}
