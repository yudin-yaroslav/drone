#include "NEO6M.hpp"
#include <chrono>
#include <random>
#include <thread>

namespace telemetry {

NEO6M::NEO6M(bool mock_data) : mock_data(mock_data) {
	if (mock_data) {
		fix = true;
		std::thread(&NEO6M::loop, this).detach();
		return;
	}

	f_dev = open("/dev/ttyAMA0", O_RDONLY | O_NOCTTY);
	if (f_dev < 0) {
		log("Cannot open UART port", LogLevel::Error, log_name);
	}

	std::thread(&NEO6M::loop, this).detach();
}

void NEO6M::loop() {
	if (mock_data) {
		std::mt19937 rng(std::random_device{}());

		std::normal_distribution<double> location_noise(0.0, 0.05);

		while (true) {
			{
				std::lock_guard lock(data_mutex);

				location = Vec2(location_noise(rng), location_noise(rng));
			}

			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}

		return;
	}

	while (true) {
		std::string line = read_serial_line(f_dev);
		cout << line << endl;

		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
}

Vec2 NEO6M::get_location() const {
	std::lock_guard<std::mutex> lock(data_mutex);
	if (!fix) {
		log("GPS has no fix", LogLevel::Warning, log_name);
	}

	return location;
}

} // namespace telemetry
