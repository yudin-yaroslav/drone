#include "NEO6M.hpp"
#include <chrono>
#include <random>
#include <thread>
#include <string>

namespace telemetry {

static double nmea_to_decimal(double value) {
	double degrees = std::floor(value / 100.0);
	double minutes = value - degrees * 100.0;

	return degrees + minutes / 60.0;
}

static std::string get_current_time() {
	auto now = std::chrono::system_clock::now();
	std::time_t t = std::chrono::system_clock::to_time_t(now);

	std::ostringstream oss;
	oss << std::put_time(std::localtime(&t), "%H:%M:%S");
	return oss.str();
}

static std::vector<std::string> split(const std::string &str, char delim) {
	std::vector<std::string> parts;
	std::stringstream ss(str);
	std::string item;

	while (std::getline(ss, item, delim))
		parts.push_back(item);

	return parts;
}


RMC NEO6M::parse_rmc(const std::string &line) {
	auto fields = split(line.substr(0, line.find('*')), ',');

	if (fields.size() < 10)
		log("Invalid RMC sentence", LogLevel::Error, log_name);

	RMC rmc{};

	// Time: hhmmss.ss
	if (fields[1].size() >= 6) {
		rmc.hour = std::stoi(fields[1].substr(0, 2));
		rmc.minute = std::stoi(fields[1].substr(2, 2));
		rmc.second = std::stoi(fields[1].substr(4, 2));
	}

	rmc.valid = fields[2] == "A";

	if (!fields[3].empty()) {
		rmc.latitude = nmea_to_decimal(std::stod(fields[3]));

		if (fields[4] == "S")
			rmc.latitude = -rmc.latitude;
	}

	if (!fields[5].empty()) {
		rmc.longitude = nmea_to_decimal(std::stod(fields[5]));

		if (fields[6] == "W")
			rmc.longitude = -rmc.longitude;
	}

	if (!fields[7].empty())
		rmc.speed_knots = std::stod(fields[7]);

	// Date: ddmmyy
	if (fields[9].size() == 6) {
		rmc.day = std::stoi(fields[9].substr(0, 2));
		rmc.month = std::stoi(fields[9].substr(2, 2));
		rmc.year = 2000 + std::stoi(fields[9].substr(4, 2));
	}

	return rmc;
}

NEO6M::NEO6M(bool mock_data) : mock_data(mock_data) {
	if (mock_data) {
		rmc.valid = true;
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

		if (line.starts_with("$GPRMC")) {
			rmc = parse_rmc(line);

			std::lock_guard<std::mutex> lock(data_mutex);
			location = {rmc.latitude, rmc.longitude};
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}
}

Vec2 NEO6M::get_location() const {
	std::lock_guard<std::mutex> lock(data_mutex);
	if (!rmc.valid) {
		log(get_current_time()  + ": GPS has no fix", LogLevel::Warning, log_name);
	}

	return location;
}

} // namespace telemetry
