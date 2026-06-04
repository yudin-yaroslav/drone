// AK09911C
//
// See the datasheet:
// https://www.allelcoelec.com/datasheets.b7/AK09911C.pdf?srsltid=AfmBOopB7wUiz_fYuzZHQEyx_0QNx4thF6Imxj84beRCzpXRru6FTRlx

#include "AK09911C.hpp"

#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>

namespace telemetry {

AK09911C::AK09911C(bool mock_data) : mock_data(mock_data) {
	if (mock_data) {
		available = true;
		std::thread(&AK09911C::loop, this).detach();
		return;
	}

	f_dev = open("/dev/i2c-1", O_RDWR);
	if (f_dev < 0) {
		log("Cannot open I2C bus", LogLevel::Error, log_name);
	}

	if (ioctl(f_dev, I2C_SLAVE, AK09911C_ADDR) < 0) {
		log("Address not found on I2C bus", LogLevel::Error, log_name);
	}

	int wia1 = i2c_smbus_read_byte_data(f_dev, AK09911C_WIA1);
	int wia2 = i2c_smbus_read_byte_data(f_dev, AK09911C_WIA2);

	if (wia1 < 0 || wia2 < 0) {
		log("Failed to communicate with AK09911C", LogLevel::Error, log_name);
	}

	if (static_cast<uint8_t>(wia1) != AK09911C_WIA1_VALUE || static_cast<uint8_t>(wia2) != AK09911C_WIA2_VALUE) {
		log("Unexpected WHO_AM_I value", LogLevel::Error, log_name);
	}

	i2c_smbus_write_byte_data(f_dev, AK09911C_CNTL2, AK09911C_MODE_CONT_100HZ);

	read_calib();
	if (!A_flux.isZero(0)) {
		calibrated = true;
	}

	std::thread(&AK09911C::loop, this).detach();
}

void AK09911C::read_calib() {
	std::ifstream file(log_name + ".txt");

	if (!file.is_open()) {
		log("Failed to open calibration file", LogLevel::Error, log_name);
	}

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			file >> A_flux(i, j);
		}
	}

	for (int i = 0; i < 3; i++) {
		file >> b_flux(i);
	}

	if (!file) {
		log("Invalid calibration file format", LogLevel::Error, log_name);
	}
}

void AK09911C::write_calib() {
	std::ofstream file(log_name + ".txt");

	if (!file.is_open()) {
		log("Failed to open calibration file for writing", LogLevel::Error, log_name);
		return;
	}

	file << std::setprecision(17);

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			file << A_flux(i, j) << ' ';
		}
		file << '\n';
	}
	file << '\n';
	for (int i = 0; i < 3; i++) {
		file << b_flux(i) << ' ';
	}
	file << '\n';

	if (!file) {
		log("Failed to write calibration file", LogLevel::Error, log_name);
	}
}

std::optional<Eigen::Vector3i> AK09911C::read_raw_flux() {
	using namespace std::chrono_literals;

	uint8_t raw_buf[6];
	int res = i2c_smbus_read_i2c_block_data(f_dev, AK09911C_HXL, 6, raw_buf);

	if (res < 0) {
		log("Failed to read magnetometer data", LogLevel::Error, log_name);
		std::this_thread::sleep_for(5ms);
		return std::nullopt;
	}

	if (res != 6) {
		log("Short magnetometer read. Expected 6 bytes, got " + std::to_string(res), LogLevel::Warning, log_name);
		std::this_thread::sleep_for(5ms);
		return std::nullopt;
	}

	// int16_t x = static_cast<int16_t>((raw_buf[1] << 8) | raw_buf[0]);
	// int16_t y = static_cast<int16_t>((raw_buf[3] << 8) | raw_buf[2]);
	// int16_t z = static_cast<int16_t>((raw_buf[5] << 8) | raw_buf[4]);

	int16_t x = (raw_buf[1] << 8) | raw_buf[0];
	int16_t y = (raw_buf[3] << 8) | raw_buf[2];
	int16_t z = (raw_buf[5] << 8) | raw_buf[4];

	return Eigen::Vector3i(x, y, z);
}

Vec3 AK09911C::calc_flux(Vec3 raw_flux) const {
	if (calibrated) {
		return A_flux * (raw_flux - b_flux);
	} else {
		return raw_flux;
	}
}

double AK09911C::calc_yaw(Vec3 flux) const {
	double roll = tilt.x();
	double pitch = tilt.y();

	double mx = flux.x();
	double my = flux.y();
	double mz = flux.z();

	double mx_h =
		mx * std::cos(pitch) +
		mz * std::sin(pitch);

	double my_h =
		mx * std::sin(roll) * std::sin(pitch) +
		my * std::cos(roll) -
		mz * std::sin(roll) * std::cos(pitch);

	double yaw_mag = -std::atan2(my_h, mx_h);
	double yaw_true = yaw_mag + MAG_DECLINATION;

	yaw_true = std::fmod(yaw_true, 2.0 * std::numbers::pi);
	if (yaw_true < 0.0)
		yaw_true += 2.0 * std::numbers::pi;

	return yaw_true;
}

void AK09911C::loop() {
	if (mock_data) {
		std::mt19937 rng(std::random_device{}());

		std::normal_distribution<double> flux_noise(0.0, 0.1);

		const Vec3 earth_field(20.0, 0.0, -45.0);

		while (true) {
			{
				std::lock_guard lock(data_mutex);

				flux = earth_field + Vec3(flux_noise(rng), flux_noise(rng), flux_noise(rng));
			}

			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}

		return;
	}

	using namespace std::chrono_literals;

	std::this_thread::sleep_for(20ms);

	while (true) {
		std::this_thread::sleep_for(1ms);

		int st1 = i2c_smbus_read_byte_data(f_dev, AK09911C_ST1);
		if (st1 < 0) {
			log("Failed to read ST1", LogLevel::Warning, log_name);
			std::this_thread::sleep_for(5ms);
			continue;
		}

		if (!(st1 & (1 << AK09911C_DRDY_BIT))) {
			std::this_thread::sleep_for(1ms);
			continue;
		}

		std::optional<Eigen::Vector3i> raw_flux = read_raw_flux();
		if (!raw_flux) {
			log("Failed to read magnetic field data", LogLevel::Warning, log_name);
			std::this_thread::sleep_for(5ms);
			continue;
		}

		int st2 = i2c_smbus_read_byte_data(f_dev, AK09911C_ST2);
		if (st2 < 0) {
			log("Failed to read ST2", LogLevel::Warning, log_name);
			std::this_thread::sleep_for(5ms);
			continue;
		}

		if (st2 & (1 << AK09911C_HOFL_BIT)) {
			log("Magnetic overflow", LogLevel::Warning, log_name);
			std::this_thread::sleep_for(5ms);
			continue;
		}

		Vec3 new_flux = calc_flux(raw_flux->cast<double>());
		double new_yaw = calc_yaw(new_flux);
		
		{
			std::lock_guard lock(data_mutex);
			flux = new_flux;
			yaw = new_yaw;
			available = true;
		}
	}
}

Eigen::Vector3d AK09911C::get_flux() const {
	if (!available) {
		log("Magnetometer data is not ready yet", LogLevel::Warning, log_name);
	}

	std::lock_guard<std::mutex> lock(data_mutex);
	return flux;
}

double AK09911C::get_yaw() const {
	if (!available) {
		log("Magnetometer data is not ready yet", LogLevel::Warning, log_name);
	}
	if (!untilted) {
		log("Tilt compensation is not applied yet", LogLevel::Warning, log_name);
	}

	std::lock_guard<std::mutex> lock(data_mutex);
	return yaw;
}

void AK09911C::set_tilt(const Vec2& new_tilt) {
	std::lock_guard<std::mutex> lock(data_mutex);
	// cout << new_tilt << endl;
	tilt = new_tilt;
	untilted = true;
}

void AK09911C::calibrate_flux(bool load_from_file, bool save_to_file) {
	calibrated = false;
	std::this_thread::sleep_for(std::chrono::milliseconds(1000));

	std::vector<Vec3> points;

	if (load_from_file) {
		std::ifstream file("AK09911C_points.txt");

		double x, y, z;

		while (file >> x >> y >> z) {
			points.emplace_back(x, y, z);
		}

		log(fmt::format("Loaded {} points from file", points.size()), LogLevel::Info, log_name);

	} else {
		while (points.size() <= 1000) {
			std::this_thread::sleep_for(std::chrono::milliseconds(50));

			Vec3 point = get_flux();

			log(fmt::format("Saved point {}/1000: {:.6f}, {:.6f}, {:.6f}, norm={:.6f}", points.size(), point.x(), point.y(),
							point.z(), point.norm()), LogLevel::Debug, log_name);

			points.push_back(point);
		}
	}
	
	if (save_to_file) {
		std::ofstream file("AK09911C_points.txt");

		for (const auto &p : points) {
			file << p.x() << ' ' << p.y() << ' ' << p.z() << '\n';
		}

		log(fmt::format("Saved {} points to file", points.size()), LogLevel::Info, log_name);
	}


	EllipsoidFitter fitter{};
	fitter.fit(points);

	Mat3 A = fitter.get_A();
	Vec3 b = fitter.get_b();

	cout << A;
	cout << b;

	cout << "Save config? [y/n]" << endl;
	char answer;
	cin >> answer;
	if (answer == 'y' || answer == 'Y') {
		A_flux = A;
		b_flux = b;
		calibrated = true;
		write_calib();
	} else if (answer == 'n' || answer == 'N') {
		log("Discarding new calibration data", LogLevel::Debug, log_name);
	}
}

} // namespace telemetry
