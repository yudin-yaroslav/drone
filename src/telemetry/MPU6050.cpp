// MPU6050
//
// See the datasheet:
// https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf

#include "MPU6050.hpp"

#include <fcntl.h>
#include <fstream>
#include <random>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace telemetry {

MPU6050::MPU6050(bool mock_data) : mock_data(mock_data) {
	if (mock_data) {
		available = true;
		std::thread(&MPU6050::loop, this).detach();
		return;
	}

	f_dev = open("/dev/i2c-1", O_RDWR);
	if (f_dev < 0) {
		log("Cannot open I2C bus", LogLevel::Error, log_name);
	}

	if (ioctl(f_dev, I2C_SLAVE, MPU6050_ADDR) < 0) {
		log("Address not found on I2C bus", LogLevel::Error, log_name);
	}

	int wia = i2c_smbus_read_byte_data(f_dev, MPU6050_WIA);
	if (wia < 0) {
		log("Failed to communicate with MPU6050", LogLevel::Error, log_name);
	}

	if (static_cast<uint8_t>(wia) != MPU6050_ADDR) {
		log("Unexpected WHO_AM_I value", LogLevel::Error, log_name);
	}

	i2c_smbus_write_byte_data(f_dev, MPU6050_PWR_MGMT_1, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, MPU6050_CONFIG, 0b00000011);
	i2c_smbus_write_byte_data(f_dev, MPU6050_SMPLRT_DIV, 0b00000100);
	i2c_smbus_write_byte_data(f_dev, MPU6050_GYRO_CONFIG_ADDR, MPU6050_GYRO_CONFIG);
	i2c_smbus_write_byte_data(f_dev, MPU6050_ACCEL_CONFIG_ADDR, MPU6050_ACCEL_CONFIG);

	i2c_smbus_write_byte_data(f_dev, 0x06, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x07, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x08, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x09, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x0A, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x0B, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x00, 0b10000001);
	i2c_smbus_write_byte_data(f_dev, 0x01, 0b00000001);
	i2c_smbus_write_byte_data(f_dev, 0x02, 0b10000001);

	i2c_smbus_write_byte_data(f_dev, 0x038, 0b00000001);

	read_calib();
	if (!A_accel.isZero(0)) {
		calibrated = true;
	}

	std::thread(&MPU6050::loop, this).detach();
}

void MPU6050::read_calib() {
	std::ifstream file(log_name + ".txt");

	if (!file.is_open()) {
		log("Failed to open calibration file", LogLevel::Error, log_name);
	}

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			file >> A_accel(i, j);
		}
	}

	for (int i = 0; i < 3; i++) {
		file >> b_accel(i);
	}

	for (int i = 0; i < 3; i++) {
		file >> c_gyro(i);
	}

	if (!file) {
		log("Invalid calibration file format", LogLevel::Error, log_name);
	}
}

std::optional<Eigen::Vector3i> MPU6050::read_raw_accel() {
	using namespace std::chrono_literals;

	uint8_t raw_buf[6];
	int res = i2c_smbus_read_i2c_block_data(f_dev, MPU6050_ACCEL_X_MSB, 6, raw_buf);

	if (res < 0) {
		log("Failed to read accelerometer data", LogLevel::Warning, log_name);
		std::this_thread::sleep_for(5ms);
		return std::nullopt;
	}

	if (res != 6) {
		log("Short accelerometer read. Expected 6 bytes, got " + std::to_string(res), LogLevel::Warning, log_name);
		std::this_thread::sleep_for(5ms);
		return std::nullopt;
	}

	int16_t x = (raw_buf[0] << 8) | raw_buf[1];
	int16_t y = (raw_buf[2] << 8) | raw_buf[3];
	int16_t z = (raw_buf[4] << 8) | raw_buf[5];

	return Eigen::Vector3i(x, y, z);
}

std::optional<Eigen::Vector3i> MPU6050::read_raw_gyro() {
	using namespace std::chrono_literals;

	uint8_t raw_buf[6];
	int res = i2c_smbus_read_i2c_block_data(f_dev, MPU6050_GYRO_X_MSB, 6, raw_buf);

	if (res < 0) {
		log("Failed to read gyroscope data", LogLevel::Warning, log_name);
		std::this_thread::sleep_for(5ms);
		return std::nullopt;
	}

	if (res != 6) {
		log("Short gyroscope read. Expected 6 bytes, got " + std::to_string(res), LogLevel::Warning, log_name);
		std::this_thread::sleep_for(5ms);
		return std::nullopt;
	}

	int16_t x = (raw_buf[0] << 8) | raw_buf[1];
	int16_t y = (raw_buf[2] << 8) | raw_buf[3];
	int16_t z = (raw_buf[4] << 8) | raw_buf[5];

	return Eigen::Vector3i(x, y, z);
}

Vec3 MPU6050::calc_accel(Vec3 raw_accel) const {
	if (calibrated) {
		return A_accel * (raw_accel / MPU6050_ACCEL_SENS * GRAVITY_ACCEL) + b_accel;
	} else {
		return raw_accel / MPU6050_ACCEL_SENS * GRAVITY_ACCEL;
	}
}

Vec3 MPU6050::calc_gyro(Vec3 raw_gyro) const {
	if (calibrated) {
		return raw_gyro / MPU6050_GYRO_SENS * M_PI / 180.0 + c_gyro;
	} else {
		return raw_gyro / MPU6050_GYRO_SENS * M_PI / 180.0;
	}
}

void MPU6050::loop() {
	if (mock_data) {
		std::mt19937 rng(std::random_device{}());

		std::normal_distribution<double> accel_noise(0.0, 0.003);
		std::normal_distribution<double> gyro_noise(0.0, 0.001);

		while (true) {
			{
				std::lock_guard lock(data_mutex);

				accel = Vec3(accel_noise(rng), accel_noise(rng), GRAVITY_ACCEL + accel_noise(rng));

				gyro = Vec3(gyro_noise(rng), gyro_noise(rng), gyro_noise(rng));
			}

			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}

		return;
	}

	auto int_request =
		gpiod::chip("/dev/gpiochip4")
			.prepare_request()
			.set_consumer("mpu6050_int")
			.add_line_settings(
				int_pin,
				gpiod::line_settings().set_direction(gpiod::line::direction::INPUT).set_edge_detection(gpiod::line::edge::RISING))
			.do_request();

	gpiod::edge_event_buffer buffer(1);

	while (true) {
		if (int_request.wait_edge_events(std::chrono::milliseconds(20))) {
			int_request.read_edge_events(buffer);

			std::optional<Eigen::Vector3i> raw_accel = read_raw_accel();
			std::optional<Eigen::Vector3i> raw_gyro = read_raw_gyro();

			std::lock_guard<std::mutex> lock(data_mutex);

			if (raw_accel)
				accel = calc_accel(raw_accel->cast<double>());

			if (raw_gyro)
				gyro = calc_gyro(raw_gyro->cast<double>());

			available = true;
		} else {
			log("GPIO interrupt wait failed", LogLevel::Error, log_name);
		}
	}
}

Vec3 MPU6050::get_accel() const {
	if (!available) {
		log("Accelerometer data is not ready yet", LogLevel::Warning, log_name);
	}

	std::lock_guard<std::mutex> lock(data_mutex);
	return accel;
}

Vec3 MPU6050::get_gyro() const {
	if (!available) {
		log("Gyroscope data is not ready yet", LogLevel::Warning, log_name);
	}

	std::lock_guard<std::mutex> lock(data_mutex);
	return gyro;
}

void MPU6050::calibrate_accel() {
	std::this_thread::sleep_for(std::chrono::milliseconds(1000));

	std::vector<Vec3> points;

	while (points.size() < 100) {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));

		Vec3 point = get_accel();
		double error = abs(point.norm() - GRAVITY_ACCEL);

		std::string error_str;
		if (error < 1e-3) {
			error_str = std::format("\033[32m{}\033[0m", error);
		} else {
			error_str = std::format("{}", error);
		}

		std::string str = std::format("{}, {}, {}, {}", point.x(), point.y(), point.z(), error_str);
		log(str, LogLevel::Info, log_name);

		points.push_back(point);
	}

	EllipsoidFitter fitter{};
	fitter.fit(points);

	cout << fitter.get_A() << endl;
	cout << fitter.get_b() << endl;
}

} // namespace telemetry
