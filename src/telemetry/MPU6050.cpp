// MPU6050
//
// See the datasheet:
// https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf

#include "MPU6050.hpp"

#include <cmath>
#include <fcntl.h>
#include <fstream>
#include <random>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <termios.h>
#include <unistd.h>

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

void MPU6050::write_calib() {
	std::ofstream file(log_name + ".txt");

	if (!file.is_open()) {
		log("Failed to open calibration file for writing", LogLevel::Error, log_name);
		return;
	}

	file << std::setprecision(17);

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			file << A_accel(i, j) << ' ';
		}
		file << '\n';
	}
	file << '\n';

	for (int i = 0; i < 3; i++) {
		file << b_accel(i) << ' ';
	}
	file << '\n';

	file << '\n';
	for (int i = 0; i < 3; i++) {
		file << c_gyro(i) << ' ';
	}
	file << '\n';

	if (!file) {
		log("Failed to write calibration file", LogLevel::Error, log_name);
	}
}

void MPU6050::attach_magnetometer(AK09911C *new_magnetometer) {
	std::lock_guard lock(data_mutex);
	magnetometer = new_magnetometer;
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
	Vec3 scaled_raw = raw_accel / MPU6050_ACCEL_SENS * GRAVITY_ACCEL;

	if (calibrated) {
		return A_accel * (scaled_raw - b_accel);
	} else {
		return scaled_raw;
	}
}

Vec3 MPU6050::calc_gyro(Vec3 raw_gyro) const {
	if (calibrated) {
		return raw_gyro / MPU6050_GYRO_SENS * M_PI / 180.0 - c_gyro;
	} else {
		return raw_gyro / MPU6050_GYRO_SENS * M_PI / 180.0;
	}
}

Vec2 MPU6050::calc_tilt(Vec3 accel) const {
	double ax_mpu = accel.x();
    double ay_mpu = accel.y();
    double az_mpu = accel.z();

    double ax = -ay_mpu;
    double ay = ax_mpu;
    double az = az_mpu;

	double roll = std::atan2(ay, az);
	double pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));

	return {roll, pitch};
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
		gpiod::chip("/dev/gpiochip0")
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

			if (raw_accel) {
				accel = calc_accel(raw_accel->cast<double>());
				tilt = calc_tilt(accel);
			}

			if (raw_gyro)
				gyro = calc_gyro(raw_gyro->cast<double>());

			available = true;

			if (magnetometer != nullptr) {
				magnetometer->set_tilt(tilt);
			}
		} else {
			log("GPIO interrupt wait failed", LogLevel::Error, log_name);
		}
	}
}

Vec3 MPU6050::get_accel() const {
	std::lock_guard<std::mutex> lock(data_mutex);
	if (!available) {
		log("Accelerometer data is not ready yet", LogLevel::Warning, log_name);
	}

	return accel;
}

Vec3 MPU6050::get_gyro() const {
	std::lock_guard<std::mutex> lock(data_mutex);
	if (!available) {
		log("Gyroscope data is not ready yet", LogLevel::Warning, log_name);
	}

	return gyro;
}

Vec2 MPU6050::get_tilt() const {
	std::lock_guard<std::mutex> lock(data_mutex);
	if (!available) {
		log("Tilt data is not ready yet", LogLevel::Warning, log_name);
	}

	return tilt;
}

static bool getch(char &c) {
	int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
	if (flags == -1) {
		return false;
	}

	if (fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) == -1) {
		return false;
	}

	unsigned char ch;
	ssize_t n = ::read(STDIN_FILENO, &ch, 1);

	fcntl(STDIN_FILENO, F_SETFL, flags);

	if (n == 1) {
		c = static_cast<char>(ch);
		return true;
	}

	return false;
}

void MPU6050::calibrate_accel(bool load_from_file, bool save_to_file) {
	calibrated = false;
	std::this_thread::sleep_for(std::chrono::milliseconds(1000));

	std::vector<Vec3> points;

	if (load_from_file) {
		std::ifstream file("MPU6050_points.txt");

		double x, y, z;

		while (file >> x >> y >> z) {
			points.emplace_back(x, y, z);
		}

		log(fmt::format("Loaded {} points from file", points.size()), LogLevel::Info, log_name);

	} else {
		std::atomic<bool> save_requested{false};
		std::atomic<bool> done{false};

		std::thread input_thread([&]() {
			while (!done.load()) {
				char c;
				if (getch(c)) {
					if (c == '\n' || c == '\r') {
						save_requested.store(true);
					}
				} else {
					std::this_thread::sleep_for(std::chrono::milliseconds(10));
				}
			}
		});

		while (points.size() < 20) {
			std::this_thread::sleep_for(std::chrono::milliseconds(100));

			Vec3 point = get_accel();

			std::string str = fmt::format("{:.6f}, {:.6f}, {:.6f}", point.x(), point.y(), point.z());
			log(str, LogLevel::Info, log_name);

			if (save_requested.exchange(false)) {
				points.push_back(point);

				log(fmt::format("Saved point {}/50: {:.6f}, {:.6f}, {:.6f}, norm={:.6f}", points.size(), point.x(), point.y(),
								point.z(), point.norm()),
					LogLevel::Debug, log_name);
			}
		}

		log("Awaiting final point to calibrate Z axes", LogLevel::Info, log_name);

		done.store(true);
		input_thread.join();
	}

	Vec3 z_ref_raw = points.back();
	points.pop_back();

	log(fmt::format("Using last point as Z-axis reference: {:.6f}, {:.6f}, {:.6f}", z_ref_raw.x(), z_ref_raw.y(), z_ref_raw.z()),
		LogLevel::Info, log_name);

	if (save_to_file) {
		std::ofstream file("MPU6050_points.txt");

		for (const auto &p : points) {
			file << p.x() << ' ' << p.y() << ' ' << p.z() << '\n';
		}
		file << z_ref_raw.x() << ' ' << z_ref_raw.y() << ' ' << z_ref_raw.z() << '\n';

		log(fmt::format("Saved {} points to file", points.size()), LogLevel::Info, log_name);
	}

	EllipsoidFitter fitter{};
	fitter.fit(points);

	Mat3 A = fitter.get_A();
	Vec3 b = fitter.get_b();

	Vec3 z_ref_cal = A * (z_ref_raw - b);
	Mat3 R = Eigen::Quaterniond::FromTwoVectors(z_ref_cal, Vec3{0.0, 0.0, -1.0}).toRotationMatrix();
	double scalar = GRAVITY_ACCEL / z_ref_cal.norm();

	Mat3 A_scaled = scalar * R * A;
	Vec3 b_scaled = b;

	cout << A_scaled << endl;
	cout << b_scaled << endl;

	cout << "Save config? [y/n]" << endl;
	char answer;
	cin >> answer;
	if (answer == 'y' || answer == 'Y') {
		A_accel = A_scaled;
		b_accel = b_scaled;
		calibrated = true;
		write_calib();
	} else if (answer == 'n' || answer == 'N') {
		log("Discarding new calibration data", LogLevel::Debug, log_name);
	}
}

} // namespace telemetry
