// MPU6050
//
// See the datasheet:
// https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf

#include "MPU6050.hpp"

namespace telemetry {

MPU6050::MPU6050(bool enabled, ExceptionChannel &exception_channel) : mock_data(!enabled), exception_channel(exception_channel) {
	if (mock_data) {
		worker = std::jthread(&MPU6050::loop, this);
		return;
	}

	f_dev = open("/dev/i2c-1", O_RDWR);
	if (f_dev < 0) {
		throw std::runtime_error(format_log("Cannot open I2C bus", LogLevel::Error, log_name));
	}

	if (ioctl(f_dev, I2C_SLAVE, addr) < 0) {
		throw std::runtime_error(format_log("Address not found on I2C bus", LogLevel::Error, log_name));
	}

	const int who_am_i = i2c_smbus_read_byte_data(f_dev, wia_addr);
	if (who_am_i < 0) {
		throw std::runtime_error(format_log("Failed to communicate with MPU6050", LogLevel::Error, log_name));
	}

	if (static_cast<std::uint8_t>(who_am_i) != addr) {
		throw std::runtime_error(format_log("Address not found on I2C bus", LogLevel::Error, log_name));
	}

	i2c_smbus_write_byte_data(f_dev, pwr_mgmt_1, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, config, 0x01);
	i2c_smbus_write_byte_data(f_dev, smplrt_div, 0b00000001);
	i2c_smbus_write_byte_data(f_dev, gyro_config_addr, gyro_config);
	i2c_smbus_write_byte_data(f_dev, accel_config_addr, accel_config);

	i2c_smbus_write_byte_data(f_dev, 0x06, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x07, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x08, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x09, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x0A, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x0B, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x00, 0b10000001);
	i2c_smbus_write_byte_data(f_dev, 0x01, 0b00000001);
	i2c_smbus_write_byte_data(f_dev, 0x02, 0b10000001);

	i2c_smbus_write_byte_data(f_dev, 0x38, 0b00000001);

	read_calib();
	if (!A_accel.isZero(0)) {
		calibrated = true;
	}

	worker = std::jthread(&MPU6050::loop, this);
}

MPU6050::~MPU6050() {
	if (f_dev >= 0) {
		close(f_dev);
	}
}

void MPU6050::loop(std::stop_token st) {
	using clock = std::chrono::steady_clock;
	std::uint64_t sample_count = 0;
	auto window_start = clock::now();

	try {
		if (mock_data) {
			std::mt19937 rng(std::random_device{}());

			std::normal_distribution<double> accel_noise(0.0, 0.1);
			std::normal_distribution<double> gyro_noise(0.0, 0.004);

			while (!st.stop_requested()) {
				{
					std::lock_guard lock(data_mutex);
					accel = Vec3(accel_noise(rng), accel_noise(rng), GRAVITY_ACCEL + accel_noise(rng));
					gyro = Vec3(gyro_noise(rng), gyro_noise(rng), gyro_noise(rng));
					data_ready = true;
				}
				cv.notify_one();

				std::this_thread::sleep_for(std::chrono::milliseconds(2));
			}
		} else {
			auto int_request = gpiod::chip("/dev/gpiochip0")
								   .prepare_request()
								   .set_consumer("mpu6050_int")
								   .add_line_settings(int_pin, gpiod::line_settings()
																   .set_direction(gpiod::line::direction::INPUT)
																   .set_edge_detection(gpiod::line::edge::RISING))
								   .do_request();

			gpiod::edge_event_buffer buffer(1);

			while (!st.stop_requested()) {
				if (!int_request.wait_edge_events(std::chrono::milliseconds(20))) {
					continue;
				}

				int_request.read_edge_events(buffer);

				std::optional<Eigen::Vector3i> raw_accel = read_raw_accel();
				std::optional<Eigen::Vector3i> raw_gyro = read_raw_gyro();

				if (!raw_accel || !raw_gyro) {
					continue;
				}

				{
					std::lock_guard<std::mutex> lock(data_mutex);
					accel = calc_accel(raw_accel->cast<double>());
					gyro = calc_gyro(raw_gyro->cast<double>());
					data_ready = true;
				}
				cv.notify_one();

				++sample_count;
				auto now = clock::now();
				auto elapsed = std::chrono::duration<double>(now - window_start).count();
				if (elapsed >= 1.0) {
					frequency_hz.store(sample_count / elapsed, std::memory_order_relaxed);
					sample_count = 0;
					window_start = now;
				}
			}
		}
	} catch (...) {
		exception_channel.push(std::current_exception());
	}
}

void MPU6050::read_calib() {
	std::string file_path = std::string(PROJECT_SOURCE_DIR) + "/config/" + std::string(log_name) + ".txt";
	std::ifstream file(file_path);

	if (!file.is_open()) {
		throw std::runtime_error(format_log("Failed to open calibration file", LogLevel::Error, log_name));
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
		throw std::runtime_error(format_log("Invalid calibration file format", LogLevel::Error, log_name));
	}
}

void MPU6050::write_calib() {
	std::string file_path = std::string(PROJECT_SOURCE_DIR) + "/config/" + std::string(log_name) + ".txt";
	std::ofstream file(file_path);

	if (!file.is_open()) {
		throw std::runtime_error(format_log("Failed to open calibration file for writing", LogLevel::Error, log_name));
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
		throw std::runtime_error(format_log("Failed to write calibration file", LogLevel::Error, log_name));
	}
}

std::optional<Eigen::Vector3i> MPU6050::read_raw_accel() {
	using namespace std::chrono_literals;

	uint8_t raw_buf[6];
	int res = i2c_smbus_read_i2c_block_data(f_dev, accel_x_msb, 6, raw_buf);

	if (res < 0) {
		cout << format_log("Failed to read accelerometer data", LogLevel::Warning, log_name) << endl;
		std::this_thread::sleep_for(50ms);
		return std::nullopt;
	}

	if (res != 6) {
		cout << format_log("Short accelerometer read. Expected 6 bytes, got " + std::to_string(res), LogLevel::Warning, log_name)
			 << endl;
		std::this_thread::sleep_for(50ms);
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
	int res = i2c_smbus_read_i2c_block_data(f_dev, gyro_x_msb, 6, raw_buf);

	if (res < 0) {
		cout << format_log("Failed to read gyroscope data", LogLevel::Warning, log_name) << endl;
		std::this_thread::sleep_for(50ms);
		return std::nullopt;
	}

	if (res != 6) {
		cout << format_log("Short gyroscope read. Expected 6 bytes, got " + std::to_string(res), LogLevel::Warning, log_name)
			 << endl;
		std::this_thread::sleep_for(50ms);
		return std::nullopt;
	}

	int16_t x = (raw_buf[0] << 8) | raw_buf[1];
	int16_t y = (raw_buf[2] << 8) | raw_buf[3];
	int16_t z = (raw_buf[4] << 8) | raw_buf[5];

	return Eigen::Vector3i(x, y, z);
}

Vec3 MPU6050::calc_accel(Vec3 raw_accel) const {
	Vec3 scaled_raw = raw_accel / accel_sens * GRAVITY_ACCEL;

	if (calibrated) {
		return A_accel * (scaled_raw - b_accel);
	} else {
		return scaled_raw;
	}
}

Vec3 MPU6050::calc_gyro(Vec3 raw_gyro) const {
	if (calibrated) {
		return raw_gyro / gyro_sens * M_PI / 180.0 - c_gyro;
	} else {
		return raw_gyro / gyro_sens * M_PI / 180.0;
	}
}

Vec3 MPU6050::get_accel() const {
	if (!data_ready) {
		cout << format_log("Accelerometer data is not ready yet", LogLevel::Warning, log_name) << endl;
	}

	std::lock_guard<std::mutex> lock(data_mutex);
	return accel;
}

Vec3 MPU6050::get_gyro() const {
	if (!data_ready) {
		cout << format_log("Gyroscope data is not ready yet", LogLevel::Warning, log_name) << endl;
	}

	std::lock_guard<std::mutex> lock(data_mutex);
	return gyro;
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
		std::string file_path = std::string(PROJECT_SOURCE_DIR) + "/config/" + std::string(log_name) + "_points.txt";
		std::ifstream file(file_path);

		double x, y, z;

		while (file >> x >> y >> z) {
			points.emplace_back(x, y, z);
		}

		cout << format_log(fmt::format("Loaded {} points from file", points.size()), LogLevel::Info, log_name) << endl;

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
			cout << format_log(str, LogLevel::Info, log_name) << endl;

			if (save_requested.exchange(false)) {
				points.push_back(point);

				cout << format_log(fmt::format("Saved point {}/50: {:.6f}, {:.6f}, {:.6f}, norm={:.6f}", points.size(), point.x(),
											   point.y(), point.z(), point.norm()),
								   LogLevel::Info, log_name)
					 << endl;
			}
		}

		cout << format_log("Awaiting final point to calibrate Z axes", LogLevel::Info, log_name) << endl;

		done.store(true);
		input_thread.join();
	}

	Vec3 z_ref_raw = points.back();
	points.pop_back();

	cout << format_log(fmt::format("Using last point as Z-axis reference: {:.6f}, {:.6f}, {:.6f}", z_ref_raw.x(), z_ref_raw.y(),
								   z_ref_raw.z()),
					   LogLevel::Info, log_name)
		 << endl;

	if (save_to_file) {
		std::string file_path = std::string(PROJECT_SOURCE_DIR) + "/config/" + std::string(log_name) + "_points.txt";
		std::ofstream file(file_path);

		for (const auto &p : points) {
			file << p.x() << ' ' << p.y() << ' ' << p.z() << '\n';
		}
		file << z_ref_raw.x() << ' ' << z_ref_raw.y() << ' ' << z_ref_raw.z() << '\n';

		cout << format_log(fmt::format("Saved {} points to file", points.size()), LogLevel::Info, log_name) << endl;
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
		cout << "Discarding new calibration data" << endl;
	}
}

void MPU6050::calibrate_gyro() {
	calibrated = false;

	cout << format_log("Keep the IMU completely stationary during gyro calibration", LogLevel::Info, log_name) << endl;

	std::this_thread::sleep_for(std::chrono::seconds(2));

	Vec3 sum{0.0, 0.0, 0.0};

	for (size_t i = 0; i < 1000; ++i) {
		sum += get_gyro();
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}

	Vec3 bias = sum / static_cast<double>(1000);

	cout << format_log(fmt::format("Gyro bias: {:.6f}, {:.6f}, {:.6f}", bias.x(), bias.y(), bias.z()), LogLevel::Info, log_name)
		 << endl;

	cout << "Save config? [y/n]" << endl;

	char answer;
	cin >> answer;

	if (answer == 'y' || answer == 'Y') {
		c_gyro = bias;
		calibrated = true;
		write_calib();
	} else {
		cout << "Discarding new calibration data" << endl;
	}
}

void MPU6050::wait_for_data() {
	std::unique_lock<std::mutex> lock(data_mutex);
	cv.wait(lock, [&] { return data_ready; });
	data_ready = false;
}

} // namespace telemetry
