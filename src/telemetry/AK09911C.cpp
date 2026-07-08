// AK09911C
//
// See the datasheet:
// https://www.allelcoelec.com/datasheets.b7/AK09911C.pdf?srsltid=AfmBOopB7wUiz_fYuzZHQEyx_0QNx4thF6Imxj84beRCzpXRru6FTRlx

#include "AK09911C.hpp"

namespace telemetry {

AK09911C::AK09911C(bool enabled, ExceptionChannel &exception_channel)
	: exception_channel(exception_channel), mock_data(!enabled) {
	if (mock_data) {
		worker = std::jthread(&AK09911C::loop, this);
		return;
	}

	f_dev = open("/dev/i2c-1", O_RDWR);
	if (f_dev < 0) {
		throw std::runtime_error(format_log("Cannot open I2C bus", LogLevel::Error, log_name));
	}

	if (ioctl(f_dev, I2C_SLAVE, addr) < 0) {
		throw std::runtime_error(format_log("Address not found on I2C bus", LogLevel::Error, log_name));
	}

	int wia1_read = i2c_smbus_read_byte_data(f_dev, wia1);
	int wia2_read = i2c_smbus_read_byte_data(f_dev, wia2);

	if (wia1_read < 0 || wia2_read < 0) {
		throw std::runtime_error(format_log("Failed to communicate with AK09911C", LogLevel::Error, log_name));
	}

	if (static_cast<std::uint8_t>(wia1_read) != wia1_value || static_cast<std::uint8_t>(wia2_read) != wia2_value) {
		throw std::runtime_error(format_log("Unexpected WHO_AM_I value", LogLevel::Error, log_name));
	}

	i2c_smbus_write_byte_data(f_dev, cntl2, mode_cont_100hz);

	read_calib();
	if (!A_flux.isZero(0)) {
		calibrated = true;
	}

	worker = std::jthread(&AK09911C::loop, this);
}

AK09911C::~AK09911C() {
	if (f_dev >= 0) {
		close(f_dev);
	}
}

void AK09911C::loop(std::stop_token st) {
	using clock = std::chrono::steady_clock;

	std::uint64_t sample_count = 0;
	auto window_start = clock::now();

	try {
		using namespace std::chrono_literals;

		if (mock_data) {
			std::mt19937 rng(std::random_device{}());
			std::normal_distribution<double> flux_noise(0.0, 0.5);

			const Vec3 earth_field(0.0, 20.0, -45.0);

			while (!st.stop_requested()) {
				{
					std::lock_guard lock(data_mutex);
					flux = earth_field + Vec3(flux_noise(rng), flux_noise(rng), flux_noise(rng));
					data_ready = true;
				}
				cv.notify_one();

				std::this_thread::sleep_for(10ms);
			}

			return;
		} else {
			while (!st.stop_requested()) {
				std::this_thread::sleep_for(1ms);

				const int st1_read = i2c_smbus_read_byte_data(f_dev, st1);
				if (st1_read < 0) {
					cout << format_log("Failed to read ST1", LogLevel::Warning, log_name) << endl;
					std::this_thread::sleep_for(5ms);
					continue;
				}

				if (!(st1_read & (1 << drdy_bit))) {
					std::this_thread::sleep_for(1ms);
					continue;
				}

				std::optional<Eigen::Vector3i> raw_flux = read_raw_flux();
				if (!raw_flux) {
					cout << format_log("Failed to read magnetic field data", LogLevel::Warning, log_name) << endl;
					std::this_thread::sleep_for(5ms);
					continue;
				}

				const int st2_read = i2c_smbus_read_byte_data(f_dev, st2);
				if (st2_read < 0) {
					cout << format_log("Failed to read ST2", LogLevel::Warning, log_name) << endl;
					std::this_thread::sleep_for(5ms);
					continue;
				}

				if (st2_read & (1 << hofs_bit)) {
					cout << format_log("Magnetic overflow", LogLevel::Warning, log_name) << endl;
					std::this_thread::sleep_for(5ms);
					continue;
				}

				{
					std::lock_guard lock(data_mutex);
					flux = calc_flux(raw_flux->cast<double>());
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

void AK09911C::read_calib() {
	std::string file_path = std::string(PROJECT_SOURCE_DIR) + "/config/" + std::string(log_name) + ".txt";
	std::ifstream file(file_path);

	if (!file.is_open()) {
		throw std::runtime_error(format_log("Failed to open calibration file", LogLevel::Error, log_name));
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
		throw std::runtime_error(format_log("Invalid calibration file format", LogLevel::Error, log_name));
	}
}

void AK09911C::write_calib() {
	std::string file_path = std::string(PROJECT_SOURCE_DIR) + "/config/" + std::string(log_name) + ".txt";
	std::ofstream file(file_path);

	if (!file.is_open()) {
		throw std::runtime_error(format_log("Failed to open calibration file for writing", LogLevel::Error, log_name));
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
		throw std::runtime_error(format_log("Failed to write calibration file", LogLevel::Error, log_name));
	}
}

std::optional<Eigen::Vector3i> AK09911C::read_raw_flux() {
	using namespace std::chrono_literals;

	std::uint8_t raw_buf[6]{};
	int res = i2c_smbus_read_i2c_block_data(f_dev, hxl, 6, raw_buf);

	if (res < 0) {
		cout << format_log("Failed to read magnetometer data", LogLevel::Warning, log_name) << endl;
		std::this_thread::sleep_for(5ms);
		return std::nullopt;
	}

	if (res != 6) {
		cout << format_log("Short magnetometer read. Expected 6 bytes, got " + std::to_string(res), LogLevel::Warning, log_name)
			 << endl;
		std::this_thread::sleep_for(5ms);
		return std::nullopt;
	}

	std::int16_t x = static_cast<std::int16_t>((static_cast<std::uint16_t>(raw_buf[1]) << 8) | raw_buf[0]);
	std::int16_t y = static_cast<std::int16_t>((static_cast<std::uint16_t>(raw_buf[3]) << 8) | raw_buf[2]);
	std::int16_t z = static_cast<std::int16_t>((static_cast<std::uint16_t>(raw_buf[5]) << 8) | raw_buf[4]);

	return Eigen::Vector3i(x, y, z);
}

Vec3 AK09911C::calc_flux(Vec3 raw_flux) const {
	if (calibrated) {
		return A_flux * (raw_flux - b_flux);
	}
	return raw_flux;
}

Eigen::Vector3d AK09911C::get_flux() const {
	if (!available) {
		cout << format_log("Magnetometer data is not ready yet", LogLevel::Warning, log_name) << endl;
	}

	std::lock_guard<std::mutex> lock(data_mutex);
	return flux;
}

void AK09911C::calibrate_flux(bool load_from_file, bool save_to_file) {
	calibrated = false;
	std::this_thread::sleep_for(std::chrono::milliseconds(1000));

	std::vector<Vec3> points;

	if (load_from_file) {
		std::string file_path = std::string(PROJECT_SOURCE_DIR) + "/config/" + std::string(log_name) + "_points.txt";
		std::ifstream file(file_path);

		if (!file.is_open()) {
			throw std::runtime_error(format_log("Failed to open points file", LogLevel::Error, log_name));
		}

		double x, y, z;
		while (file >> x >> y >> z) {
			points.emplace_back(x, y, z);
		}

		if (points.empty()) {
			throw std::runtime_error(format_log("No calibration points loaded", LogLevel::Error, log_name));
		}

		cout << format_log("Loaded " + std::to_string(points.size()) + " points from file", LogLevel::Info, log_name) << endl;
	} else {
		while (points.size() < 100) {
			std::this_thread::sleep_for(std::chrono::milliseconds(50));

			Vec3 point = get_flux();

			cout << format_log("Saved point " + std::to_string(points.size() + 1) + "/100: " + std::to_string(point.x()) + ", " +
								   std::to_string(point.y()) + ", " + std::to_string(point.z()) +
								   ", norm=" + std::to_string(point.norm()),
							   LogLevel::Debug, log_name)
				 << endl;

			points.push_back(point);
		}
	}

	if (save_to_file) {
		std::string file_path = std::string(PROJECT_SOURCE_DIR) + "/config/" + std::string(log_name) + "_points.txt";
		std::ofstream file(file_path);

		if (!file.is_open()) {
			throw std::runtime_error(format_log("Failed to open points file for writing", LogLevel::Error, log_name));
		}

		for (const auto &p : points) {
			file << p.x() << ' ' << p.y() << ' ' << p.z() << '\n';
		}

		if (!file) {
			throw std::runtime_error(format_log("Failed to write points file", LogLevel::Error, log_name));
		}

		cout << format_log("Saved " + std::to_string(points.size()) + " points to file", LogLevel::Info, log_name) << endl;
	}

	EllipsoidFitter fitter{};
	fitter.fit(points);

	Mat3 A = fitter.get_A();
	Vec3 b = fitter.get_b();

	cout << A << endl;
	cout << b << endl;

	cout << "Save config? [y/n]" << endl;
	char answer;
	std::cin >> answer;

	if (answer == 'y' || answer == 'Y') {
		A_flux = A;
		b_flux = b;
		calibrated = true;
		write_calib();
	} else if (answer == 'n' || answer == 'N') {
		cout << "Discarding new calibration data" << endl;
	}
}

void AK09911C::wait_for_data() {
	std::unique_lock<std::mutex> lock(data_mutex);
	cv.wait(lock, [&] { return data_ready; });
	data_ready = false;
}

} // namespace telemetry
