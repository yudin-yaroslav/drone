// BMP180
//
// See the datasheet:
// https://cdn-shop.adafruit.com/datasheets/BST-BMP180-DS000-09.pdf

#include "BMP180.hpp"

namespace telemetry {

BMP180::BMP180(bool enabled, ExceptionChannel &exception_channel) : mock_data(!enabled), exception_channel(exception_channel) {
	if (mock_data) {
		worker = std::jthread(&BMP180::loop, this);
		return;
	}

	f_dev = open("/dev/i2c-1", O_RDWR);
	if (f_dev < 0) {
		throw std::runtime_error(format_log("Cannot open I2C bus", LogLevel::Error, log_name));
	}

	if (ioctl(f_dev, I2C_SLAVE, addr) < 0) {
		throw std::runtime_error(format_log("Address not found on I2C bus", LogLevel::Error, log_name));
	}

	uint8_t chip_id = i2c_smbus_read_byte_data(f_dev, chip_id_addr);
	if (chip_id != chip_id_correct) {
		throw std::runtime_error(format_log("Failed to communicate with BMP180", LogLevel::Error, log_name));
	}

	read_calib();
	worker = std::jthread(&BMP180::loop, this);
}

BMP180::~BMP180() {
	if (f_dev >= 0) {
		close(f_dev);
	}
}

void BMP180::loop(std::stop_token st) {
	try {
		if (mock_data) {
			available = true;

			std::mt19937 rng(std::random_device{}());

			std::normal_distribution<double> temperature_noise(200.0, 1.0);
			std::normal_distribution<double> pressure_noise(101325.0, 10.0);

			while (!st.stop_requested()) {
				{
					std::lock_guard lock(data_mutex);

					temperature = std::lround(temperature_noise(rng));
					pressure = std::lround(pressure_noise(rng));
				}

				std::this_thread::sleep_for(std::chrono::milliseconds(10));
			}

		} else {
			while (!st.stop_requested()) {
				std::optional<uint32_t> UT = read_raw_temperature();
				std::optional<uint32_t> UP = read_raw_pressure();

				if (!UT || !UP) {
					std::this_thread::sleep_for(std::chrono::milliseconds(100));
					continue;
				}

				long new_temperature = calc_temperature(*UT);
				long new_pressure = calc_pressure(*UT, *UP);

				{
					std::lock_guard<std::mutex> lock(data_mutex);
					temperature = new_temperature;
					pressure = new_pressure;
					available = true;
				}
			}
		}
	} catch (...) {
		exception_channel.push(std::current_exception());
	}
}

void BMP180::read_calib() {
	uint8_t calib_data[calib_length];
	i2c_smbus_read_i2c_block_data(f_dev, calib_addr, calib_length, calib_data);

	calib.AC1 = (int16_t)((calib_data[0] << 8) | calib_data[1]);
	calib.AC2 = (int16_t)((calib_data[2] << 8) | calib_data[3]);
	calib.AC3 = (int16_t)((calib_data[4] << 8) | calib_data[5]);
	calib.AC4 = (uint16_t)((calib_data[6] << 8) | calib_data[7]);
	calib.AC5 = (uint16_t)((calib_data[8] << 8) | calib_data[9]);
	calib.AC6 = (uint16_t)((calib_data[10] << 8) | calib_data[11]);
	calib.B1 = (int16_t)((calib_data[12] << 8) | calib_data[13]);
	calib.B2 = (int16_t)((calib_data[14] << 8) | calib_data[15]);
	calib.MB = (int16_t)((calib_data[16] << 8) | calib_data[17]);
	calib.MC = (int16_t)((calib_data[18] << 8) | calib_data[19]);
	calib.MD = (int16_t)((calib_data[20] << 8) | calib_data[21]);
}

std::optional<uint32_t> BMP180::read_raw_temperature() {
	i2c_smbus_write_byte_data(f_dev, control_addr, 0x2e);
	std::this_thread::sleep_for(std::chrono::milliseconds(5));

	int MSB = i2c_smbus_read_byte_data(f_dev, temperature_msb);
	int LSB = i2c_smbus_read_byte_data(f_dev, temperature_lsb);

	if (MSB < 0 || LSB < 0) {
		cout << format_log("Failed to read temperature data", LogLevel::Warning, log_name) << endl;
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
		return std::nullopt;
	}

	return (static_cast<uint32_t>(MSB) << 8) | static_cast<uint32_t>(LSB);
}

std::optional<uint32_t> BMP180::read_raw_pressure() {
	constexpr std::array<int, 4> delays{5, 8, 14, 26};

	i2c_smbus_write_byte_data(f_dev, control_addr, (0x34 + (static_cast<std::uint8_t>(osr) << 6)));
	std::this_thread::sleep_for(std::chrono::milliseconds(delays[static_cast<std::uint8_t>(osr)]));

	int MSB = i2c_smbus_read_byte_data(f_dev, pressure_msb);
	int LSB = i2c_smbus_read_byte_data(f_dev, pressure_lsb);
	int XLSB = i2c_smbus_read_byte_data(f_dev, pressure_xlsb);

	if (MSB < 0 || LSB < 0 || XLSB < 0) {
		cout << format_log("Failed to read pressure data", LogLevel::Warning, log_name) << endl;
		return std::nullopt;
	}

	return ((static_cast<uint32_t>(MSB) << 16) | (static_cast<uint32_t>(LSB) << 8) | static_cast<uint32_t>(XLSB)) >>
		   (8 - static_cast<std::uint8_t>(osr));
}

long BMP180::calc_temperature(uint32_t UT) {
	int32_t X1, X2;

	X1 = ((static_cast<int32_t>(UT) - calib.AC6) * calib.AC5) >> 15;
	X2 = (static_cast<int32_t>(calib.MC) << 11) / (X1 + calib.MD);
	int32_t B5 = X1 + X2;
	return (B5 + 8) >> 4;
}

long BMP180::calc_pressure(uint32_t UT, uint32_t UP) {
	int32_t X1, X2, X3;

	X1 = ((static_cast<int32_t>(UT) - calib.AC6) * calib.AC5) >> 15;
	X2 = (static_cast<int32_t>(calib.MC) << 11) / (X1 + calib.MD);
	int32_t B5 = X1 + X2;

	int32_t B6 = B5 - 4000;
	X1 = (calib.B2 * (B6 * B6 >> 12)) >> 11;
	X2 = (calib.AC2 * B6) >> 11;
	X3 = X1 + X2;
	int32_t B3 = (((calib.AC1 * 4 + X3) << static_cast<std::uint8_t>(osr)) + 2) / 4;
	X1 = (calib.AC3 * B6) >> 13;
	X2 = (calib.B1 * (B6 * B6 >> 12)) >> 16;
	X3 = ((X1 + X2) + 2) >> 2;
	uint64_t B4 = calib.AC4 * (unsigned long)(X3 + 32768) >> 15;
	uint64_t B7 = ((unsigned long)UP - B3) * (50000 >> static_cast<std::uint8_t>(osr));

	long p;
	if (B7 < 0x80000000) {
		p = (B7 * 2) / B4;
	} else {
		p = (B7 / B4) * 2;
	}
	X1 = (p >> 8) * (p >> 8);
	X1 = (X1 * 3038) >> 16;
	X2 = (-7357 * p) >> 16;
	p = p + ((X1 + X2 + 3791) >> 4);

	return p;
}

double BMP180::get_temperature() const {
	std::lock_guard<std::mutex> lock(data_mutex);
	if (!available) {
		cout << format_log("Barometer data is not ready yet", LogLevel::Warning, log_name) << endl;
	}

	return static_cast<double>(temperature) / 10.0;
}

double BMP180::get_pressure() const {
	std::lock_guard<std::mutex> lock(data_mutex);
	if (!available) {
		cout << format_log("Barometer data is not ready yet", LogLevel::Warning, log_name) << endl;
	}

	return static_cast<double>(pressure) / 100.0;
}

double BMP180::get_altitude() {
	if (!available) {
		cout << format_log("Barometer data is not ready yet", LogLevel::Warning, log_name) << endl;
	}

	double current_pressure = get_pressure();

	if (current_pressure <= 0.0) {
		cout << format_log("Invalid pressure reading (0.0 or negative). Sensor uninitialized or faulty.", LogLevel::Error,
						   log_name)
			 << endl;
	}

	return 44300 * (1 - pow(current_pressure / SEA_LEVEL_PRESSURE, 0.19));
}

} // namespace telemetry
