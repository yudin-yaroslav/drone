// MPU6050
//
// See the datasheet:
// https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf

#include "MPU6050.hpp"

#include <fstream>
#include <iostream>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <thread>
#include <chrono>
#include <cmath>
#include <iomanip>

extern "C" {
	#include <linux/i2c-dev.h>
	#include <i2c/smbus.h>
}

namespace telemetry {

MPU6050::MPU6050(bool calibrate, bool run_update_thread) {
	log_name = "MPU6050";

	if (f_dev >= 0) {
		close(f_dev);
		f_dev = -1;
	}

	f_dev = open("/dev/i2c-1", O_RDWR);
	if (f_dev < 0) {
		handle_error("Failed to open /dev/i2c-1. Please check that I2C is enabled with raspi-config");
		return;
	}

	if (ioctl(f_dev, I2C_SLAVE, MPU6050_ADDR) < 0) {
		handle_error("Failed to select I2C slave address");
		close(f_dev);
		f_dev = -1;
		return;
	}

	int wia = i2c_smbus_read_byte_data(f_dev, MPU6050_WIA);
    if (wia < 0) {
        handle_error("Failed to read WIA");
        close(f_dev);
        f_dev = -1;
        return;
    }

	if (static_cast<uint8_t>(wia) != MPU6050_ADDR) {
		std::ostringstream oss;
        oss << "WHO_AM_I mismatch. WIA = 0x"
            << std::uppercase << std::hex << std::setw(2) << std::setfill('0')
            << static_cast<unsigned>(static_cast<uint8_t>(wia));

		handle_error(oss.str());
        close(f_dev);
        f_dev = -1;
        return;
	}

	set_config();

	if (calibrate) {
		std::cout << "Calibrating MPU6050..." << std::endl;
		calc_offsets();
		write_offsets();
	} else {
		read_offsets();
	}

	state = HealthState::OK;

	if (run_update_thread) {
		std::thread(&MPU6050::update, this).detach();
	}
}

void MPU6050::set_config() {
	i2c_smbus_write_byte_data(f_dev, MPU6050_PWR_MGMT_1, 0b00000000);

	i2c_smbus_write_byte_data(f_dev, MPU6050_CONFIG, 0b00000011);
	
	// Sample rate divider (to 200Hz)
	i2c_smbus_write_byte_data(f_dev, MPU6050_SMPLRT_DIV, 0b00000100);

	i2c_smbus_write_byte_data(f_dev, MPU6050_GYRO_CONFIG_ADDR, MPU6050_GYRO_CONFIG);

	i2c_smbus_write_byte_data(f_dev, MPU6050_ACCEL_CONFIG_ADDR, MPU6050_ACCEL_CONFIG);

	// Set offsets to zero
	i2c_smbus_write_byte_data(f_dev, 0x06, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x07, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x08, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x09, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x0A, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x0B, 0b00000000);
	i2c_smbus_write_byte_data(f_dev, 0x00, 0b10000001);
	i2c_smbus_write_byte_data(f_dev, 0x01, 0b00000001);
	i2c_smbus_write_byte_data(f_dev, 0x02, 0b10000001);

}

bool MPU6050::reset() {
	//TODO: separate methods for accel and gyro
	if (f_dev < 0) {
        handle_error("Sensor not opened");
        return false;
    }

	if (i2c_smbus_write_byte_data(f_dev, MPU6050_RESET, MPU6050_RESET_BIT) < 0) {
        handle_error("Failed to issue soft reset");
        return false;
    }

    std::this_thread::sleep_for(std::chrono::microseconds(100));

	set_config();

    state = HealthState::OK;
    return true;
}

void MPU6050::read_raw_accel() {
	using namespace std::chrono_literals;

	try {
		int res = i2c_smbus_read_i2c_block_data(f_dev, MPU6050_ACCEL_X_MSB, 6, raw_buf);
		if (res < 0) {
			handle_warning("Failed to read accelerometer data from ACCEL_XOUT_H");
			std::this_thread::sleep_for(5ms);
			return;
		}

		if (res != 6) {
			handle_warning("Accelerometer read returned wrong size: expected 6 bytes, got " + std::to_string(res));
			std::this_thread::sleep_for(5ms);
			return;
		}

		int16_t X = (raw_buf[0] << 8) | raw_buf[1];
		int16_t Y = (raw_buf[2] << 8) | raw_buf[3];
		int16_t Z = (raw_buf[4] << 8) | raw_buf[5];

		raw_x = (float)X;
		raw_y = (float)Y;
		raw_z = (float)Z;
	} catch (const std::exception& e) {
		handle_warning(std::string("read_raw_accel() exception: ") + e.what());
		std::this_thread::sleep_for(5ms);
	}
}

void MPU6050::read_raw_gyro() {
	using namespace std::chrono_literals;

	try {
		int res = i2c_smbus_read_i2c_block_data(f_dev, MPU6050_GYRO_X_MSB, 6, raw_buf);
		if (res < 0) {
			handle_warning("Failed to read gyroscope data from GYRO_XOUT_H");
			std::this_thread::sleep_for(5ms);
			return;
		}

		if (res != 6) {
			handle_warning("Gyroscope read returned wrong size: expected 6 bytes, got " + std::to_string(res));
			std::this_thread::sleep_for(5ms);
			return;
		}

		int16_t X = (raw_buf[0] << 8) | raw_buf[1];
		int16_t Y = (raw_buf[2] << 8) | raw_buf[3];
		int16_t Z = (raw_buf[4] << 8) | raw_buf[5];

		raw_roll  = (float)X;
		raw_pitch = (float)Y;
		raw_yaw   = (float)Z;
	} catch (const std::exception& e) {
		handle_warning(std::string("read_raw_gyro() exception: ") + e.what());
		std::this_thread::sleep_for(5ms);
	}
}

//TODO: scale calib for accel and gyro
void MPU6050::calc_accel() {
	x = (raw_x - ax_off) / MPU6050_ACCEL_SENS * GRAVITY_ACCEL;
	y = (raw_y - ay_off) / MPU6050_ACCEL_SENS * GRAVITY_ACCEL;
	z = (raw_z - az_off) / MPU6050_ACCEL_SENS * GRAVITY_ACCEL;
}

void MPU6050::calc_gyro() {
	roll = (raw_roll - gx_off) / MPU6050_GYRO_SENS * M_PI / 180.0;
	pitch = (raw_pitch - gy_off) / MPU6050_GYRO_SENS * M_PI / 180.0;
	yaw = (raw_yaw - gz_off) / MPU6050_GYRO_SENS * M_PI / 180.0;
}

void MPU6050::calc_offsets() {
	using namespace std::chrono_literals;

	double sum_ax = 0, sum_ay = 0, sum_az = 0;
    double sum_gx = 0, sum_gy = 0, sum_gz = 0;

	const int samples = 10000;
	int valid_samples = 0;

	for (int i = 0; i < samples; i++) {
		try {
			read_raw_accel();
			read_raw_gyro();

			if (state != HealthState::OK) {
				handle_error("Skipping offset sample due to sensor read failure");
				std::this_thread::sleep_for(5ms);
				continue;
			}

			sum_ax += raw_x;
            sum_ay += raw_y;
            sum_az += raw_z;
            sum_gx += raw_roll;
            sum_gy += raw_pitch;
            sum_gz += raw_yaw;
            valid_samples++;
		} catch (const std::exception& e) {
			handle_error(std::string("calc_offsets() exception: ") + e.what());
			std::this_thread::sleep_for(5ms);
			continue;
		}
	}

	if (valid_samples > 0) {
        ax_off = sum_ax / valid_samples;
        ay_off = sum_ay / valid_samples;
        
        az_off = (sum_az / valid_samples) - MPU6050_ACCEL_SENS; 

        gx_off = sum_gx / valid_samples;
        gy_off = sum_gy / valid_samples;
        gz_off = sum_gz / valid_samples;
    }
}

void MPU6050::write_offsets() {
	try {
		std::ofstream file("MPU6050.ini");
		if (!file) {
			handle_error("Failed to open MPU6050.ini for writing");
			return;
		}

		file << ax_off << ' '
		     << ay_off << ' '
		     << az_off << ' '
		     << gx_off << ' '
		     << gy_off << ' '
		     << gz_off << '\n';

		if (!file.good()) {
			handle_error("Failed while writing offsets to MPU6050.ini");
		}
	} catch (const std::exception& e) {
		handle_error(std::string("write_offsets() exception: ") + e.what());
	}
}

void MPU6050::read_offsets() {
	try {
		std::ifstream file("MPU6050.ini");
		if (!file) {
			handle_error("MPU6050.ini not found, using default offsets");
			return;
		}

		file >> ax_off >> ay_off >> az_off >> gx_off >> gy_off >> gz_off;

		if (!file.good()) {
			handle_error("Invalid format in MPU6050.ini: expected 6 floating-point values");
			return;
		}
	} catch (const std::exception& e) {
		handle_error(std::string("read_offsets() exception: ") + e.what());
	}
}

void MPU6050::update() {
	while (1) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
		read_raw_accel();
		read_raw_gyro();

		calc_accel();
		calc_gyro();
	}
}

const Eigen::Vector3d MPU6050::get_accel() const {
	return Eigen::Vector3d(x, y, z);
}

const Eigen::Vector3d MPU6050::get_gyro() const {
	return Eigen::Vector3d(roll, pitch, yaw);
}

}
