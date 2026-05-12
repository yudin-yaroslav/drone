// AK09911C
//
// See the datasheet:
// https://www.allelcoelec.com/datasheets.b7/AK09911C.pdf?srsltid=AfmBOopB7wUiz_fYuzZHQEyx_0QNx4thF6Imxj84beRCzpXRru6FTRlx

#include "AK09911C.hpp"

#include <fstream>
#include <iostream>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <thread>
#include <chrono>
#include <cmath>
#include <sstream>
#include <iomanip>

extern "C" {
	#include <linux/i2c-dev.h>
	#include <i2c/smbus.h>
}

namespace telemetry {

AK09911C::AK09911C(bool run_update_thread) {
	log_name = "AK09911C";

    if (f_dev >= 0) {
        close(f_dev);
        f_dev = -1;
    }

    f_dev = open("/dev/i2c-1", O_RDWR);
    if (f_dev < 0) {
        handle_error("Failed to open /dev/i2c-1");
        return;
    }

    if (ioctl(f_dev, I2C_SLAVE, AK09911C_ADDR) < 0) {
        handle_error("Failed to select I2C slave address");
        close(f_dev);
        f_dev = -1;
        return;
    }

    int wia1 = i2c_smbus_read_byte_data(f_dev, AK09911C_WIA1);
    if (wia1 < 0) {
        handle_error("Failed to read WIA1");
        close(f_dev);
        f_dev = -1;
        return;
    }

    int wia2 = i2c_smbus_read_byte_data(f_dev, AK09911C_WIA2);
    if (wia2 < 0) {
        handle_error("Failed to read WIA2");
        close(f_dev);
        f_dev = -1;
        return;
    }

    if (static_cast<uint8_t>(wia1) != AK09911C_WIA1_VALUE ||
        static_cast<uint8_t>(wia2) != AK09911C_WIA2_VALUE) {
        std::ostringstream oss;
        oss << "WHO_AM_I mismatch. WIA1 = 0x"
            << std::uppercase << std::hex << std::setw(2) << std::setfill('0')
            << static_cast<unsigned>(static_cast<uint8_t>(wia1))
            << ", WIA2 = 0x"
            << std::setw(2)
            << static_cast<unsigned>(static_cast<uint8_t>(wia2));

        handle_error(oss.str());
        close(f_dev);
        f_dev = -1;
        return;
    }

    if (i2c_smbus_write_byte_data(f_dev, AK09911C_CNTL2, AK09911C_MODE_CONT_100HZ) < 0) {
        handle_error("Failed to set continuous 100Hz mode");
        close(f_dev);
        f_dev = -1;
        return;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    state = HealthState::OK;

	if (run_update_thread) {
		std::thread(&AK09911C::update, this).detach();
	}
}

bool AK09911C::reset() {
    if (f_dev < 0) {
        handle_error("Sensor not opened");
        return false;
    }

    std::this_thread::sleep_for(std::chrono::microseconds(200));
	if (i2c_smbus_write_byte_data(f_dev, AK09911C_CNTL3, AK09911C_SRST_BIT) < 0) {
        handle_error("Failed to issue soft reset");
        return false;
    }

    std::this_thread::sleep_for(std::chrono::microseconds(200));

    if (i2c_smbus_write_byte_data(f_dev, AK09911C_CNTL2, AK09911C_MODE_POWER_DOWN) < 0) {
        handle_error("Failed to set power-down mode after reset");
        return false;
    }

    std::this_thread::sleep_for(std::chrono::microseconds(100));

    if (i2c_smbus_write_byte_data(f_dev, AK09911C_CNTL2, AK09911C_MODE_CONT_100HZ) < 0) {
        handle_error("Failed to restore continuous 100Hz mode");
        return false;
    }

    std::this_thread::sleep_for(std::chrono::microseconds(100));

    state = HealthState::OK;
    return true;
}

bool AK09911C::read_flux_density() {
	int res = i2c_smbus_read_i2c_block_data(f_dev, AK09911C_HXL, 6, raw_buf);
	if (res != 6) {
		handle_error("Failed to read magnetic data");
		return false;
	}

	int16_t x = static_cast<int16_t>((raw_buf[1] << 8) | raw_buf[0]);
	int16_t y = static_cast<int16_t>((raw_buf[3] << 8) | raw_buf[2]);
	int16_t z = static_cast<int16_t>((raw_buf[5] << 8) | raw_buf[4]);

	flux_density << static_cast<double>(x),
					static_cast<double>(y),
					static_cast<double>(z);

	// flux_density = calib_A * (flux_density - calib_B);

	if (!flux_initialized) flux_initialized = true;

	return true;
}

void AK09911C::update() {
	using namespace std::chrono_literals;

	std::this_thread::sleep_for(20ms);

	while (true) {
		try {
			int st1 = i2c_smbus_read_byte_data(f_dev, AK09911C_ST1);
			if (st1 < 0) {
				handle_warning("Failed to read ST1");
				std::this_thread::sleep_for(5ms);
				continue;
			}

			if (!(st1 & (1 << AK09911C_DRDY_BIT))) {
				std::this_thread::sleep_for(1ms);
				continue;
			}

			if (!read_flux_density()) {
				std::this_thread::sleep_for(5ms);
				continue;
			}

			int st2 = i2c_smbus_read_byte_data(f_dev, AK09911C_ST2);
			if (st2 < 0) {
				handle_warning("Failed to read ST2");
				std::this_thread::sleep_for(5ms);
				continue;
			}

			if (st2 & (1 << AK09911C_HOFL_BIT)) {
				handle_warning("Magnetic overflow");
				std::this_thread::sleep_for(5ms);
				continue;
			}

			state = HealthState::OK;
		} catch (const std::exception& e) {
			handle_warning(std::string("update() exception: ") + e.what());
			std::this_thread::sleep_for(10ms);
		}
	}
}

//TODO: calibration for the compass

void AK09911C::read_calib() {
	std::ifstream file("AK09911C.ini");
	if (!file) return;

	file >> calib_B[0] >> calib_B[1] >> calib_B[2];
	for (int i = 0; i < 3; ++i)
		for (int j = 0; j < 3; ++j)
			file >> calib_A(i, j);
}

const Eigen::Vector3d AK09911C::get_flux_density() const {
    return flux_initialized ? flux_density : Eigen::Vector3d::Zero();
}

}
