#include "BMP180.hpp"
#include "MPU6050.hpp"
#include "AK09911C.hpp"
#include "udp.hpp"
#include "madgwick.hpp"

#include <thread>
#include <iostream>
#include <chrono>
#include <iomanip>

using namespace std;
using namespace telemetry;
using namespace filters;
using namespace udp;

int main() {
	// BMP180 barometer = BMP180();
	AK09911C compass = AK09911C();
	MPU6050 accel_gyro = MPU6050();
	Madgwick madgwick = Madgwick(&accel_gyro, &compass, 0.1);
	UDP udp = UDP(5005);

	Eigen::Quaterniond orient;
	Eigen::Vector3d gyro, accel, flux;
	double heading;


	int counter = 0;
	while (1) {
		madgwick.update();
		if (counter % 10000 == 0) {
			orient = madgwick.get_orient();
			gyro = accel_gyro.get_gyro();
			accel = accel_gyro.get_accel();
			heading = madgwick.get_heading();
			flux = compass.get_flux_density();	

			udp.send_telemetry(
				telemetry_field("gyro", gyro),
				telemetry_field("accel", accel),
				telemetry_field("heading", heading),
				telemetry_field("orient", orient),
				telemetry_field("flux", flux)
			);
		}

		counter++;
	}
	
	return 0;
}
