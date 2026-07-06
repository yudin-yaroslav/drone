#include "state.hpp"

namespace communication {

void CsvTelemetryLogger::write_header() {
	out << "time_ms,"
		<< "orientation_w,orientation_x,orientation_y,orientation_z,"
		<< "position_x,position_y,position_z,"
		<< "location_gps_x,location_gps_y,"
		<< "location_optical_x,location_optical_y,"
		<< "altitude_barometer,"
		<< "angular_velocity_gyro_x,angular_velocity_gyro_y,angular_velocity_gyro_z,"
		<< "acceleration_accel_x,acceleration_accel_y,acceleration_accel_z,"
		<< "flux_x,flux_y,flux_z,"
		<< "temperature,pressure,"
		<< "motor_0,motor_1,motor_2,motor_3,"
		<< "base_throttle,"
		<< "target_tilt_x,target_tilt_y,"
		<< "PID_coeffs_0,PID_coeffs_1,PID_coeffs_2,"
		<< "PID_gains_0,PID_gains_1,PID_gains_2,PID_gains_3,PID_gains_4,PID_gains_5\n";
}

void CsvTelemetryLogger::write_sample(const Sample &s) {
	const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(s.t - t0).count();
	const State &st = s.state;

	out << ms << ',' << st.orientation.w() << ',' << st.orientation.x() << ',' << st.orientation.y() << ',' << st.orientation.z()
		<< ',' << st.position.x() << ',' << st.position.y() << ',' << st.position.z() << ',' << st.location_gps.x() << ','
		<< st.location_gps.y() << ',' << st.location_optical.x() << ',' << st.location_optical.y() << ',' << st.altitude_barometer
		<< ',' << st.angular_velocity_gyro.x() << ',' << st.angular_velocity_gyro.y() << ',' << st.angular_velocity_gyro.z()
		<< ',' << st.acceleration_accel.x() << ',' << st.acceleration_accel.y() << ',' << st.acceleration_accel.z() << ','
		<< st.flux.x() << ',' << st.flux.y() << ',' << st.flux.z() << ',' << st.temperature << ',' << st.pressure << ','
		<< st.motor_throttles[0] << ',' << st.motor_throttles[1] << ',' << st.motor_throttles[2] << ',' << st.motor_throttles[3]
		<< ',' << st.base_throttle << ',' << st.target_tilt.x() << ',' << st.target_tilt.y() << ',' << st.PID_coeffs[0] << ','
		<< st.PID_coeffs[1] << ',' << st.PID_coeffs[2] << ',' << st.PID_gains[0] << ',' << st.PID_gains[1] << ','
		<< st.PID_gains[2] << ',' << st.PID_gains[3] << ',' << st.PID_gains[4] << ',' << st.PID_gains[5] << '\n';
}

void CsvTelemetryLogger::loop(std::stop_token st) {
	while (!st.stop_requested()) {
		std::deque<Sample> samples;

		{
			std::lock_guard lock(mutex);
			samples.swap(queue);
		}

		for (const auto &s : samples)
			write_sample(s);

		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}

	while (true) {
		Sample s;

		{
			std::lock_guard lock(mutex);
			if (queue.empty())
				break;

			s = std::move(queue.front());
			queue.pop_front();
		}

		write_sample(s);
	}

	out.flush();
}

void CsvTelemetryLogger::log(const State &state) {
	std::lock_guard lock(mutex);
	queue.push_back({
		.t = clock::now(),
		.state = state,
	});
}

} // namespace communication
