#include "state.hpp"

namespace communication {

void CsvTelemetryLogger::write_header() {
	out << "time_ms,"
		<< "orientation_x,orientation_y,orientation_z,orientation_w,"
		<< "altitude_barometer,"
		<< "angular_velocity_gyro_x,angular_velocity_gyro_y,angular_velocity_gyro_z,"
		<< "acceleration_accel_x,acceleration_accel_y,acceleration_accel_z,"
		<< "flux_x,flux_y,flux_z,"
		<< "temperature,pressure,"
		<< "motor_0,motor_1,motor_2,motor_3,"
		<< "base_throttle,"
		<< "desired_tilt_x,desired_tilt_y,"
		<< "desired_rate_x,desired_rate_y,"
		<< "outer_P,outer_I,outer_D,"
		<< "inner_P,inner_I,inner_D\n";
}

void CsvTelemetryLogger::write_sample(const Sample &s) {
	const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(s.t - t0).count();
	const State &st = s.state;

	out << ms << ',' << st.orientation.x() << ',' << st.orientation.y() << ',' << st.orientation.z() << ',' << st.orientation.w()
		<< ',' << st.altitude_barometer << ',' << st.angular_velocity_gyro.x() << ',' << st.angular_velocity_gyro.y() << ','
		<< st.angular_velocity_gyro.z() << ',' << st.acceleration_accel.x() << ',' << st.acceleration_accel.y() << ','
		<< st.acceleration_accel.z() << ',' << st.flux.x() << ',' << st.flux.y() << ',' << st.flux.z() << ',' << st.temperature
		<< ',' << st.pressure << ',' << st.motor_throttles[0] << ',' << st.motor_throttles[1] << ',' << st.motor_throttles[2]
		<< ',' << st.motor_throttles[3] << ',' << st.base_throttle << ',' << st.desired_tilt.x() << ',' << st.desired_tilt.y()
		<< ',' << st.desired_rate.x() << ',' << st.desired_rate.y() << ',' << st.outer_PID_coeffs[0] << ','
		<< st.outer_PID_coeffs[1] << ',' << st.outer_PID_coeffs[2] << ',' << st.inner_PID_coeffs[0] << ','
		<< st.inner_PID_coeffs[1] << ',' << st.inner_PID_coeffs[2] << '\n';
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
