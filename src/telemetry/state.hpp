#pragma once

template <std::size_t N> using Arrf = std::array<float, N>;

#define STATE_FIELDS(X)                                                                                                          \
	X(Eigen::Quaternionf, orientation, Eigen::Quaternionf::Identity())                                                           \
	X(Eigen::Vector3f, position, Eigen::Vector3f::Zero())                                                                        \
	X(Eigen::Vector2f, location_gps, Eigen::Vector2f::Zero())                                                                    \
	X(Eigen::Vector2f, location_optical, Eigen::Vector2f::Zero())                                                                \
	X(float, altitude_barometer, 0.0)                                                                                            \
	X(Eigen::Vector3f, angular_velocity_gyro, Eigen::Vector3f::Zero())                                                           \
	X(Eigen::Vector3f, acceleration_accel, Eigen::Vector3f::Zero())                                                              \
	X(Eigen::Vector3f, flux, Eigen::Vector3f::Zero())                                                                            \
	X(float, temperature, 0.0)                                                                                                   \
	X(float, pressure, 0.0)                                                                                                      \
	X(Arrf<4>, motor_throttles, {0.0})                                                                                           \
	X(float, base_throttle, 0.0)                                                                                                 \
	X(Eigen::Vector2f, desired_tilt, Eigen::Vector2f::Zero())                                                                    \
	X(Eigen::Vector2f, desired_rate, Eigen::Vector2f::Zero())                                                                    \
	X(Arrf<3>, outer_PID_coeffs, {0.0})                                                                                          \
	X(Arrf<3>, inner_PID_coeffs, {0.0})

struct State {
#define X(type, name, init) type name = init;
	STATE_FIELDS(X)
#undef X
};

inline std::ostream &operator<<(std::ostream &os, const Eigen::Vector2f &v) {
	return os << std::fixed << std::setprecision(8) << "[" << v.x() << ", " << v.y() << "]";
}

inline std::ostream &operator<<(std::ostream &os, const Eigen::Vector3f &v) {
	return os << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
}

template <typename T, std::size_t N> std::ostream &operator<<(std::ostream &os, const std::array<T, N> &arr) {
	os << '[';

	for (std::size_t i = 0; i < N; ++i) {
		if (i)
			os << ", ";
		os << arr[i];
	}

	return os << ']';
}

inline void print_state(const State &state) {
#define X(type, name, init) std::cout << #name << ": " << state.name << '\n';
	STATE_FIELDS(X)
#undef X
}
