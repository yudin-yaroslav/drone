#include "utils.hpp"

namespace communication {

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
	X(Eigen::Vector2f, correction, Eigen::Vector2f::Zero())                                                                      \
	X(Arrf<3>, PID_coeffs, {0.0})                                                                                                \
	X(Arrf<6>, PID_gains, {0.0})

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

inline std::ostream &operator<<(std::ostream &os, const Eigen::Quaternionf &q) {
	return os << "[" << q.w() << ", " << q.x() << ", " << q.y() << ", " << q.z() << "]";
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

static const std::string log_name = "RF24 || UDP";

inline void append_value(std::string &out, const Eigen::Vector3f &v) {
	char buf[128];
	int n = std::snprintf(buf, sizeof(buf), "[%.6f, %.6f, %.6f]", v.x(), v.y(), v.z());
	if (n < 0 || n >= static_cast<int>(sizeof(buf))) {
		cout << format_log("Format error", LogLevel::Warning, log_name) << endl;
		return;
	}
	out.append(buf, n);
}

inline void append_value(std::string &out, const Eigen::Vector2f &v) {
	char buf[128];
	int n = std::snprintf(buf, sizeof(buf), "[%.6f, %.6f]", v.x(), v.y());
	if (n < 0 || n >= static_cast<int>(sizeof(buf))) {
		cout << format_log("Format error", LogLevel::Warning, log_name) << endl;
		return;
	}
	out.append(buf, n);
}

inline void append_value(std::string &out, const Eigen::Quaternionf &q) {
	char buf[128];
	int n = std::snprintf(buf, sizeof(buf), "[%.6f, %.6f, %.6f, %.6f]", q.w(), q.x(), q.y(), q.z());
	if (n < 0 || n >= static_cast<int>(sizeof(buf))) {
		cout << format_log("Format error", LogLevel::Warning, log_name) << endl;
		return;
	}
	out.append(buf, n);
}

template <class T, std::enable_if_t<std::is_arithmetic_v<T>, int> = 0> void append_value(std::string &out, T value) {
	out += std::to_string(value);
}

template <typename T, std::size_t N> inline void append_value(std::string &out, const std::array<T, N> &arr) {
	out += '[';

	for (std::size_t i = 0; i < N; ++i) {
		if (i)
			out += ", ";

		append_value(out, arr[i]);
	}

	out += ']';
}

inline std::string serialize_to_json(const State &state) {
	std::string out;
	out.reserve(512);

	out += "{";

	bool first = true;
#define X_JSON(type, name, init)                                                                                                 \
	if (!first)                                                                                                                  \
		out += ",";                                                                                                              \
	first = false;                                                                                                               \
	out += "\"" #name "\":";                                                                                                     \
	append_value(out, state.name);

	STATE_FIELDS(X_JSON)
#undef X_JSON

	out += "}";
	return out;
}

} // namespace communication
