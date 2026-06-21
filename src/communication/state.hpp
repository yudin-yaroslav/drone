#include "utils.hpp"

namespace communication {

#define STATE_FIELDS(X)                                                                                                          \
	X(double, time, 0.0)                                                                                                         \
	X(Eigen::Quaterniond, orientation, Eigen::Quaterniond::Identity())                                                           \
	X(Eigen::Vector3d, position, Eigen::Vector3d::Zero())                                                                        \
	X(Eigen::Vector2d, location_gps, Eigen::Vector2d::Zero())                                                                    \
	X(Eigen::Vector2d, location_optical, Eigen::Vector2d::Zero())                                                                \
	X(double, altitude_barometer, 0.0)                                                                                           \
	X(Eigen::Vector3d, angular_velocity_gyro, Eigen::Vector3d::Zero())                                                           \
	X(Eigen::Vector3d, acceleration_accel, Eigen::Vector3d::Zero())                                                              \
	X(Eigen::Vector3d, flux, Eigen::Vector3d::Zero())                                                                            \
	X(double, temperature, 0.0)                                                                                                  \
	X(double, pressure, 0.0)

struct State {
#define X(type, name, init) type name = init;
	STATE_FIELDS(X)
#undef X
};

inline std::ostream &operator<<(std::ostream &os, const Eigen::Vector2d &v) {
	return os << std::fixed << std::setprecision(8) << "[" << v.x() << ", " << v.y() << "]";
}

inline std::ostream &operator<<(std::ostream &os, const Eigen::Vector3d &v) {
	return os << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
}

inline void print_state(const State &state) {
#define X(type, name, init) std::cout << #name << ": " << state.name << '\n';
	STATE_FIELDS(X)
#undef X
}

static const std::string log_name = "RF24/UDP";

inline void append_value(std::string &out, const Eigen::Vector3d &v) {
	char buf[128];
	int n = std::snprintf(buf, sizeof(buf), "[%.6f, %.6f, %.6f]", v.x(), v.y(), v.z());
	if (n < 0 || n >= static_cast<int>(sizeof(buf))) {
		cout << format_log("Format error", LogLevel::Warning, log_name) << endl;
		return;
	}
	out.append(buf, n);
}

inline void append_value(std::string &out, const Eigen::Vector2d &v) {
	char buf[128];
	int n = std::snprintf(buf, sizeof(buf), "[%.6f, %.6f]", v.x(), v.y());
	if (n < 0 || n >= static_cast<int>(sizeof(buf))) {
		cout << format_log("Format error", LogLevel::Warning, log_name) << endl;
		return;
	}
	out.append(buf, n);
}

inline void append_value(std::string &out, const Eigen::Quaterniond &q) {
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
