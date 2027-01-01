#pragma once

#include "pch.hpp"

using std::cin, std::cout, std::endl, std::cerr;

using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;
using Vec3 = Eigen::Vector3d;
using Vec2 = Eigen::Vector2d;

#define GRAVITY_ACCEL 9.80665
#define MAG_DECLINATION 0.10802
#define SEA_LEVEL_PRESSURE 1015

class ExceptionChannel {
	std::queue<std::exception_ptr> q;
	std::mutex mtx;

  public:
	void push(std::exception_ptr e) {
		std::lock_guard<std::mutex> lock(mtx);
		q.push(e);
	}

	std::optional<std::exception_ptr> pop() {
		std::lock_guard<std::mutex> lock(mtx);
		if (q.empty()) {
			return std::nullopt;
		}
		auto e = q.front();
		q.pop();
		return e;
	}
};

class NormalShutdown : public std::exception {
  public:
	const char *what() const noexcept override { return "Normal shutdown"; }
};

enum class LogLevel { Debug, Info, Warning, Error };

inline std::string format_log(std::string_view msg, LogLevel level = LogLevel::Debug, std::string_view logname = "") {
	std::ostringstream out;

	switch (level) {
	case LogLevel::Debug:
		out << "\x1B[90m";
		break;
	case LogLevel::Info:
		out << "\x1B[36m";
		break;
	case LogLevel::Warning:
		out << "\x1B[33m";
		break;
	case LogLevel::Error:
		out << "\x1B[31m";
		break;
	}

	if (!logname.empty()) {
		out << std::left << std::setw(16) << (std::string(logname) + ":");
	}

	out << msg << "\x1B[0m";

	return out.str();
}

inline Mat3 rotation_from_to(const Vec3 &from, const Vec3 &to) {
	Vec3 f = from.normalized();
	Vec3 t = to.normalized();

	double c = f.dot(t);

	if (c > 1.0 - 1e-12) {
		return Mat3::Identity();
	}

	if (c < -1.0 + 1e-12) {
		Vec3 axis = (std::abs(f.x()) < 0.9) ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
		axis = (axis - f * f.dot(axis)).normalized();
		return Eigen::AngleAxisd(M_PI, axis).toRotationMatrix();
	}

	Vec3 axis = f.cross(t);
	double s = axis.norm();
	axis /= s;

	double angle = std::atan2(s, c);
	return Eigen::AngleAxisd(angle, axis).toRotationMatrix();
}

inline std::optional<std::string> read_serial_line(int fd, std::stop_token st) {
	std::string line;
	char c;

	while (!st.stop_requested()) {
		ssize_t n = read(fd, &c, 1);

		if (n <= 0) {
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
			continue;
		}

		if (c == '\n') {
			return line;
		}

		if (c != '\r') {
			line += c;
		}
	}

	return std::nullopt;
}

inline double wrap_angle(double a) {
	while (a > M_PI)
		a -= 2.0 * M_PI;
	while (a < -M_PI)
		a += 2.0 * M_PI;
	return a;
}

template <std::size_t N> std::array<float, N> to_float_array(const std::array<double, N> &src) {
	std::array<float, N> dst{};
	std::transform(src.begin(), src.end(), dst.begin(), [](double x) { return static_cast<float>(x); });
	return dst;
}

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
