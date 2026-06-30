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

class EllipsoidFitter {
  public:
	EllipsoidFitter() = default;

	void fit(const std::vector<Vec3> &points);
	static void test_ellipsoid_fitter();

	const Vec3 get_b() const { return b; }
	const Mat3 get_M() const { return M; }
	const Mat3 get_A() const {
		Eigen::LLT<Mat3> llt(M);
		return llt.matrixU();
	}

  private:
	Vec3 b = Vec3::Zero();
	Mat3 M = Mat3::Identity();

	static constexpr std::string log_name = "EllipsoidFitter";

	static constexpr double kEps = 1e-12;
	static constexpr int max_iters = 500;
	static constexpr double grad_tol = 1e-8;
	static constexpr double obj_tol = 1e-12;
	static constexpr int max_line_search_iters = 50;
	static constexpr double initial_step = 1e+1;
	static constexpr double armijo_c = 1e-6;
	static constexpr double step_shrink = 0.5;

	double objective(const std::vector<Vec3> &points) const;
	static double objective(const std::vector<Vec3> &points, const Vec3 &b, const Mat3 &M);
	static Mat3 symmetrize(const Mat3 &A) { return 0.5 * (A + A.transpose()); }
	static Mat3 SPD_sqrt(const Mat3 &M);
	static Mat3 SPD_invsqrt(const Mat3 &M);
	static Mat3 exp_SPD(const Mat3 &A);
	static Mat3 retract_spd(const Mat3 &M, const Mat3 &H);
	void compute_gradients(const std::vector<Vec3> &points, Vec3 &grad_b, Mat3 &grad_M) const;
};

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
