#pragma once

#include <Eigen/Dense>
#include <fcntl.h>
#include <fmt/format.h>
#include <iomanip>
#include <iostream>
#include <termios.h>
#include <unistd.h>

extern "C" {
#include <i2c/smbus.h>
#include <linux/i2c-dev.h>
}

using std::cin, std::cout, std::endl;

using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;
using Vec3 = Eigen::Vector3d;
using Vec2 = Eigen::Vector2d;

#define GRAVITY_ACCEL 9.80665
#define MAG_DECLINATION 0.10802
#define SEA_LEVEL_PRESSURE 1015

enum class LogLevel { Debug, Info, Warning, Error };

inline void log(const std::string &msg, LogLevel level = LogLevel::Debug, const std::string_view &logname = "") {
	switch (level) {
	case LogLevel::Debug:
		cout << "\x1B[90m";
		break;
	case LogLevel::Info:
		cout << "\x1B[36m";
		break;
	case LogLevel::Warning:
		cout << "\x1B[33m";
		break;
	case LogLevel::Error:
		cout << "\x1B[31m";
		break;
	}

	if (!logname.empty()) {
		cout << std::left << std::setw(16) << (std::string(logname) + ":");
	}
	cout << msg << "\033[0m" << endl;

	if (level == LogLevel::Error) {
		std::exit(EXIT_FAILURE);
	}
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

static Mat3 rotation_from_to(const Vec3 &from, const Vec3 &to) {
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

static std::string read_serial_line(int fd) {
	std::string line;
	char c;

	while (true) {
		ssize_t n = read(fd, &c, 1);

		if (n <= 0) {
			continue;
		}

		if (c == '\n') {
			break;
		}

		if (c != '\r') {
			line += c;
		}
	}

	return line;
}

inline double wrap_angle(double a) {
	while (a > M_PI)
		a -= 2.0 * M_PI;
	while (a < -M_PI)
		a += 2.0 * M_PI;
	return a;
}
