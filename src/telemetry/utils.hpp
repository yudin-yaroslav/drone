#pragma once

#include <Eigen/Dense>
#include <atomic>
#include <fcntl.h>
#include <fmt/format.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <termios.h>
#include <thread>
#include <unistd.h>

extern "C" {
#include <i2c/smbus.h>
#include <linux/i2c-dev.h>
}

using std::cin, std::cout, std::endl;

using Mat3 = Eigen::Matrix3d;
using Vec3 = Eigen::Vector3d;

#define GRAVITY_ACCEL 9.80665

enum class LogLevel { Debug, Info, Warning, Error };

inline void log(const std::string &msg, LogLevel level = LogLevel::Debug, const std::string &logname = "") {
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
		cout << std::left << std::setw(10) << (logname + ":");
	}
	cout << msg << "\033[0m" << endl;

	if (level == LogLevel::Error) {
		std::exit(EXIT_FAILURE);
	}
}

class EllipsoidFitter {
  public:
	EllipsoidFitter() = default;

	static void test_ellipsoid_fitter() {
		std::mt19937 rng(42);
		std::uniform_real_distribution<double> u(0.0, 1.0);

		const Vec3 b_true(0.3, -0.5, 0.8);

		Mat3 A_true;
		A_true << 1.10, 0.05, -0.02, 0.00, 0.95, 0.03, 0.00, 0.00, 1.20;

		const Mat3 M_true = A_true.inverse().transpose() * A_true.inverse();

		std::vector<Vec3> points;
		points.reserve(1000);

		for (int i = 0; i < 1000; i++) {
			double z = 2.0 * u(rng) - 1.0;
			double phi = 2.0 * M_PI * u(rng);

			double r = std::sqrt(1.0 - z * z);

			Vec3 s(r * std::cos(phi), r * std::sin(phi), z);

			Vec3 p = b_true + GRAVITY_ACCEL * A_true.inverse() * s;

			points.push_back(p);
		}

		EllipsoidFitter fitter;
		fitter.fit(points);

		Vec3 b_est = fitter.get_b();
		Mat3 A_est = fitter.get_A();

		std::cout << "True b:\n" << b_true.transpose() << "\n\n";
		std::cout << "Estimated b:\n" << b_est.transpose() << "\n\n";

		std::cout << "True A:\n" << A_true << "\n\n";
		std::cout << "Estimated A:\n" << A_est << "\n\n";

		std::cout << "Bias error = " << (b_est - b_true).norm() << "\n";

		std::cout << "A error = " << (A_est - A_true).norm() << "\n";
	}

	void fit(const std::vector<Vec3> &points) {
		if (points.size() < 9) {
			log("Need at least 9 points", LogLevel::Error, log_name);
		}

		b = std::accumulate(points.begin(), points.end(), Vec3(0.0, 0.0, 0.0),
							[](const Vec3 &a, const Vec3 &b) { return a + b; }) /
			points.size();

		double prev_f = objective(points);

		for (int iter = 0; iter < max_iters; ++iter) {
			Vec3 grad_b;
			Mat3 grad_M;
			compute_gradients(points, grad_b, grad_M);

			grad_M = symmetrize(grad_M);

			double grad_norm = std::sqrt(grad_b.squaredNorm() + grad_M.squaredNorm());
			if (grad_norm < grad_tol) {
				break;
			}

			double step = initial_step;
			bool accepted = false;

			for (int ls = 0; ls < max_line_search_iters; ++ls) {
				Vec3 b_trial = b - step * grad_b;
				Mat3 M_trial = retract_spd(M, -step * grad_M);
				M_trial = symmetrize(M_trial);

				if (M_trial.determinant() < 1e-5) {
					step *= step_shrink;
					continue;
				}

				double f_trial = objective(points, b_trial, M_trial);

				if (std::isfinite(f_trial) && f_trial <= prev_f - armijo_c * step * grad_norm * grad_norm) {
					b = b_trial;
					M = M_trial;
					prev_f = f_trial;
					accepted = true;
					break;
				}

				step *= step_shrink;
			}

			if (!accepted) {
				log("Line search failed to find a valid step at iteration " + std::to_string(iter), LogLevel::Warning, log_name);
				break;
			}

			if (prev_f < obj_tol) {
				break;
			}
		}

		M = symmetrize(M);
	}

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
	static constexpr double initial_step = 1e-3;
	static constexpr double armijo_c = 1e-6;
	static constexpr double step_shrink = 0.5;

	double objective(const std::vector<Vec3> &points) const { return objective(points, b, M); }

	static double objective(const std::vector<Vec3> &points, const Vec3 &b, const Mat3 &M) {
		double f = 0.0;
		for (const auto &p : points) {
			Vec3 d = p - b;
			double q = d.dot(M * d);
			double r = q - GRAVITY_ACCEL * GRAVITY_ACCEL;
			f += r * r;
		}
		return f;
	}

	static Mat3 symmetrize(const Mat3 &A) { return 0.5 * (A + A.transpose()); }

	static Mat3 SPD_sqrt(const Mat3 &M) {
		Eigen::SelfAdjointEigenSolver<Mat3> es(symmetrize(M));
		if (es.info() != Eigen::Success) {
			log("Eigen decomposition failed", LogLevel::Error, log_name);
		}

		Eigen::Vector3d d = es.eigenvalues().cwiseMax(kEps).array().sqrt();
		return es.eigenvectors() * d.asDiagonal() * es.eigenvectors().transpose();
	}

	static Mat3 SPD_invsqrt(const Mat3 &M) {
		Eigen::SelfAdjointEigenSolver<Mat3> es(symmetrize(M));
		if (es.info() != Eigen::Success) {
			log("Eigen decomposition failed", LogLevel::Error, log_name);
		}

		Eigen::Vector3d d = es.eigenvalues().cwiseMax(kEps).array().sqrt();
		Eigen::Vector3d invd = d.array().inverse();
		return es.eigenvectors() * invd.asDiagonal() * es.eigenvectors().transpose();
	}

	static Mat3 exp_SPD(const Mat3 &A) {
		Eigen::SelfAdjointEigenSolver<Mat3> es(symmetrize(A));
		if (es.info() != Eigen::Success) {
			log("Eigen decomposition failed", LogLevel::Error, log_name);
		}

		Eigen::Vector3d d = es.eigenvalues().array().exp();
		return es.eigenvectors() * d.asDiagonal() * es.eigenvectors().transpose();
	}

	static Mat3 retract_spd(const Mat3 &M, const Mat3 &H) {
		Mat3 Msqrt = SPD_sqrt(M);
		Mat3 Minvsqrt = SPD_invsqrt(M);

		return symmetrize(Msqrt * exp_SPD(symmetrize(Minvsqrt * H * Minvsqrt)) * Msqrt);
	}

	void compute_gradients(const std::vector<Vec3> &points, Vec3 &grad_b, Mat3 &grad_M) const {
		grad_b.setZero();
		grad_M.setZero();

		for (const auto &p : points) {
			Vec3 d = p - b;
			double q = d.dot(M * d);
			double r = q - GRAVITY_ACCEL * GRAVITY_ACCEL;

			grad_b += r * (M * d);
			grad_M += r * (d * d.transpose());
		}

		grad_b *= -4.0;
		grad_M *= 2.0;
		grad_M = symmetrize(grad_M);
	}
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
