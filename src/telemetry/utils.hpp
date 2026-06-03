#pragma once

#include <Eigen/Dense>
#include <iomanip>
#include <iostream>
#include <unistd.h>

extern "C" {
#include <i2c/smbus.h>
#include <linux/i2c-dev.h>
}

using std::cin, std::cout, std::endl;

using Mat3 = Eigen::Matrix3d;
using Vec3 = Eigen::Vector3d;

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

	void fit(const std::vector<Vec3> &points) {
		if (points.size() < 4) {
			log("Need at least 4 points", LogLevel::Error, log_name);
		}

		double prev_f = objective(points);

		for (int iter = 0; iter < max_iters; ++iter) {
			Vec3 grad_b;
			Mat3 grad_M;
			compute_gradients(points, grad_b, grad_M);

			double grad_norm = std::sqrt(grad_b.squaredNorm() + grad_M.squaredNorm());
			if (grad_norm < grad_tol) {
				break;
			}

			double step = initial_step;
			bool accepted = false;

			for (int ls = 0; ls < max_line_search_iters; ++ls) {
				Vec3 b_trial = b - step * grad_b;
				Mat3 M_trial = retract_spd(M, -step * grad_M);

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
	const Mat3 get_A() const { return SPD_invsqrt(M); }

  private:
	Vec3 b = Vec3::Zero();
	Mat3 M = Mat3::Identity();

	static constexpr std::string log_name = "EllipsoidFitter";

	static constexpr double kEps = 1e-12;
	static constexpr int max_iters = 200;
	static constexpr double grad_tol = 1e-8;
	static constexpr double obj_tol = 1e-12;
	static constexpr int max_line_search_iters = 25;
	static constexpr double initial_step = 1.0;
	static constexpr double armijo_c = 1e-4;
	static constexpr double step_shrink = 0.5;

	double objective(const std::vector<Vec3> &points) const { return objective(points, b, M); }

	static double objective(const std::vector<Vec3> &points, const Vec3 &b, const Mat3 &M) {
		double f = 0.0;
		for (const auto &p : points) {
			Vec3 d = p - b;
			double q = d.dot(M * d);
			double r = q - 1.0;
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
			double r = q - 1.0;

			grad_b += r * (M * d);
			grad_M += r * (d * d.transpose());
		}

		grad_b *= -4.0;
		grad_M *= 2.0;
		grad_M = symmetrize(grad_M);
	}
};
