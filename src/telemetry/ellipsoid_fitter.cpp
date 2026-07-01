#include "ellipsoid_fitter.hpp"

void EllipsoidFitter::fit(const std::vector<Vec3> &points) {
	if (points.size() < 9) {
		throw std::runtime_error(format_log("Need at least 9 points", LogLevel::Error, log_name));
	}

	Vec3 min_p = points.front();
	Vec3 max_p = points.front();

	for (const auto &p : points) {
		min_p.x() = std::min(min_p.x(), p.x());
		min_p.y() = std::min(min_p.y(), p.y());
		min_p.z() = std::min(min_p.z(), p.z());

		max_p.x() = std::max(max_p.x(), p.x());
		max_p.y() = std::max(max_p.y(), p.y());
		max_p.z() = std::max(max_p.z(), p.z());
	}

	b = (min_p + max_p) * 0.5;

	double prev_f = objective(points);

	for (int iter = 0; iter < max_iters; ++iter) {
		Vec3 grad_b;
		Mat3 grad_M;
		compute_gradients(points, grad_b, grad_M);
		grad_M = symmetrize(grad_M);

		double b_norm = grad_b.norm();
		double M_norm = grad_M.norm();

		if (std::sqrt(b_norm * b_norm + M_norm * M_norm) < grad_tol) {
			break;
		}

		const double eps = 1e-12;
		Vec3 dir_b = -grad_b / std::max(b_norm, eps);
		Mat3 dir_M = -grad_M / std::max(M_norm, eps);

		double dir_deriv = grad_b.dot(dir_b) + (grad_M.cwiseProduct(dir_M)).sum();

		double step = initial_step;
		bool accepted = false;

		for (int ls = 0; ls < max_line_search_iters; ++ls) {
			Vec3 b_trial = b + step * dir_b;
			Mat3 M_trial = retract_spd(M, step * dir_M);
			M_trial = symmetrize(M_trial);

			Eigen::LLT<Mat3> llt(M_trial);
			if (llt.info() != Eigen::Success) {
				step *= step_shrink;
				continue;
			}

			double f_trial = objective(points, b_trial, M_trial);

			if (std::isfinite(f_trial) &&
				f_trial <= prev_f + armijo_c * step * dir_deriv) {
				b = b_trial;
				M = M_trial;
				prev_f = f_trial;
				accepted = true;
				break;
			}

			step *= step_shrink;
		}

		if (!accepted) {
			throw std::runtime_error(format_log(
				"Line search failed to find a valid step at iteration " + std::to_string(iter),
				LogLevel::Warning, log_name));
		}

		if (prev_f < obj_tol) {
			break;
		}
	}

	M = symmetrize(M);
}
void EllipsoidFitter::test_ellipsoid_fitter() {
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

		Vec3 p = b_true + desired_magnitude * A_true.inverse() * s;

		points.push_back(p);
	}

	fit(points);

	Vec3 b_est = get_b();
	Mat3 A_est = get_A();

	std::cout << "True b:\n" << b_true.transpose() << "\n\n";
	std::cout << "Estimated b:\n" << b_est.transpose() << "\n\n";
	std::cout << "True A:\n" << A_true << "\n\n";
	std::cout << "Estimated A:\n" << A_est << "\n\n";
	std::cout << "Bias error = " << (b_est - b_true).norm() << "\n";
	std::cout << "A error = " << (A_est - A_true).norm() << "\n";
}

double EllipsoidFitter::objective(const std::vector<Vec3> &points) { return objective(points, b, M); }

double EllipsoidFitter::objective(const std::vector<Vec3> &points, const Vec3 &b, const Mat3 &M) {
	double f = 0.0;
	for (const auto &p : points) {
		Vec3 d = p - b;
		double q = d.dot(M * d);
		double r = q - desired_magnitude * desired_magnitude;
		f += r * r;
	}
	return f;
}

Mat3 EllipsoidFitter::SPD_sqrt(const Mat3 &M) {
	Eigen::SelfAdjointEigenSolver<Mat3> es(symmetrize(M));
	if (es.info() != Eigen::Success) {
		throw std::runtime_error(format_log("Eigen decomposition failed", LogLevel::Error, log_name));
	}

	Eigen::Vector3d d = es.eigenvalues().cwiseMax(kEps).array().sqrt();
	return es.eigenvectors() * d.asDiagonal() * es.eigenvectors().transpose();
}

Mat3 EllipsoidFitter::SPD_invsqrt(const Mat3 &M) {
	Eigen::SelfAdjointEigenSolver<Mat3> es(symmetrize(M));
	if (es.info() != Eigen::Success) {
		throw std::runtime_error(format_log("Eigen decomposition failed", LogLevel::Error, log_name));
	}

	Eigen::Vector3d d = es.eigenvalues().cwiseMax(kEps).array().sqrt();
	Eigen::Vector3d invd = d.array().inverse();
	return es.eigenvectors() * invd.asDiagonal() * es.eigenvectors().transpose();
}

Mat3 EllipsoidFitter::exp_SPD(const Mat3 &A) {
	Eigen::SelfAdjointEigenSolver<Mat3> es(symmetrize(A));
	if (es.info() != Eigen::Success) {
		throw std::runtime_error(format_log("Eigen decomposition failed", LogLevel::Error, log_name));
	}

	Eigen::Vector3d d = es.eigenvalues().array().exp();
	return es.eigenvectors() * d.asDiagonal() * es.eigenvectors().transpose();
}

Mat3 EllipsoidFitter::retract_spd(const Mat3 &M, const Mat3 &H) {
	Mat3 Msqrt = SPD_sqrt(M);
	Mat3 Minvsqrt = SPD_invsqrt(M);

	return symmetrize(Msqrt * exp_SPD(symmetrize(Minvsqrt * H * Minvsqrt)) * Msqrt);
}

void EllipsoidFitter::compute_gradients(const std::vector<Vec3> &points, Vec3 &grad_b, Mat3 &grad_M) const {
	grad_b.setZero();
	grad_M.setZero();

	for (const auto &p : points) {
		Vec3 d = p - b;
		double q = d.dot(M * d);
		double r = q - desired_magnitude * desired_magnitude;

		grad_b += r * (M * d);
		grad_M += r * (d * d.transpose());
	}

	grad_b *= -4.0;
	grad_M *= 2.0;
	grad_M = symmetrize(grad_M);
}
