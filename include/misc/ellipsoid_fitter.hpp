#pragma once

#include "utils.hpp"

class EllipsoidFitter {
  public:
	EllipsoidFitter(double desired_magnitude) : desired_magnitude(desired_magnitude) {}

	void fit(const std::vector<Vec3> &points);
	void test_ellipsoid_fitter();

	const Vec3 get_b() const { return b; }
	const Mat3 get_M() const { return M; }
	const Mat3 get_A() const {
		Eigen::LLT<Mat3> llt(M);
		return llt.matrixU();
	}

  private:
	double desired_magnitude;

	Vec3 b = Vec3::Zero();
	Mat3 M = Mat3::Identity();

	static constexpr std::string log_name = "EllipsoidFitter";

	static constexpr double kEps = 1e-12;
	static constexpr int max_iters = 500;
	static constexpr double grad_tol = 1e-8;
	static constexpr double obj_tol = 1e-12;
	static constexpr int max_line_search_iters = 50;
	static constexpr double initial_step = 1e-2;
	static constexpr double armijo_c = 1e-6;
	static constexpr double step_shrink = 0.5;

	double objective(const std::vector<Vec3> &points);
	double objective(const std::vector<Vec3> &points, const Vec3 &b, const Mat3 &M);
	static Mat3 symmetrize(const Mat3 &A) { return 0.5 * (A + A.transpose()); }
	static Mat3 SPD_sqrt(const Mat3 &M);
	static Mat3 SPD_invsqrt(const Mat3 &M);
	static Mat3 exp_SPD(const Mat3 &A);
	static Mat3 retract_spd(const Mat3 &M, const Mat3 &H);
	void compute_gradients(const std::vector<Vec3> &points, Vec3 &grad_b, Mat3 &grad_M) const;
};

