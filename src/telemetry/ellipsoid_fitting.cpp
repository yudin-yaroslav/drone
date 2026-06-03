#include "ellipsoid_fitting.hpp"

Mat3 retract_spd(const Mat3 &M, const Mat3 &H) {
	// R_M(H) = M^{1/2} exp(M^{-1/2} H M^{-1/2}) M^{1/2}
	Mat3 Msqrt = spd_sqrt(M);
	Mat3 Minvsqrt = spd_invsqrt(M);

	return Msqrt * exp_sym(Minvsqrt * H * Minvsqrt) * Msqrt;
}

void fit_ellipsoid(const std::vector<Vec3> &points, Mat3 &M, Vec3 &b) {
	// Input:
	// --- points = the vector of 3D points to be estimated by an ellipsoid.
	//
	// Output:
	// --- M = the symmetric positive definite matrix;
	// --- b = the offset.
	// (x-b)^T M (x-b) = 1, because this is equivalent to x=Au+b for ||u||=1.
	//
	// Algorithm:
	// Gradient descent on the manifold R^3 x SPD(3) to minimize f(b, M) = \sum_{i=1}^N ( (p_i - b)^T M (p_i - b) - 1)^2.
	//
	// 1) Differentiate with respect to b in R^3 along u in R^3:
	// Df_b(u) = -4 \sum_{i=1}^N ( (p_i - b)^T M (p_i - b) - 1 ) u^T M (p_i - b)
	// grad_b f = -4 \sum_{i=1}^N ( (p_i - b)^T M (p_i - b) - 1 ) M (p_i - b)
	//
	// 2) Differentiate with respect to M in R^3 along S in Sym(3) in R^3:
	// Df_M(H) = 2 \sum_{i=1}^N ( (p_i - b)^T M (p_i - b) - 1 ) (p_i - b)^T H (p_i - b)
	// grad_M f = 2 \sum_{i=1}^N ( (p_i - b)^T M (p_i - b) - 1 ) (p_i - b) (p_i - b)^T
	//
	// 3) Choose a retraction for M:
	// R_M(H) = M^{1/2} exp(M^{-1/2} H M^{-1/2}) M^{1/2}
	//
	// 4) Apply descent step:
	// b_{k+1} = b_k - a_k grad_b f
	// M_{k+1} = R_{M_k} (-a_k grad_{M_k} f)
}
