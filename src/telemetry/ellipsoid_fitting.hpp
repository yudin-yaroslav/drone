#pragma once

#include <Eigen/Core>
#include <vector>

void fit_ellipsoid(const std::vector<Vec3> &points, Mat3 &A, Vec3 &B);
