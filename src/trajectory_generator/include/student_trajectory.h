#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>

namespace mrpc_student {
// T3: row b_d(t), so that b_d(t) * c = p^(d)(t).
// t: finite seconds, t >= 0. derivative: integer 0..5.
// Return a 1x6 row for ascending powers c0..c5. Invalid input: invalid_argument.
inline Eigen::Matrix<double, 1, 6> derivative_basis(double t, int derivative) {
  throw std::logic_error("TODO T3: derivative_basis");
}

// T4: solve A*C = B for the three axes simultaneously; do not invert A.
// A: finite nonsingular NxN, B: finite Nx3, N >= 1. Return Nx3.
// Invalid shapes/nonfinite input/singular system: invalid_argument.
inline Eigen::MatrixXd solve_constraints(const Eigen::MatrixXd& A,
                                         const Eigen::MatrixXd& B) {
  throw std::logic_error("TODO T4: solve_constraints");
}
}  // namespace mrpc_student
