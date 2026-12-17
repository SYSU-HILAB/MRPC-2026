#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>
// Supplied course backend. Trajectory algebra is not a v8 fill-in exercise.
namespace mrpc_student {
inline Eigen::Matrix<double,1,6> derivative_basis(double t,int derivative) {
  if (!std::isfinite(t)||t<0||derivative<0||derivative>5)
    throw std::invalid_argument("invalid derivative basis input");
  Eigen::Matrix<double,1,6> result=Eigen::Matrix<double,1,6>::Zero();
  for(int power=derivative;power<6;++power) {
    double multiplier=1;
    for(int j=0;j<derivative;++j)multiplier*=power-j;
    result(power)=multiplier*std::pow(t,power-derivative);
  }
  return result;
}
inline Eigen::MatrixXd solve_constraints(const Eigen::MatrixXd& A,const Eigen::MatrixXd& B) {
  if(A.rows()<1||A.rows()!=A.cols()||B.rows()!=A.rows()||B.cols()!=3||!A.allFinite()||!B.allFinite())
    throw std::invalid_argument("invalid trajectory constraints");
  Eigen::FullPivLU<Eigen::MatrixXd> solver(A);
  if(!solver.isInvertible())throw std::invalid_argument("singular trajectory constraints");
  return solver.solve(B);
}
}
