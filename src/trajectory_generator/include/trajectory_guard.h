#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <functional>

// Framework validation uses Bernstein convex hulls, independently of T3.
namespace mrpc_guard {
using Curve = Eigen::Matrix<double, Eigen::Dynamic, 3>;
inline double choose(int n, int k) {
  double x = 1;
  for (int j=1; j<=k; ++j) x *= double(n-j+1)/j;
  return x;
}
inline Curve bernstein(const Eigen::RowVectorXd& coefficients, double duration) {
  Curve points = Curve::Zero(6,3);
  for (int axis=0; axis<3; ++axis)
    for (int i=0; i<6; ++i)
      for (int k=0; k<=i; ++k)
        points(i,axis) += coefficients(axis*6+k)*std::pow(duration,k)*choose(i,k)/choose(5,k);
  return points;
}
inline void split(const Curve& c, double u, Curve& left, Curve& right) {
  Curve work=c; int n=c.rows(); left.resize(n,3); right.resize(n,3);
  for (int level=0; level<n; ++level) {
    left.row(level)=work.row(0); right.row(n-1-level)=work.row(n-1-level);
    for (int j=0; j<n-level-1; ++j) work.row(j)=(1-u)*work.row(j)+u*work.row(j+1);
  }
}
inline Curve derivative(const Curve& c, double duration) {
  return (c.rows()-1)*(c.bottomRows(c.rows()-1)-c.topRows(c.rows()-1))/duration;
}
inline double normBound(const Curve& c, int depth=3) {
  if (!depth) return c.rowwise().norm().maxCoeff();
  Curve left,right; split(c,.5,left,right);
  return std::max(normBound(left,depth-1),normBound(right,depth-1));
}
inline bool corridorFree(const Curve& c,
    const std::function<bool(const Eigen::Vector3d&,const Eigen::Vector3d&)>& free_box,
    int depth=14) {
  if (!c.allFinite()) return false;
  if (free_box(c.colwise().minCoeff(),c.colwise().maxCoeff())) return true;
  if (!depth) return false;  // Unresolved contact is rejected conservatively.
  Curve left,right; split(c,.5,left,right);
  return corridorFree(left,free_box,depth-1) && corridorFree(right,free_box,depth-1);
}
inline bool validate(const Eigen::MatrixXd& c,const Eigen::VectorXd& times,
                     const Eigen::MatrixXd& path,const Eigen::MatrixXd& velocity,
                     const Eigen::MatrixXd& acceleration,double max_v,double max_a) {
  if (c.cols()!=18 || c.rows()!=times.size() || path.rows()!=c.rows()+1 ||
      !c.allFinite() || !times.allFinite() || (times.array()<=0).any()) return false;
  Curve previous_v,previous_a;
  const double tol=2e-5;
  for (int i=0;i<c.rows();++i) {
    Curve p=bernstein(c.row(i),times(i)),v=derivative(p,times(i)),a=derivative(v,times(i));
    if ((p.row(0)-path.row(i)).norm()>tol || (p.row(5)-path.row(i+1)).norm()>tol ||
        normBound(v)>max_v+tol || normBound(a)>max_a+tol) return false;
    if (i && ((v.row(0)-previous_v.bottomRows(1)).norm()>tol ||
              (a.row(0)-previous_a.bottomRows(1)).norm()>tol)) return false;
    if (i==0 && ((v.row(0)-velocity.row(0)).norm()>tol || (a.row(0)-acceleration.row(0)).norm()>tol)) return false;
    if (i==c.rows()-1 && ((v.bottomRows(1)-velocity.row(1)).norm()>tol ||
                         (a.bottomRows(1)-acceleration.row(1)).norm()>tol)) return false;
    previous_v=v; previous_a=a;
  }
  return true;
}
}  // namespace mrpc_guard
