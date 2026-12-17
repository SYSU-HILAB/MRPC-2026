#include "trajectory_generator_waypoint.h"
#include "student_trajectory.h"
#include <fstream>
#include <iostream>
#include <ros/console.h>
#include <ros/ros.h>
#include <stdio.h>
#include <string>

using namespace std;
using namespace Eigen;

#define inf 1 >> 30

TrajectoryGeneratorWaypoint::TrajectoryGeneratorWaypoint() {}

TrajectoryGeneratorWaypoint::~TrajectoryGeneratorWaypoint() {}

Eigen::MatrixXd TrajectoryGeneratorWaypoint::PolyQPGeneration(
    const int d_order,           // the order of derivative
    const Eigen::MatrixXd &Path, // waypoints coordinates (3d)
    const Eigen::MatrixXd &Vel,  // boundary velocity
    const Eigen::MatrixXd &Acc,  // boundary acceleration
    const Eigen::VectorXd &Time) // time allocation in each segment
{
  if (d_order != 3 || Path.rows() < 2 || Path.cols() != 3 ||
      Time.size() != Path.rows() - 1 || Vel.rows()!=2 || Vel.cols()!=3 ||
      Acc.rows()!=2 || Acc.cols()!=3 || !Vel.allFinite() || !Acc.allFinite() || !Path.allFinite() ||
      !Time.allFinite() || (Time.array() <= 1e-6).any()) {
    ROS_WARN("Invalid or degenerate minimum-jerk path; no trajectory generated");
    return MatrixXd();
  }
  const int segments = Time.size();
  MatrixXd system = MatrixXd::Zero(6*segments,6*segments);
  MatrixXd boundary = MatrixXd::Zero(6*segments,3);
  // End position, velocity, acceleration; interior position and C4 matching.
  // The derivative rows and the simultaneous solve come from the student's T3.
  try {
    for (int d=0; d<3; ++d) {
      system.block(d,0,1,6) = mrpc_student::derivative_basis(0,d);
      system.block(6*segments-3+d,6*(segments-1),1,6) =
          mrpc_student::derivative_basis(Time(segments-1),d);
    }
    boundary.row(0)=Path.row(0); boundary.row(1)=Vel.row(0); boundary.row(2)=Acc.row(0);
    boundary.row(6*segments-3)=Path.bottomRows(1);
    boundary.row(6*segments-2)=Vel.row(1); boundary.row(6*segments-1)=Acc.row(1);
    for (int i=0; i<segments-1; ++i) {
      const int row=6*i+3;
      system.block(row,6*i,1,6)=mrpc_student::derivative_basis(Time(i),0);
      boundary.row(row)=Path.row(i+1);
      for (int d=0; d<5; ++d) {
        system.block(row+1+d,6*i,1,6)=mrpc_student::derivative_basis(Time(i),d);
        system.block(row+1+d,6*(i+1),1,6)=-mrpc_student::derivative_basis(0,d);
      }
    }
    MatrixXd solved=mrpc_student::solve_constraints(system,boundary);
    if (solved.rows()!=6*segments || solved.cols()!=3 || !solved.allFinite() ||
        (system*solved-boundary).norm()>1e-6*(1+boundary.norm())) {
      ROS_ERROR("T3: invalid solution or boundary residual exceeds tolerance");
      return MatrixXd();
    }
    MatrixXd PolyCoeff(segments,18);
    for (int i=0; i<segments; ++i)
      for (int axis=0; axis<3; ++axis)
        PolyCoeff.block(i,6*axis,1,6)=solved.block(6*i,axis,6,1).transpose();
    return PolyCoeff;
  } catch (const std::exception& error) {
    ROS_ERROR_STREAM("T3 trajectory interface: " << error.what());
    return MatrixXd();
  }
}

double TrajectoryGeneratorWaypoint::getObjective() {
  _qp_cost = (_Px.transpose() * _Q * _Px + _Py.transpose() * _Q * _Py +
              _Pz.transpose() * _Q * _Pz)(0);
  return _qp_cost;
}

Vector3d TrajectoryGeneratorWaypoint::getPosPoly(MatrixXd polyCoeff, int k,
                                                 double t) {
  Vector3d ret;
  int _poly_num1D = (int)polyCoeff.cols() / 3;
  for (int dim = 0; dim < 3; dim++) {
    VectorXd coeff = (polyCoeff.row(k)).segment(dim * _poly_num1D, _poly_num1D);
    VectorXd time = VectorXd::Zero(_poly_num1D);

    for (int j = 0; j < _poly_num1D; j++)
      if (j == 0)
        time(j) = 1.0;
      else
        time(j) = pow(t, j);

    ret(dim) = coeff.dot(time);
    // cout << "dim:" << dim << " coeff:" << coeff << endl;
  }

  return ret;
}

Vector3d TrajectoryGeneratorWaypoint::getVelPoly(MatrixXd polyCoeff, int k,
                                                 double t) {
  Vector3d ret;
  int _poly_num1D = (int)polyCoeff.cols() / 3;
  for (int dim = 0; dim < 3; dim++) {
    VectorXd coeff = (polyCoeff.row(k)).segment(dim * _poly_num1D, _poly_num1D);
    VectorXd time = VectorXd::Zero(_poly_num1D);

    for (int j = 0; j < _poly_num1D; j++)
      if (j == 0)
        time(j) = 0.0;
      else
        time(j) = j * pow(t, j - 1);

    ret(dim) = coeff.dot(time);
  }

  return ret;
}

Vector3d TrajectoryGeneratorWaypoint::getAccPoly(MatrixXd polyCoeff, int k,
                                                 double t) {
  Vector3d ret;
  int _poly_num1D = (int)polyCoeff.cols() / 3;
  for (int dim = 0; dim < 3; dim++) {
    VectorXd coeff = (polyCoeff.row(k)).segment(dim * _poly_num1D, _poly_num1D);
    VectorXd time = VectorXd::Zero(_poly_num1D);

    for (int j = 0; j < _poly_num1D; j++)
      if (j == 0 || j == 1)
        time(j) = 0.0;
      else
        time(j) = j * (j - 1) * pow(t, j - 2);

    ret(dim) = coeff.dot(time);
  }

  return ret;
}
