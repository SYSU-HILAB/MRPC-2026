#include <iostream>
#include <so3_control/SO3Control.h>
#include <so3_control/student_outer_control.h>
#include <stdexcept>
#include <cmath>
#include <time.h>


SO3Control::SO3Control()
  : mass_(0.5)
  , g_(9.81)
{
  acc_.setZero();
  omega_.setZero();
  moment_.setZero();
  R_.setIdentity();
  J_ = Eigen::Vector3d(6.15e-3, 6.70e-3, 1.12e-2).asDiagonal();
}

void
SO3Control::setMass(const double mass)
{
  mass_ = mass;
}

void
SO3Control::setGravity(const double g)
{
  g_ = g;
}

void
SO3Control::setInertia(const Eigen::Matrix3d& inertia)
{
  J_ = inertia;
}

void
SO3Control::setPosition(const Eigen::Vector3d& position)
{
  pos_ = position;
}

void
SO3Control::setVelocity(const Eigen::Vector3d& velocity)
{
  vel_ = velocity;
}

void
SO3Control::calculateControl(const Eigen::Vector3d& des_pos,
                             const Eigen::Vector3d& des_vel,
                             const Eigen::Vector3d& des_acc,
                             const double des_yaw, const double des_yaw_dot,
                             const Eigen::Vector3d& kx,
                             const Eigen::Vector3d& kv)   //用于根据期望的位置、速度、加速度、偏航角及其变化率以及控制增益等信息，计算出控制所需的力向量 force_ 和姿态四元数 orientation_
{
  if (external_.enabled()) {
    const auto command=external_.update(control_time_,pos_,vel_,R_,omega_,
        des_pos,des_vel,des_acc,des_yaw,des_yaw_dot,mass_,g_,J_.diagonal());
    force_=command.force;
    orientation_=command.orientation;
    moment_=command.moment;
    bonus_saturated_=false;
    return;
  }
  // Q5 outer loop. The attitude/rate inner loop below is supplied framework code.
  force_ = mrpc_student::desired_force(des_pos-pos_, des_vel-vel_, des_acc,
                                       kx, kv, mass_, g_, 5.0);
  applyBonus(des_pos, des_vel, des_acc);
  orientation_ = Eigen::Quaterniond(mrpc_student::desired_attitude(force_, des_yaw));
}

void SO3Control::applyBonus(const Eigen::Vector3d& des_pos,
                          const Eigen::Vector3d& des_vel,
                          const Eigen::Vector3d& des_acc)
{
  if (!bonus_enabled_) return;
  Eigen::Vector3d acceleration = force_ / mass_ - g_ * Eigen::Vector3d::UnitZ();
  if (control_time_ != bonus_time_) {
    double dt = control_time_ - bonus_time_;
    if (bonus_time_ < 0.0 || dt <= 0.0 || dt > 0.1) {
      bonus_.reset();
      dt = 0.0;
    }
    mrpc_bonus::Context context{pos_, vel_, des_pos, des_vel, des_acc, acceleration, dt};
    timespec before, after;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &before);
    bonus_correction_ = bonus_.update(context);
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &after);
    bonus_cpu_ms_ = (after.tv_sec-before.tv_sec)*1000.0 + (after.tv_nsec-before.tv_nsec)*1e-6;
    bonus_time_ = control_time_;
    if (!bonus_correction_.allFinite()) throw std::runtime_error("BONUS_NONFINITE");
    if (bonus_cpu_ms_ > 5.0) throw std::runtime_error("BONUS_CPU_BUDGET_EXCEEDED");
  }
  acceleration += bonus_correction_;
  const double norm = acceleration.norm();
  if (!std::isfinite(norm)) throw std::runtime_error("BONUS_NONFINITE");
  bonus_saturated_ = norm > 5.0;
  if (bonus_saturated_) acceleration *= 5.0 / norm;
  force_ = mass_ * (acceleration + g_ * Eigen::Vector3d::UnitZ());
}

const Eigen::Vector3d&
SO3Control::getComputedForce(void)
{
  return force_;
}

const Eigen::Quaterniond&
SO3Control::getComputedOrientation(void)
{
  return orientation_;
}

void
SO3Control::setAcc(const Eigen::Vector3d& acc)
{
  acc_ = acc;
}

void
SO3Control::setAttitude(const Eigen::Quaterniond& attitude)
{
  R_ = attitude.normalized().toRotationMatrix();
}

void
SO3Control::setOmega(const Eigen::Vector3d& omega)
{
  omega_ = omega;
}

void
SO3Control::calculateAttitudeControl(const Eigen::Vector3d& kR,
                                     const Eigen::Vector3d& kOm)
{
  const Eigen::Matrix3d Rd = orientation_.toRotationMatrix();
  const float R11 = static_cast<float>(R_(0, 0));
  const float R12 = static_cast<float>(R_(0, 1));
  const float R13 = static_cast<float>(R_(0, 2));
  const float R21 = static_cast<float>(R_(1, 0));
  const float R22 = static_cast<float>(R_(1, 1));
  const float R23 = static_cast<float>(R_(1, 2));
  const float R31 = static_cast<float>(R_(2, 0));
  const float R32 = static_cast<float>(R_(2, 1));
  const float R33 = static_cast<float>(R_(2, 2));
  const float Rd11 = static_cast<float>(Rd(0, 0));
  const float Rd12 = static_cast<float>(Rd(0, 1));
  const float Rd13 = static_cast<float>(Rd(0, 2));
  const float Rd21 = static_cast<float>(Rd(1, 0));
  const float Rd22 = static_cast<float>(Rd(1, 1));
  const float Rd23 = static_cast<float>(Rd(1, 2));
  const float Rd31 = static_cast<float>(Rd(2, 0));
  const float Rd32 = static_cast<float>(Rd(2, 1));
  const float Rd33 = static_cast<float>(Rd(2, 2));

  const float eR1 = 0.5f * (R12 * Rd13 - R13 * Rd12 + R22 * Rd23 - R23 * Rd22 +
                            R32 * Rd33 - R33 * Rd32);
  const float eR2 = 0.5f * (R13 * Rd11 - R11 * Rd13 - R21 * Rd23 + R23 * Rd21 -
                            R31 * Rd33 + R33 * Rd31);
  const float eR3 = 0.5f * (R11 * Rd12 - R12 * Rd11 + R21 * Rd22 - R22 * Rd21 +
                            R31 * Rd32 - R32 * Rd31);

  const Eigen::Vector3d eR(eR1, eR2, eR3);
  const Eigen::Vector3d inertia_omega = J_ * omega_;
  moment_ = -kR.cwiseProduct(eR) - kOm.cwiseProduct(omega_) +
            omega_.cross(inertia_omega);
}

const Eigen::Vector3d&
SO3Control::getComputedMoment(void)
{
  return moment_;
}
