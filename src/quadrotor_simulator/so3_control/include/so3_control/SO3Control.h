#ifndef __SO3_CONTROL_H__
#define __SO3_CONTROL_H__

#include <Eigen/Geometry>
#include <so3_control/student_bonus_control.h>
#include <so3_control/external_controller.h>

class SO3Control
{
public:
  SO3Control();

  void setMass(const double mass);
  void setGravity(const double g);
  void setInertia(const Eigen::Matrix3d& inertia);
  void setPosition(const Eigen::Vector3d& position);
  void setVelocity(const Eigen::Vector3d& velocity);
  void setAcc(const Eigen::Vector3d& acc);
  void setAttitude(const Eigen::Quaterniond& attitude);
  void setOmega(const Eigen::Vector3d& omega);
  void setAccelerationFeedbackScale(double scale) { acceleration_feedback_scale_ = scale; }
  void setBonusEnabled(bool enabled) { bonus_enabled_ = enabled; }
  void setControlTime(double stamp) { control_time_ = stamp; }
  void setExternalController(const std::string& path, int timeout_ms) { external_.configure(path,timeout_ms); }
  bool externalEnabled() const { return external_.enabled(); }
  double getExternalWallMs() const { return external_.lastWallMs(); }
  double getBonusCpuMs() const { return bonus_cpu_ms_; }
  bool getBonusSaturated() const { return bonus_saturated_; }

  void calculateControl(const Eigen::Vector3d& des_pos,
                        const Eigen::Vector3d& des_vel,
                        const Eigen::Vector3d& des_acc, const double des_yaw,
                        const double des_yaw_dot, const Eigen::Vector3d& kx,
                        const Eigen::Vector3d& kv);

  // Attitude loop (kR) and body-rate loop (kOm). Call after calculateControl().
  void calculateAttitudeControl(const Eigen::Vector3d& kR,
                                const Eigen::Vector3d& kOm);

  const Eigen::Vector3d&    getComputedForce(void);
  const Eigen::Quaterniond& getComputedOrientation(void);
  const Eigen::Vector3d&    getComputedMoment(void);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
  ExternalController external_;
  void applyBonus(const Eigen::Vector3d& des_pos, const Eigen::Vector3d& des_vel,
                  const Eigen::Vector3d& des_acc);
  mrpc_bonus::Controller bonus_;
  bool bonus_enabled_ = false, bonus_saturated_ = false;
  double control_time_ = 0.0, bonus_time_ = -1.0, bonus_cpu_ms_ = 0.0;
  Eigen::Vector3d bonus_correction_ = Eigen::Vector3d::Zero();
  // Inputs for the controller
  double          mass_;
  double          g_;
  double          acceleration_feedback_scale_ = 1.0;
  Eigen::Matrix3d J_;
  Eigen::Vector3d pos_;
  Eigen::Vector3d vel_;
  Eigen::Vector3d acc_;
  Eigen::Matrix3d R_;
  Eigen::Vector3d omega_;

  // Outputs of the controller
  Eigen::Vector3d    force_;
  Eigen::Quaterniond orientation_;
  Eigen::Vector3d    moment_;
};

#endif
