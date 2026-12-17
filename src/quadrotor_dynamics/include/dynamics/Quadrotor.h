#ifndef __QUADROTOR_DYNAMICS_QUADROTOR_H__
#define __QUADROTOR_DYNAMICS_QUADROTOR_H__

#include <Eigen/Core>
#include <boost/array.hpp>
#include <deque>
#include <utility>
#include <string>
#include <functional>

namespace QuadrotorSimulator
{

class Quadrotor
{
public:
  struct State
  {
    Eigen::Vector3d x;
    Eigen::Vector3d v;
    Eigen::Matrix3d R;
    Eigen::Vector3d omega;
    Eigen::Array4d  motor_rpm;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
  };

  Quadrotor();

  // Optional chapter-1 interface. The regular ROS simulator never sets this
  // callback; it is set only inside the isolated student model worker.
  struct RigidBodyInput {
    double mass, gravity, thrust;
    Eigen::Matrix3d rotation, inertia;
    Eigen::Vector3d velocity, angular_velocity;
    Eigen::Vector3d external_force, drag_force, moment, external_moment;
  };
  typedef std::function<void(const RigidBodyInput&,Eigen::Vector3d&,Eigen::Vector3d&)> RigidBodyEvaluator;
  void setRigidBodyEvaluator(RigidBodyEvaluator evaluator) { rigid_body_evaluator_=evaluator; }

  const Quadrotor::State& getState(void) const;

  void setState(const Quadrotor::State& state);

  void setStatePos(const Eigen::Vector3d& Pos);

  double getMass(void) const;
  void setMass(double mass);

  double getGravity(void) const;
  void setGravity(double g);

  const Eigen::Matrix3d& getInertia(void) const;
  void setInertia(const Eigen::Matrix3d& inertia);

  double getArmLength(void) const;
  void setArmLength(double d);

  double getPropRadius(void) const;
  void setPropRadius(double r);

  double getPropellerThrustCoefficient(void) const;
  void setPropellerThrustCoefficient(double kf);

  double getPropellerMomentCoefficient(void) const;
  void setPropellerMomentCoefficient(double km);

  double getMotorTimeConstant(void) const;
  void setMotorTimeConstant(double k);

  // Configure before stepping: the challenge adds a pure 50 ms delay and chirp.
  void setCourseChallenge(bool enabled);
  void setCourseProfile(const std::string& name);
  Eigen::Matrix<double,18,1> getDisturbanceSample() const;
  double getMotorCommandDelay() const;
  double getSimulationTime() const;
  double getTimeVaryingFrequency(double time) const;
  const Eigen::Array4d& getAppliedMotorInput() const;
  // Airborne initialization: motors and command prehistory already at steady RPM.
  void initializeMotorRPM(double rpm);

  const Eigen::Vector3d& getExternalForce(void) const;
  void setExternalForce(const Eigen::Vector3d& force);

  const Eigen::Vector3d& getExternalMoment(void) const;
  void setExternalMoment(const Eigen::Vector3d& moment);

  double getMaxRPM(void) const;
  void setMaxRPM(double max_rpm);

  double getMinRPM(void) const;
  void setMinRPM(double min_rpm);

  // Inputs are desired RPM for the motors
  // Rotor numbering is:
  //   *1*    Front
  // 3     4
  //    2
  // with 1 and 2 clockwise and 3 and 4 counter-clockwise (looking from top)
  void setInput(double u1, double u2, double u3, double u4);

  // Runs the actual dynamics simulation with a time step of dt
  void step(double dt);

  // For internal use, but needs to be public for odeint
  typedef boost::array<double, 26> InternalState; // + four integrated rotor phases
  void operator()(const Quadrotor::InternalState& x,
                  Quadrotor::InternalState&       dxdt, const double /* t */);

  Eigen::Vector3d getAcc() const;

private:
  RigidBodyEvaluator rigid_body_evaluator_;
  void updateInternalState(void);

  double          alpha0; // AOA
  double          g_;     // gravity
  double          mass_;
  Eigen::Matrix3d J_; // Inertia
  double          kf_;
  double          km_;
  double          prop_radius_;
  double          arm_length_;
  double          motor_time_constant_; // unit: sec
  double          max_rpm_;
  double          min_rpm_;

  Quadrotor::State state_;

  Eigen::Vector3d acc_;

  Eigen::Array4d  input_;
  Eigen::Vector3d external_force_;
  Eigen::Vector3d external_moment_;

  InternalState internal_state_;
  double        sim_time_;
  double        motor_command_delay_;
  bool          time_varying_noise_;
  bool modal_enabled_[2] = {true,true};
  bool prop_enabled_ = true;
  Eigen::Matrix<double,18,1> disturbances(const InternalState& x,double time) const;
  std::deque<std::pair<double, Eigen::Array4d>> input_history_;
  void applyDueInputs(double time);
};
}
#endif
