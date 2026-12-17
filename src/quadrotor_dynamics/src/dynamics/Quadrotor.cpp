#include "dynamics/Quadrotor.h"
#include "ode/boost/numeric/odeint.hpp"
#include <Eigen/Geometry>
#include <boost/bind.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace odeint = boost::numeric::odeint;

namespace
{

// Robot Paramters Table
struct QuadrotorParameters
{
  double mass;
  double Ixx;
  double Iyy;
  double Izz;
  double modal_freq_hz[2];
  double modal_force_amp[2];
  double modal_moment_amp[2];
  double modal_phase[2];
  double prop_noise_ratio;
  double prop_phase[4];
  double motor_command_delay_s;
  double varying_frequency_center_hz;
  double varying_frequency_span_hz;
  double varying_period_s;
  double varying_force_amp_N;
  double varying_moment_amp_Nm;
};

const QuadrotorParameters quadrotorParam = {
  1.72,
  6.15e-3,
  6.70e-3,
  1.12e-2,
  {10.0, 30.0},
  {0.45, 0.20},
  {0.015, 0.008},
  {0.35, 1.20},
  0.04,
  {0.0, 1.5707963267948966, 3.141592653589793, 4.71238898038469},
  0.050,
  22.5, 7.5, 20.0,
  0.20, 0.004,
};

const double kPi = 3.141592653589793;

}  // namespace

/*state表示的是四旋翼的状态的一个矩阵，x表示四旋翼的位置，v表示速度，R表示姿态，omega表示角速度，motor_rpm表示电机转速，四旋翼的状态由以上几个参数进行表示*/

namespace QuadrotorSimulator
{

Quadrotor::Quadrotor(void)    //模型的初始化
{
  alpha0     = 48; // degree    //螺旋桨的初始攻角 
  g_         = 9.81;            //重力加速度
  mass_      = quadrotorParam.mass;
  const double Ixx = quadrotorParam.Ixx;
  const double Iyy = quadrotorParam.Iyy;
  const double Izz = quadrotorParam.Izz;
  sim_time_  = 0.0;
  motor_command_delay_ = 0.0;
  time_varying_noise_ = false;
  internal_state_ = {};
  prop_radius_ = 0.062;          //螺旋桨半径
  J_           = Eigen::Vector3d(Ixx, Iyy, Izz).asDiagonal();   // 惯性矩阵

  kf_ = 8.98132e-9;                            //螺旋桨推力系数
  // km_ = 2.5e-9; // from Nate
  // km = (Cq/Ct)*Dia*kf
  // Cq/Ct for 8 inch props from UIUC prop db ~ 0.07
  km_ = 0.07 * (3 * prop_radius_) * kf_;            //螺旋桨力矩系数，用于计算螺旋桨产生的力矩

  arm_length_          = 0.26;             // 螺旋桨臂长
  motor_time_constant_ = 1.0 / 30;         // 电机时间常数
  min_rpm_             = 1200;             // 电机最小转速
  max_rpm_             = 35000;            // 电机最大转速

  state_.x = Eigen::Vector3d::Zero();        //初始化
  // state_.x << 40.0, -60.0, 10.0;
  state_.v         = Eigen::Vector3d::Zero();
  state_.R         = Eigen::Matrix3d::Identity();
  state_.omega     = Eigen::Vector3d::Zero();
  state_.motor_rpm = Eigen::Array4d::Zero();

  external_force_.setZero();
  external_moment_.setZero();
  acc_.setZero();

  updateInternalState();

  input_ = Eigen::Array4d::Zero();
}


void Quadrotor::updateInternalState(void)    //在内部进行状态存储和传递的变量
{
  for (int i = 0; i < 3; i++)
  {
    internal_state_[0 + i]  = state_.x(i);
    internal_state_[3 + i]  = state_.v(i);
    internal_state_[6 + i]  = state_.R(i, 0);
    internal_state_[9 + i]  = state_.R(i, 1);
    internal_state_[12 + i] = state_.R(i, 2);
    internal_state_[15 + i] = state_.omega(i);
  }

  internal_state_[18] = state_.motor_rpm(0);
  internal_state_[19] = state_.motor_rpm(1);
  internal_state_[20] = state_.motor_rpm(2);
  internal_state_[21] = state_.motor_rpm(3);
}

void Quadrotor::step(double dt) 
{
  /*step函数主要用于更新四旋翼飞行器的状态。它基于数值积分方法，根据当前状态和物理模型，
  在给定的时间步长dt内计算并更新飞行器的状态。这使得四旋翼飞行器的模拟能够随着时间逐步推进，
  模拟其在实际环境中的动态行为。*/

  auto save = internal_state_;

  if (!std::isfinite(dt) || dt <= 0.0)
    throw std::invalid_argument("dynamics step must be finite and positive");
  // Resolve the <=583.4 Hz rotor ripple at >=4 kHz, splitting at command arrivals.
  double elapsed = 0.0;
  while (elapsed < dt - 1e-12) {
    applyDueInputs(sim_time_ + elapsed);
    double end = std::min(dt, elapsed + 0.00025);
    if (!input_history_.empty())
      end = std::min(end, input_history_.front().first - sim_time_);
    if (end <= elapsed + 1e-12) {
      applyDueInputs(sim_time_ + elapsed + 1e-12);
      continue;
    }
    odeint::integrate(boost::ref(*this), internal_state_, elapsed, end, end - elapsed);
    elapsed = end;
  }
  //调用下面的void Quadrotor::operator()(const Quadrotor::InternalState& x,Quadrotor::InternalState& dxdt, const double /* t */)数值积分操作
  //所以你要修改的地方其实就是operator函数

  for (unsigned i = 0; i < internal_state_.size(); ++i)     //异常处理
  {
    if (std::isnan(internal_state_[i]))
    {
      std::cout << "dump " << i << " << pos ";
      for (unsigned j = 0; j < internal_state_.size(); ++j)
      {
        std::cout << save[j] << " ";
      }
      std::cout << std::endl;
      internal_state_ = save;
      break;
    }
  }

  for (int i = 0; i < 3; i++)
  {
    state_.x(i) = internal_state_[0 + i];
    state_.v(i) = internal_state_[3 + i];
    state_.R(i, 0) = internal_state_[6 + i];
    state_.R(i, 1) = internal_state_[9 + i];
    state_.R(i, 2) = internal_state_[12 + i];
    state_.omega(i) = internal_state_[15 + i];
  }
  state_.motor_rpm(0) = internal_state_[18];
  state_.motor_rpm(1) = internal_state_[19];
  state_.motor_rpm(2) = internal_state_[20];
  state_.motor_rpm(3) = internal_state_[21];

  // Re-orthonormalize R (polar decomposition)
  Eigen::LLT<Eigen::Matrix3d> llt(state_.R.transpose() * state_.R);
  Eigen::Matrix3d             P = llt.matrixL();
  Eigen::Matrix3d             R = state_.R * P.inverse();
  state_.R                      = R;

  // 不要撞到地面上
  if (state_.x(2) < 0.0 && state_.v(2) < 0)   
  {
    state_.x(2) = 0;
    state_.v(2) = 0;
  }
  updateInternalState();
  sim_time_ += dt;
  applyDueInputs(sim_time_);
}

void Quadrotor::operator()(const Quadrotor::InternalState& x,
                      Quadrotor::InternalState& dxdt, const double t)
{
  State cur_state;
  for (int i = 0; i < 3; i++)    //状态提取
  {
    cur_state.x(i) = x[0 + i];
    cur_state.v(i) = x[3 + i];
    cur_state.R(i, 0) = x[6 + i];
    cur_state.R(i, 1) = x[9 + i];
    cur_state.R(i, 2) = x[12 + i];
    cur_state.omega(i) = x[15 + i];
  }
  for (int i = 0; i < 4; i++)
  {
    cur_state.motor_rpm(i) = x[18 + i];
  }


  // 姿态矩阵处理（重新正交化）
  Eigen::LLT<Eigen::Matrix3d> llt(cur_state.R.transpose() * cur_state.R);
  Eigen::Matrix3d             P = llt.matrixL();
  Eigen::Matrix3d             R = cur_state.R * P.inverse();

  //中间变量定义和计算,定义了一系列用于后续计算的中间变量。
  Eigen::Vector3d x_dot, v_dot, omega_dot;  //分别用于存储位置、速度和角速度的导数
  Eigen::Matrix3d R_dot;                    //用于存储姿态矩阵的导数
  Eigen::Array4d  motor_rpm_dot;            //用于存储电机转速的导数
  Eigen::Vector3d vnorm;                    //用于存储速度的单位向量
  Eigen::Matrix3d omega_vee(Eigen::Matrix3d::Zero());    //角速度的反对称矩阵

  omega_vee(2, 1) = cur_state.omega(0);   //角速度的反对称矩阵
  omega_vee(1, 2) = -cur_state.omega(0);
  omega_vee(0, 2) = cur_state.omega(1);
  omega_vee(2, 0) = -cur_state.omega(1);
  omega_vee(1, 0) = cur_state.omega(2);
  omega_vee(0, 1) = -cur_state.omega(2);

  // 桨频噪声：每个电机按自身转速叠加一次转频的推力/力矩波动。
  const double t_abs = sim_time_ + t;
  Eigen::Array4d rotor_thrust;
  Eigen::Array4d rotor_moment;
  for (int i = 0; i < 4; ++i)
  {
    const double rpm = cur_state.motor_rpm(i);
    const double ripple = 1.0; // Physical ripple is included in the diagnostic sum below.
    rotor_thrust(i) = kf_ * rpm * rpm * ripple;
    rotor_moment(i) = km_ * rpm * rpm * ripple;
  }

  double thrust = rotor_thrust.sum();
  Eigen::Vector3d moments;
  moments(0) = (rotor_thrust(2) - rotor_thrust(3)) * arm_length_;
  moments(1) = (rotor_thrust(1) - rotor_thrust(0)) * arm_length_;
  moments(2) = rotor_moment(0) + rotor_moment(1) - rotor_moment(2) - rotor_moment(3);

  const auto injected=disturbances(x,t_abs);
  thrust+=injected(1)+injected(2)+injected(3)+injected(7);
  moments(0)+=injected(1)*quadrotorParam.modal_moment_amp[0]/quadrotorParam.modal_force_amp[0]+injected(4)+injected(8);
  moments(1)+=injected(2)*quadrotorParam.modal_moment_amp[1]/quadrotorParam.modal_force_amp[1]+injected(5)+injected(9);
  moments(2)+=injected(6);

  double resistance = 0.1 *                                        // C
                      3.14159265 * (arm_length_) * (arm_length_) * // S
                      cur_state.v.norm() * cur_state.v.norm();


  vnorm = cur_state.v;
  if (vnorm.norm() != 0)
  {
    vnorm.normalize();
  }

  x_dot = cur_state.v;
  v_dot = Eigen::Vector3d(0, 0, -g_) +
          (thrust * R.col(2) + external_force_ - resistance * vnorm) / mass_;

  acc_ = v_dot;

  R_dot = R * omega_vee;
  omega_dot = J_.inverse() * (moments - cur_state.omega.cross(J_ * cur_state.omega) +
                              external_moment_);

  if (rigid_body_evaluator_) {
    const RigidBodyInput input{mass_,g_,thrust,R,J_,cur_state.v,cur_state.omega,
                               external_force_,resistance*vnorm,moments,external_moment_};
    rigid_body_evaluator_(input,v_dot,omega_dot);
    if (!v_dot.allFinite() || !omega_dot.allFinite())
      throw std::runtime_error("Student rigid-body calculation returned nonfinite derivatives");
    acc_=v_dot;
  }

  motor_rpm_dot = (input_ - cur_state.motor_rpm) / motor_time_constant_;

  for (int i = 0; i < 3; i++)
  {
    dxdt[0 + i]  = x_dot(i);
    dxdt[3 + i]  = v_dot(i);
    dxdt[6 + i]  = R_dot(i, 0);
    dxdt[9 + i]  = R_dot(i, 1);
    dxdt[12 + i] = R_dot(i, 2);
    dxdt[15 + i] = omega_dot(i);
  }
  for (int i = 0; i < 4; i++)
  {
    dxdt[18 + i] = motor_rpm_dot(i);
    dxdt[22 + i] = 2.0 * kPi * cur_state.motor_rpm(i) / 60.0;
  }
  for (unsigned i = 0; i < dxdt.size(); ++i)
  {
    if (std::isnan(dxdt[i]))
    {
      dxdt[i] = 0;
      //      std::cout << "nan apply to 0 for " << i << std::endl;
    }
  }
}

void Quadrotor::setInput(double u1, double u2, double u3, double u4)  //用于设置四旋翼飞行器的输入
{
  Eigen::Array4d requested(u1, u2, u3, u4);
  for (int i = 0; i < 4; i++)
  {
    if (!std::isfinite(requested(i)))
      throw std::invalid_argument("non-finite motor command");
    requested(i) = std::min(max_rpm_, std::max(min_rpm_, requested(i)));
  }
  if (motor_command_delay_ == 0.0) input_ = requested;
  else input_history_.emplace_back(sim_time_ + motor_command_delay_, requested);
}

void Quadrotor::applyDueInputs(double time) {
  while (!input_history_.empty() && input_history_.front().first <= time + 1e-12) {
    input_ = input_history_.front().second;
    input_history_.pop_front();
  }
}

void Quadrotor::setCourseChallenge(bool enabled) {
  setCourseProfile(enabled ? "challenge" : "baseline");
}

void Quadrotor::setCourseProfile(const std::string& name) {
  if (sim_time_!=0 || !input_history_.empty())
    throw std::logic_error("configure profile before stepping or sending inputs");
  if (name!="clean" && name!="modal10" && name!="modal30" && name!="propeller" &&
      name!="delay" && name!="varying" && name!="baseline" && name!="challenge" &&
      name!="baseline_delay" && name!="baseline_varying")
    throw std::invalid_argument("unknown teacher model profile: "+name);
  bool combined=name=="baseline" || name=="challenge" ||
                name=="baseline_delay" || name=="baseline_varying";
  modal_enabled_[0]=combined || name=="modal10";
  modal_enabled_[1]=combined || name=="modal30";
  prop_enabled_=combined || name=="propeller";
  time_varying_noise_=name=="challenge" || name=="varying" || name=="baseline_varying";
  motor_command_delay_=(name=="challenge" || name=="delay" || name=="baseline_delay") ? quadrotorParam.motor_command_delay_s : 0;
}

Eigen::Matrix<double,18,1> Quadrotor::disturbances(const InternalState& x,double t) const {
  Eigen::Matrix<double,18,1> d=Eigen::Matrix<double,18,1>::Zero();d(0)=t;
  for (int m=0;m<2;++m)
    if (modal_enabled_[m]) d(1+m)=quadrotorParam.modal_force_amp[m]*
      std::sin(2*kPi*quadrotorParam.modal_freq_hz[m]*t+quadrotorParam.modal_phase[m]);
  Eigen::Array4d force,moment;
  for (int i=0;i<4;++i) {
    double ripple=prop_enabled_ ? quadrotorParam.prop_noise_ratio*std::sin(x[22+i]+quadrotorParam.prop_phase[i]) : 0;
    force(i)=kf_*x[18+i]*x[18+i]*ripple; moment(i)=km_*x[18+i]*x[18+i]*ripple;
    d(10+i)=x[18+i];d(14+i)=x[22+i];
  }
  d(3)=force.sum();d(4)=(force(2)-force(3))*arm_length_;
  d(5)=(force(1)-force(0))*arm_length_;d(6)=moment(0)+moment(1)-moment(2)-moment(3);
  if (time_varying_noise_) {
    double phase=2*kPi*quadrotorParam.varying_frequency_center_hz*t-
        quadrotorParam.varying_frequency_span_hz*quadrotorParam.varying_period_s*
        std::sin(2*kPi*t/quadrotorParam.varying_period_s)+.7;
    d(7)=quadrotorParam.varying_force_amp_N*std::sin(phase);
    d(8)=quadrotorParam.varying_moment_amp_Nm*std::sin(phase);
    d(9)=quadrotorParam.varying_moment_amp_Nm*std::cos(phase);
  }
  return d;
}
Eigen::Matrix<double,18,1> Quadrotor::getDisturbanceSample() const {
  return disturbances(internal_state_,sim_time_);
}

double Quadrotor::getMotorCommandDelay() const { return motor_command_delay_; }
void Quadrotor::initializeMotorRPM(double rpm) {
  if (sim_time_ != 0.0 || !input_history_.empty() || !std::isfinite(rpm) || rpm<min_rpm_ || rpm>max_rpm_)
    throw std::invalid_argument("initialize valid steady motor RPM before commands and stepping");
  state_.motor_rpm.setConstant(rpm);
  input_.setConstant(rpm);
  updateInternalState();
}
double Quadrotor::getSimulationTime() const { return sim_time_; }
const Eigen::Array4d& Quadrotor::getAppliedMotorInput() const { return input_; }
double Quadrotor::getTimeVaryingFrequency(double time) const {
  return quadrotorParam.varying_frequency_center_hz - quadrotorParam.varying_frequency_span_hz *
         std::cos(2.0 * kPi * time / quadrotorParam.varying_period_s);
}

const Quadrotor::State& Quadrotor::getState(void) const
{
  return state_;
}

void Quadrotor::setState(const Quadrotor::State& state)    //用于获取四旋翼飞行器当前的外部可观察状态
{
  state_.x         = state.x;
  state_.v         = state.v;
  state_.R         = state.R;
  state_.omega     = state.omega;
  state_.motor_rpm = state.motor_rpm;

  updateInternalState();
}

void Quadrotor::setStatePos(const Eigen::Vector3d& Pos)   //设置四旋翼飞行器的位置状态
{
  state_.x = Pos;

  updateInternalState();
}

double Quadrotor::getMass(void) const   //获取四旋翼飞行器的质量
{
  return mass_;
}

void Quadrotor::setMass(double mass)   //设置四旋翼飞行器的质量
{
  mass_ = mass;
}

double Quadrotor::getGravity(void) const   //获取四旋翼飞行器所处环境的重力加速度
{
  return g_;
}


void Quadrotor::setGravity(double g)   //用于设置四旋翼飞行器所处环境的重力加速度
{
  g_ = g;
}

const Eigen::Matrix3d& Quadrotor::getInertia(void) const   //用于获取四旋翼飞行器的惯性矩阵
{
  return J_;
}

void Quadrotor::setInertia(const Eigen::Matrix3d& inertia)   //设置四旋翼飞行器的惯性矩阵
{
  if (inertia != inertia.transpose())
  {
    std::cerr << "Inertia matrix not symmetric, not setting" << std::endl;
    return;
  }
  J_ = inertia;
}

double Quadrotor::getArmLength(void) const   //用于获取四旋翼飞行器的螺旋桨臂长
{
  return arm_length_;
}


void Quadrotor::setArmLength(double d)    //用于设置四旋翼飞行器的螺旋桨臂长
{
  if (d <= 0)
  {
    std::cerr << "Arm length <= 0, not setting" << std::endl;
    return;
  }

  arm_length_ = d;
}

double Quadrotor::getPropRadius(void) const   //设置四旋翼飞行器的螺旋桨半径
{
  return prop_radius_;
}

void Quadrotor::setPropRadius(double r)    //用于获取四旋翼飞行器的螺旋桨半径
{
  if (r <= 0)
  {
    std::cerr << "Prop radius <= 0, not setting" << std::endl;
    return;
  }
  prop_radius_ = r;
}

double Quadrotor::getPropellerThrustCoefficient(void) const   //用于获取四旋翼飞行器的螺旋桨推力系数
{
  return kf_;
}


void Quadrotor::setPropellerThrustCoefficient(double kf)   //用于设置四旋翼飞行器的螺旋桨推力系数
{
  if (kf <= 0)
  {
    std::cerr << "Thrust coefficient <= 0, not setting" << std::endl;
    return;
  }

  kf_ = kf;
}

double Quadrotor::getPropellerMomentCoefficient(void) const    //获取四旋翼飞行器的螺旋桨力矩系数
{
  return km_;
}


void Quadrotor::setPropellerMomentCoefficient(double km)   //设置四旋翼飞行器的螺旋桨力矩系数
{
  if (km <= 0)
  {
    std::cerr << "Moment coefficient <= 0, not setting" << std::endl;
    return;
  }

  km_ = km;
}

double Quadrotor::getMotorTimeConstant(void) const    //获取四旋翼飞行器的电机时间常数
{
  return motor_time_constant_;
}

void Quadrotor::setMotorTimeConstant(double k)    //用于设置四旋翼飞行器的电机时间常数
{
  if (k <= 0)
  {
    std::cerr << "Motor time constant <= 0, not setting" << std::endl;
    return;
  }

  motor_time_constant_ = k;
}

const Eigen::Vector3d& Quadrotor::getExternalForce(void) const    //用于获取四旋翼飞行器所受的外部力
{
  return external_force_;
}


void Quadrotor::setExternalForce(const Eigen::Vector3d& force)   //用于设置四旋翼飞行器所受的外部力
{
  external_force_ = force;
}

const Eigen::Vector3d& Quadrotor::getExternalMoment(void) const    //用于获取四旋翼飞行器所受的外部力矩
{
  return external_moment_;
}

void Quadrotor::setExternalMoment(const Eigen::Vector3d& moment)   //用于设置四旋翼飞行器所受的外部力矩
{
  external_moment_ = moment;
}

double Quadrotor::getMaxRPM(void) const     //用于获取四旋翼飞行器电机的最大转速
{
  return max_rpm_;
}

void Quadrotor::setMaxRPM(double max_rpm)   
{
  if (max_rpm <= 0)
  {
    std::cerr << "Max rpm <= 0, not setting" << std::endl;
    return;
  }
  max_rpm_ = max_rpm;
}

double Quadrotor::getMinRPM(void) const  //用于获取四旋翼飞行器电机的最小转速
{
  return min_rpm_;
}

void Quadrotor::setMinRPM(double min_rpm)
{
  if (min_rpm < 0)
  {
    std::cerr << "Min rpm < 0, not setting" << std::endl;
    return;
  }
  min_rpm_ = min_rpm;
}



Eigen::Vector3d Quadrotor::getAcc() const
{
  return acc_;
}

}
