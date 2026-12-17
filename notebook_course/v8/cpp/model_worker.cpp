#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include "dynamics/Quadrotor.h"
#include "course_api.h"
#include "dynamics.h"

using Quadrotor=QuadrotorSimulator::Quadrotor;

static mrpc_v8::RigidBodyInput convert(const Quadrotor::RigidBodyInput& s) {
  return {s.mass,s.gravity,s.thrust,s.rotation,s.inertia,s.velocity,s.angular_velocity,
          s.external_force,s.drag_force,s.moment,s.external_moment};
}

static void student(const Quadrotor::RigidBodyInput& s,Eigen::Vector3d& a,Eigen::Vector3d& alpha) {
  const auto result=mrpc_student::rigid_body(convert(s));
  a=result.acceleration;
  alpha=result.angular_acceleration;
}

static void print_state(const Quadrotor& model) {
  const auto& s=model.getState();
  const Eigen::Quaterniond q(s.R);
  std::cout << model.getSimulationTime();
  for (int i=0;i<3;++i) std::cout << ',' << s.x[i];
  for (int i=0;i<3;++i) std::cout << ',' << s.v[i];
  std::cout << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
  for (int i=0;i<3;++i) std::cout << ',' << s.omega[i];
  std::cout << '\n';
}

int main(int argc,char** argv) {
  std::cout << std::setprecision(17);
  try {
    std::string scenario="hover";
    double duration=2.0;
    for (int i=1;i<argc;++i) {
      const std::string arg=argv[i];
      if (arg=="--scenario" && i+1<argc) scenario=argv[++i];
      else if (arg=="--duration" && i+1<argc) duration=std::stod(argv[++i]);
      else throw std::invalid_argument("invalid model worker arguments");
    }
    if (scenario!="hover" && scenario!="pulse" && scenario!="probe")
      throw std::invalid_argument("scenario must be hover, pulse, or probe");
    if (!std::isfinite(duration) || duration<=0 || duration>10)
      throw std::invalid_argument("duration must be in (0,10] seconds");

    Quadrotor model;
    model.setCourseProfile("clean");
    if (scenario=="probe") {
      // Input is read from the teacher, rather than hard-coding all cases in
      // the student executable. Order: mass g thrust, R(row major), J diagonal,
      // velocity, omega, external force, drag force, moment, external moment.
      mrpc_v8::RigidBodyInput input;
      while (std::cin>>input.mass) {
        if (!(std::cin>>input.gravity>>input.thrust)) return 2;
        for (int row=0;row<3;++row) for(int col=0;col<3;++col)
          if (!(std::cin>>input.rotation(row,col))) return 2;
        input.inertia.setZero();
        for (int i=0;i<3;++i) if (!(std::cin>>input.inertia(i,i))) return 2;
        for (auto v : {&input.velocity,&input.angular_velocity,&input.external_force,
                       &input.drag_force,&input.moment,&input.external_moment})
          for (int i=0;i<3;++i) if (!(std::cin>>(*v)[i])) return 2;
        const auto result=mrpc_student::rigid_body(input);
        if (!result.acceleration.allFinite() || !result.angular_acceleration.allFinite()) return 3;
        for (int i=0;i<3;++i) std::cout << (i?" ":"") << result.acceleration[i];
        for (int i=0;i<3;++i) std::cout << ' ' << result.angular_acceleration[i];
        std::cout << '\n';
      }
      return 0;
    }
    model.setRigidBodyEvaluator(student);
    model.setStatePos(Eigen::Vector3d(0,0,2));
    const double rpm=std::sqrt(model.getMass()*model.getGravity() /
                               (4*model.getPropellerThrustCoefficient()));
    model.initializeMotorRPM(rpm);
    std::cout << "t,x,y,z,vx,vy,vz,qx,qy,qz,qw,wx,wy,wz\n";
    print_state(model);
    const double step=0.0005;
    const int count=static_cast<int>(std::ceil(duration/step));
    for (int i=0;i<count;++i) {
      const double now=model.getSimulationTime();
      model.setInput(rpm,rpm,rpm,rpm);
      // A teacher-provided brief force/moment response, not an outer-loop
      // control exercise. Rotor, drag and integration remain the original code.
      if (scenario=="pulse" && now>=0.25 && now<0.35) {
        model.setExternalForce(Eigen::Vector3d(0.3,-0.15,0.2));
        model.setExternalMoment(Eigen::Vector3d(0.002,-0.001,0.001));
      } else {
        model.setExternalForce(Eigen::Vector3d::Zero());
        model.setExternalMoment(Eigen::Vector3d::Zero());
      }
      model.step(step);
      if ((i+1)%20==0 || i+1==count) print_state(model);
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 4;
  }
  return 0;
}
