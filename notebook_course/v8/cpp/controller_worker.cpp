#include <iostream>
#include <iomanip>
#include <string>
#include <sstream>
#include <cmath>
#include "course_api.h"
#include "controller.h"

template<class Vector>
bool read_vector(std::istream& stream, Vector& v) {
  for (int i=0; i<v.size(); ++i)
    if (!(stream >> v[i]) || !std::isfinite(v[i])) return false;
  return true;
}

int main() {
  std::cout << std::setprecision(17);
  mrpc_student::Controller controller;
  std::string line;
  try {
    controller.reset();
    std::cout << "READY 2\n" << std::flush;
    while (std::getline(std::cin, line)) {
      std::istringstream input(line);
      std::string operation, trailing;
      unsigned long long sequence;
      mrpc_v8::Context c;
      if (!(input >> operation >> sequence >> c.time >> c.dt) || operation!="U2" ||
          !std::isfinite(c.time) || !std::isfinite(c.dt) || c.dt<0 || c.dt>0.2 ||
          !read_vector(input,c.position) || !read_vector(input,c.velocity) ||
          !read_vector(input,c.quaternion_xyzw) || !read_vector(input,c.angular_velocity) ||
          !read_vector(input,c.reference_position) || !read_vector(input,c.reference_velocity) ||
          !read_vector(input,c.reference_acceleration) ||
          !(input >> c.reference_yaw >> c.reference_yaw_rate >> c.mass >> c.gravity) ||
          !std::isfinite(c.reference_yaw) || !std::isfinite(c.reference_yaw_rate) ||
          !std::isfinite(c.mass) || c.mass<=0 || !std::isfinite(c.gravity) || c.gravity<=0 ||
          !read_vector(input,c.inertia_diagonal) || (c.inertia_diagonal.array()<=0).any() ||
          !read_vector(input,c.kp) || !read_vector(input,c.kd) ||
          !read_vector(input,c.kR) || !read_vector(input,c.kOmega) || (input >> trailing)) {
        std::cerr << "invalid controller request\n"; return 2;
      }
      const mrpc_v8::Command command = controller.update(c);
      if (!command.force_world.cast<float>().allFinite() ||
          !command.moment_body.cast<float>().allFinite() ||
          !command.orientation_xyzw.allFinite() ||
          std::abs(command.orientation_xyzw.norm()-1.0)>1e-6) {
        std::cerr << "invalid force, moment or unit quaternion\n"; return 3;
      }
      std::cout << "C2 " << sequence;
      for (int i=0;i<3;++i) std::cout << ' ' << command.force_world[i];
      for (int i=0;i<4;++i) std::cout << ' ' << command.orientation_xyzw[i];
      for (int i=0;i<3;++i) std::cout << ' ' << command.moment_body[i];
      std::cout << '\n' << std::flush;
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n'; return 4;
  }
  return 0;
}
