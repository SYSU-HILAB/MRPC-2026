#include "course_api.h"
#include "controller.h"
#include <iostream>
#include <iomanip>
int main() {
  std::cout << std::setprecision(17);
  mrpc_v8::Context c;
  c.position=Eigen::Vector3d(.1,-.2,.3);
  c.velocity=Eigen::Vector3d(-.3,.2,-.1);
  c.quaternion_xyzw=Eigen::Vector4d(0,0,0,1);
  c.angular_velocity.setZero();
  // 与控制器类内增益故意不同。位置与速度环应使用 Controller::kp、kd，而不是这里的 Context 增益。
  c.kp=Eigen::Vector3d(2,3,4); c.kd=Eigen::Vector3d(.5,1,1.5);
  c.kR=Eigen::Vector3d(.12,.1307317073,.2185365854);
  c.kOmega=Eigen::Vector3d(.045,.0490243902,.0819512195);
  const Eigen::Vector3d ep(.2,-.1,.3), ev(-.4,.3,-.2), ar(.3,-.2,.1);
  for(int i=0;i<5;++i) {
    mrpc_student::Controller controller; controller.reset();
    c.reference_position=c.position; c.reference_velocity=c.velocity;
    c.reference_acceleration.setZero();
    if(i==1 || i==4)c.reference_position+=ep;
    if(i==2 || i==4)c.reference_velocity+=ev;
    if(i==3 || i==4)c.reference_acceleration=ar;
    const Eigen::Vector3d a=controller.outer_acceleration(c);
    std::cout << a.transpose() << '\n';
  }
}
