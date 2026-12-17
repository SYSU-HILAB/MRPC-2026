#pragma once
#include <Eigen/Geometry>
#include <sys/socket.h>
#include <sys/un.h>
#include <poll.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

// Trusted transport only. Student code runs in a separate restricted process;
// no student shared object is loaded into this ROS nodelet.
class ExternalController {
public:
  ~ExternalController() { if (fd_>=0) ::close(fd_); }
  void configure(const std::string& path, int timeout_ms) {
    if (fd_>=0) { ::close(fd_); fd_=-1; }
    path_=path;
    timeout_ms_=timeout_ms;
    if (timeout_ms<1 || timeout_ms>1000) throw std::invalid_argument("invalid controller IPC timeout");
    sequence_=0; previous_time_=-1;
  }
  bool enabled() const { return !path_.empty(); }
  double lastWallMs() const { return last_ms_; }
  struct Command {
    Eigen::Vector3d force, moment;
    Eigen::Quaterniond orientation;
  };
  Command update(double time, const Eigen::Vector3d& p,
                        const Eigen::Vector3d& v, const Eigen::Matrix3d& R,
                        const Eigen::Vector3d& omega, const Eigen::Vector3d& pd,
                        const Eigen::Vector3d& vd, const Eigen::Vector3d& ad,
                        double yaw, double yaw_rate, double mass, double gravity,
                        const Eigen::Vector3d& inertia) {
    if (fd_<0) connectSocket();
    double dt=previous_time_<0 ? 0.0 : time-previous_time_;
    if (dt<0 || dt>0.2) throw std::runtime_error("controller simulation-time discontinuity");
    previous_time_=time;
    Eigen::Quaterniond q(R);
    std::ostringstream request;
    request << std::setprecision(17) << "U2 " << ++sequence_ << ' ' << time << ' ' << dt;
    append(request,p); append(request,v);
    request << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w();
    append(request,omega); append(request,pd); append(request,vd); append(request,ad);
    request << ' ' << yaw << ' ' << yaw_rate << ' ' << mass << ' ' << gravity;
    append(request,inertia);
    request << '\n';
    const auto started=std::chrono::steady_clock::now();
    const std::string text=request.str();
    size_t sent=0;
    while (sent<text.size()) {
      const ssize_t count=::send(fd_,text.data()+sent,text.size()-sent,MSG_NOSIGNAL);
      if (count<=0) throw std::runtime_error("controller IPC write failed");
      sent+=static_cast<size_t>(count);
    }
    std::string answer;
    while (answer.empty() || answer.back()!='\n') {
      const int spent=static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now()-started).count());
      const int remaining=timeout_ms_-spent;
      if (remaining<=0) throw std::runtime_error("controller IPC timeout");
      pollfd poller{fd_,POLLIN,0};
      const int ready=::poll(&poller,1,remaining);
      if (ready<0 && errno==EINTR) continue;
      if (ready<=0) throw std::runtime_error("controller IPC timeout");
      char buffer[256];
      const ssize_t count=::recv(fd_,buffer,sizeof(buffer),0);
      if (count<=0) throw std::runtime_error("controller worker closed connection");
      answer.append(buffer,static_cast<size_t>(count));
      if (answer.size()>512) throw std::runtime_error("controller response too large");
    }
    last_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    std::istringstream stream(answer);
    std::string operation,extra;
    unsigned long long sequence;
    Command command;
    Eigen::Vector4d qd;
    if (!(stream >> operation >> sequence >> command.force[0] >> command.force[1] >> command.force[2]
          >> qd[0] >> qd[1] >> qd[2] >> qd[3]
          >> command.moment[0] >> command.moment[1] >> command.moment[2]) ||
        operation!="C2" || sequence!=sequence_ || !qd.allFinite() ||
        std::abs(qd.norm()-1.0)>1e-6 || !command.force.cast<float>().allFinite() ||
        !command.moment.cast<float>().allFinite() || stream>>extra)
      throw std::runtime_error("invalid complete controller response");
    command.orientation=Eigen::Quaterniond(qd).normalized();
    return command;
  }
private:
  static void append(std::ostringstream& stream,const Eigen::Vector3d& value) {
    for (int i=0;i<3;++i) stream << ' ' << value[i];
  }
  void connectSocket() {
    sockaddr_un address{};
    address.sun_family=AF_UNIX;
    if (path_.size()>=sizeof(address.sun_path)) throw std::runtime_error("controller socket path too long");
    std::strncpy(address.sun_path,path_.c_str(),sizeof(address.sun_path)-1);
    fd_=::socket(AF_UNIX,SOCK_STREAM|SOCK_CLOEXEC,0);
    if (fd_<0 || ::connect(fd_,reinterpret_cast<sockaddr*>(&address),sizeof(address))!=0) {
      if (fd_>=0) { ::close(fd_); fd_=-1; }
      throw std::runtime_error("cannot connect to controller broker: "+path_);
    }
  }
  std::string path_;
  int fd_=-1, timeout_ms_=100;
  unsigned long long sequence_=0;
  double previous_time_=-1, last_ms_=0;
};
