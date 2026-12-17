#include <fstream>
#include <iomanip>
#include <chrono>
#include <Eigen/Geometry>
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/SO3Command.h>
#include <dynamics/Quadrotor.h>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <rosgraph_msgs/Clock.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Bool.h>
#include <uav_utils/geometry_utils.h>

typedef struct _Control
{
  double rpm[4];
} Control;

typedef struct _Command
{
  float force[3];
  float qx, qy, qz, qw;
  float moment[3];
  float kR[3];
  float kOm[3];
  float corrections[3];
  float current_yaw;
  bool  use_external_yaw;
} Command;

typedef struct _Disturbance
{
  Eigen::Vector3d f;
  Eigen::Vector3d m;
} Disturbance;

static Command     command;
static Disturbance disturbance;
static bool assessment_lockstep = false;
static bool assessment_acknowledged = false;
static ros::Time assessment_expected_stamp;
static bool debug_pause_requested = false;

static void debug_pause_callback(const std_msgs::Bool::ConstPtr& request)
{
  // A completed GUI experiment stays paused until normal ROS shutdown. The
  // controller worker may already be closed, so false must not resume physics.
  if (request->data) debug_pause_requested = true;
}

void stateToOdomMsg(const QuadrotorSimulator::Quadrotor::State& state,
                    nav_msgs::Odometry&                         odom);
void quadToImuMsg(const QuadrotorSimulator::Quadrotor& quad,
                  sensor_msgs::Imu&                    imu);

static Control
getControl(const QuadrotorSimulator::Quadrotor& quad, const Command& cmd)  //据四旋翼飞行器的当前状态和接收到的控制指令，计算出应该设置给四旋翼飞行器四个电机的转速值  
{
  const double _kf = quad.getPropellerThrustCoefficient();
  const double _km = quad.getPropellerMomentCoefficient();
  const double kf  = _kf - cmd.corrections[0];
  const double km  = _km / _kf * kf;

  const double d = quad.getArmLength();
  const QuadrotorSimulator::Quadrotor::State state = quad.getState();

  // Rotation, may use external yaw
  Eigen::Vector3d _ypr = uav_utils::R_to_ypr(state.R);
  Eigen::Vector3d ypr  = _ypr;
  if (cmd.use_external_yaw)
    ypr[0] = cmd.current_yaw;
  Eigen::Matrix3d R;
  R = Eigen::AngleAxisd(ypr[0], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(ypr[1], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(ypr[2], Eigen::Vector3d::UnitX());
  float R11 = R(0, 0);
  float R12 = R(0, 1);
  float R13 = R(0, 2);
  float R21 = R(1, 0);
  float R22 = R(1, 1);
  float R23 = R(1, 2);
  float R31 = R(2, 0);
  float R32 = R(2, 1);
  float R33 = R(2, 2);

  float Rd11 =
    cmd.qw * cmd.qw + cmd.qx * cmd.qx - cmd.qy * cmd.qy - cmd.qz * cmd.qz;
  float Rd12 = 2 * (cmd.qx * cmd.qy - cmd.qw * cmd.qz);
  float Rd13 = 2 * (cmd.qx * cmd.qz + cmd.qw * cmd.qy);
  float Rd21 = 2 * (cmd.qx * cmd.qy + cmd.qw * cmd.qz);
  float Rd22 =
    cmd.qw * cmd.qw - cmd.qx * cmd.qx + cmd.qy * cmd.qy - cmd.qz * cmd.qz;
  float Rd23 = 2 * (cmd.qy * cmd.qz - cmd.qw * cmd.qx);
  float Rd31 = 2 * (cmd.qx * cmd.qz - cmd.qw * cmd.qy);
  float Rd32 = 2 * (cmd.qy * cmd.qz + cmd.qw * cmd.qx);
  float Rd33 =
    cmd.qw * cmd.qw - cmd.qx * cmd.qx - cmd.qy * cmd.qy + cmd.qz * cmd.qz;

  float Psi = 0.5f * (3.0f - (Rd11 * R11 + Rd21 * R21 + Rd31 * R31 +
                              Rd12 * R12 + Rd22 * R22 + Rd32 * R32 +
                              Rd13 * R13 + Rd23 * R23 + Rd33 * R33));

  float force = 0;
  if (Psi < 1.0f) // Position control stability guaranteed only when Psi < 1
    force = cmd.force[0] * R13 + cmd.force[1] * R23 + cmd.force[2] * R33;

  // Attitude and rate loops run in so3_control and publish body moments.
  const float M1 = cmd.moment[0];
  const float M2 = cmd.moment[1];
  const float M3 = cmd.moment[2];

  float w_sq[4];
  w_sq[0] = force / (4 * kf) - M2 / (2 * d * kf) + M3 / (4 * km);
  w_sq[1] = force / (4 * kf) + M2 / (2 * d * kf) + M3 / (4 * km);
  w_sq[2] = force / (4 * kf) + M1 / (2 * d * kf) - M3 / (4 * km);
  w_sq[3] = force / (4 * kf) - M1 / (2 * d * kf) - M3 / (4 * km);

  Control control;
  for (int i = 0; i < 4; i++)
  {
    if (w_sq[i] < 0)
      w_sq[i] = 0;

    control.rpm[i] = sqrtf(w_sq[i]);
  }
  return control;
}

static void
cmd_callback(const quadrotor_msgs::SO3Command::ConstPtr& cmd)   //控制指令回调函数
{
  if (assessment_lockstep && cmd->header.stamp != assessment_expected_stamp) return;
  command.force[0]         = cmd->force.x;
  command.force[1]         = cmd->force.y;
  command.force[2]         = cmd->force.z;
  command.qx               = cmd->orientation.x;
  command.qy               = cmd->orientation.y;
  command.qz               = cmd->orientation.z;
  command.qw               = cmd->orientation.w;
  command.moment[0]        = cmd->moment.x;
  command.moment[1]        = cmd->moment.y;
  command.moment[2]        = cmd->moment.z;
  command.kR[0]            = cmd->kR[0];
  command.kR[1]            = cmd->kR[1];
  command.kR[2]            = cmd->kR[2];
  command.kOm[0]           = cmd->kOm[0];
  command.kOm[1]           = cmd->kOm[1];
  command.kOm[2]           = cmd->kOm[2];
  command.corrections[0]   = cmd->aux.kf_correction;
  command.corrections[1]   = cmd->aux.angle_corrections[0];
  command.corrections[2]   = cmd->aux.angle_corrections[1];
  command.current_yaw      = cmd->aux.current_yaw;
  command.use_external_yaw = cmd->aux.use_external_yaw;
  if (assessment_lockstep) assessment_acknowledged = true;
}

static void
force_disturbance_callback(const geometry_msgs::Vector3::ConstPtr& f)
{
  disturbance.f(0) = f->x;
  disturbance.f(1) = f->y;
  disturbance.f(2) = f->z;
}

static void
moment_disturbance_callback(const geometry_msgs::Vector3::ConstPtr& m)
{
  disturbance.m(0) = m->x;
  disturbance.m(1) = m->y;
  disturbance.m(2) = m->z;
}

int
main(int argc, char** argv)
{
  ros::init(argc, argv, "quadrotor_simulator_so3");

  ros::NodeHandle n("~");
  n.param("assessment_lockstep",assessment_lockstep,false);
  bool debug_physics_pause_enabled = false;
  n.param("debug_physics_pause_enabled",debug_physics_pause_enabled,false);
  ros::Subscriber debug_pause_sub;
  ros::Publisher debug_paused_pub;
  if (debug_physics_pause_enabled) {
    debug_pause_sub=n.subscribe("debug_pause",1,&debug_pause_callback,
                                ros::TransportHints().tcpNoDelay());
    debug_paused_pub=n.advertise<std_msgs::Bool>("debug_paused",1,true);
    std_msgs::Bool initial; initial.data=false; debug_paused_pub.publish(initial);
  }

  // Latching only in lockstep prevents startup deadlock when subscribers are
  // still connecting while the first state is awaiting acknowledgement.
  ros::Publisher  odom_pub = n.advertise<nav_msgs::Odometry>("odom", 100, assessment_lockstep);
  ros::Publisher  imu_pub  = n.advertise<sensor_msgs::Imu>("imu", 10);
  ros::Subscriber cmd_sub =
    n.subscribe("cmd", 100, &cmd_callback, ros::TransportHints().tcpNoDelay());
  ros::Subscriber f_sub =
    n.subscribe("force_disturbance", 100, &force_disturbance_callback,
                ros::TransportHints().tcpNoDelay());    //外部干扰力回调函数
  ros::Subscriber m_sub =
    n.subscribe("moment_disturbance", 100, &moment_disturbance_callback,
                ros::TransportHints().tcpNoDelay());  //外部干扰力矩回调函数

  QuadrotorSimulator::Quadrotor quad;
  std::string model_profile;
  n.param("model_profile", model_profile, std::string("baseline"));
  try { quad.setCourseProfile(model_profile); }
  catch (const std::exception& error) { ROS_FATAL_STREAM(error.what()); return 2; }
  // Formal scoring reads internal states from this teacher-owned file. ROS
  // odometry is for control and visualization, not the authority for grading.
  std::string truth_log;
  n.param<std::string>("truth_log",truth_log,"");
  std::ofstream truth;
  if (!truth_log.empty()) {
    truth.open(truth_log);
    if (!truth) { ROS_FATAL("Cannot open internal truth log"); return 2; }
    truth << "t,x,y,z,vx,vy,vz,qx,qy,qz,qw,wx,wy,wz\n" << std::setprecision(17);
  }
  std::string disturbance_log;
  n.param<std::string>("disturbance_log",disturbance_log,"");
  std::ofstream diagnostics;
  if (!disturbance_log.empty()) {
    diagnostics.open(disturbance_log);
    if (!diagnostics) { ROS_FATAL("Cannot open disturbance log"); return 2; }
    diagnostics << "t,modal10_N,modal30_N,prop_N,prop_Mx_Nm,prop_My_Nm,prop_Mz_Nm,varying_N,varying_Mx_Nm,varying_My_Nm,rpm0,rpm1,rpm2,rpm3,phase0_rad,phase1_rad,phase2_rad,phase3_rad\n";
    diagnostics << std::setprecision(16);
  }
  bool use_sim_time = false;
  ros::param::param("/use_sim_time", use_sim_time, false);
  if (assessment_lockstep && !use_sim_time) { ROS_FATAL("Lockstep requires /use_sim_time"); return 2; }
  ros::Publisher clock_pub;
  if (use_sim_time) clock_pub = n.advertise<rosgraph_msgs::Clock>("/clock", 1);
  ROS_INFO("Course model: %s, motor command delay %.3f s, motor tau %.6f s",
           model_profile.c_str(), quad.getMotorCommandDelay(), quad.getMotorTimeConstant());
  double                        _init_x, _init_y, _init_z;
  n.param("simulator/init_state_x", _init_x, 0.0);
  n.param("simulator/init_state_y", _init_y, 0.0);
  n.param("simulator/init_state_z", _init_z, 1.0);

  Eigen::Vector3d position = Eigen::Vector3d(_init_x, _init_y, _init_z);
  quad.setStatePos(position);
  // The course starts in the air, already hovering. Starting with stopped
  // rotors made the vehicle fall while ROS subscribers were still connecting.
  const double hover_rpm = std::sqrt(quad.getMass()*quad.getGravity() /
                                      (4.0*quad.getPropellerThrustCoefficient()));
  quad.initializeMotorRPM(hover_rpm);
  command.force[2] = quad.getMass()*quad.getGravity();
  command.qw = 1.0;
  n.setParam("simulator/initial_motor_rpm", hover_rpm);

  double simulation_rate;
  n.param("rate/simulation", simulation_rate, 1000.0);
  ROS_ASSERT(simulation_rate > 0);
  if (diagnostics.is_open() && simulation_rate<2000) { ROS_FATAL("Disturbance recording requires >=2000 Hz"); return 2; }

  double odom_rate;
  n.param("rate/odom", odom_rate, 100.0);
  const ros::Duration odom_pub_duration(1 / odom_rate);

  std::string quad_name;
  n.param("quadrotor_name", quad_name, std::string("quadrotor"));

  QuadrotorSimulator::Quadrotor::State state = quad.getState();

  double realtime_factor; n.param("realtime_factor",realtime_factor,1.0);
  if (!std::isfinite(realtime_factor) || realtime_factor<0 || realtime_factor>4 ||
      (!assessment_lockstep && realtime_factor==0)) return 2;
  ros::WallRate r(simulation_rate*(realtime_factor>0 ? realtime_factor : 1.0));
  const double dt = 1 / simulation_rate;   //单位时间

  Control control{};

  nav_msgs::Odometry odom_msg;
  odom_msg.header.frame_id = "/simulator";
  odom_msg.child_frame_id  = "/" + quad_name;

  sensor_msgs::Imu imu;
  imu.header.frame_id = "/simulator";

  /*
  command.force[0] = 0;
  command.force[1] = 0;
  command.force[2] = quad.getMass()*quad.getGravity() + 0.1;
  command.qx = 0;
  command.qy = 0;
  command.qz = 0;
  command.qw = 1;
  command.kR[0] = 2;
  command.kR[1] = 2;
  command.kR[2] = 2;
  command.kOm[0] = 0.15;
  command.kOm[1] = 0.15;
  command.kOm[2] = 0.15;
  */

  if (assessment_lockstep) {
    // The recorder subscribes before opening this barrier, so turbo execution
    // cannot run ahead of the independent reference log at startup.
    const auto started=std::chrono::steady_clock::now();
    double startup_timeout=15.0;
    n.param("assessment_startup_timeout",startup_timeout,15.0);
    bool ready=false;
    while (n.ok() && !ready) {
      ros::param::param("/mrpc_assessment_recorder_ready",ready,false);
      if (std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()>startup_timeout) {
        ROS_FATAL("Lockstep recorder startup timeout"); return 3;
      }
      ros::getGlobalCallbackQueue()->callAvailable(ros::WallDuration(0.001));
    }
  }
  bool first_control_cycle=true;
  ros::Time next_odom_pub_time = ros::Time::now();
  while (n.ok())
  {
    ros::spinOnce();

    if (debug_physics_pause_enabled && debug_pause_requested) {
      // Enter only between integrations, after any outstanding SO3 stamp has
      // been acknowledged below. Do not stop the process: XMLRPC and ROS
      // callbacks must remain available to rosnode and rqt_graph.
      if (truth.is_open()) truth.flush();
      if (diagnostics.is_open()) diagnostics.flush();
      std_msgs::Bool paused; paused.data=true; debug_paused_pub.publish(paused);
      while (n.ok()) {
        ros::getGlobalCallbackQueue()->callAvailable(ros::WallDuration(0.01));
      }
      break;
    }

    auto last = control;
    control   = getControl(quad, command);
    for (int i = 0; i < 4; ++i)
    {
      //! @bug might have nan when the input is legal
      if (std::isnan(control.rpm[i]))
        control.rpm[i] = last.rpm[i];
    }
    quad.setInput(control.rpm[0], control.rpm[1], control.rpm[2],
                  control.rpm[3]);
    quad.setExternalForce(disturbance.f);
    quad.setExternalMoment(disturbance.m);
    quad.step(dt);
    if (diagnostics.is_open()) {
      const auto sample=quad.getDisturbanceSample();
      for (int i=0;i<sample.size();++i) diagnostics << (i ? "," : "") << sample(i);
      diagnostics << "\n";
    }

    ros::Time tnow;
    if (use_sim_time) {
      tnow.fromSec(quad.getSimulationTime());
      rosgraph_msgs::Clock clock;
      clock.clock = tnow;
      clock_pub.publish(clock);
    } else {
      tnow = ros::Time::now();
    }

    if (tnow >= next_odom_pub_time)
    {
      next_odom_pub_time += odom_pub_duration;
      odom_msg.header.stamp = tnow;
      imu.header.stamp = tnow;
      state                 = quad.getState();
      if (truth.is_open()) {
        const Eigen::Quaterniond actual_q(state.R);
        truth << quad.getSimulationTime();
        for (int i=0;i<3;++i) truth << ',' << state.x[i];
        for (int i=0;i<3;++i) truth << ',' << state.v[i];
        truth << ',' << actual_q.x() << ',' << actual_q.y() << ',' << actual_q.z() << ',' << actual_q.w();
        for (int i=0;i<3;++i) truth << ',' << state.omega[i];
        truth << '\n';
        // Keep evidence recoverable if another required ROS node exits.
        truth.flush();
      }
      stateToOdomMsg(state, odom_msg);
      quadToImuMsg(quad, imu);
      if (assessment_lockstep) {
        assessment_expected_stamp=tnow;
        assessment_acknowledged=false;
      }
      odom_pub.publish(odom_msg);
      imu_pub.publish(imu);
      if (assessment_lockstep) {
        const auto started=std::chrono::steady_clock::now();
        const double timeout=first_control_cycle ? 15.0 : 2.0;
        while (n.ok() && !assessment_acknowledged) {
          ros::getGlobalCallbackQueue()->callAvailable(ros::WallDuration(0.001));
          if (std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()>timeout) {
            ROS_FATAL_STREAM("Lockstep SO3 acknowledgement timeout at t=" << tnow.toSec());
            return 3;
          }
        }
        first_control_cycle=false;
      }
    }

    if (realtime_factor>0) r.sleep();
  }

  return 0;
}

void
stateToOdomMsg(const QuadrotorSimulator::Quadrotor::State& state,
               nav_msgs::Odometry&                         odom)
{
  odom.pose.pose.position.x = state.x(0);
  odom.pose.pose.position.y = state.x(1);
  odom.pose.pose.position.z = state.x(2);

  Eigen::Quaterniond q(state.R);
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();
  odom.pose.pose.orientation.w = q.w();

  odom.twist.twist.linear.x = state.v(0);
  odom.twist.twist.linear.y = state.v(1);
  odom.twist.twist.linear.z = state.v(2);

  odom.twist.twist.angular.x = state.omega(0);
  odom.twist.twist.angular.y = state.omega(1);
  odom.twist.twist.angular.z = state.omega(2);
}

void
quadToImuMsg(const QuadrotorSimulator::Quadrotor& quad, sensor_msgs::Imu& imu)

{
  QuadrotorSimulator::Quadrotor::State state = quad.getState();
  Eigen::Quaterniond                   q(state.R);
  imu.orientation.x = q.x();
  imu.orientation.y = q.y();
  imu.orientation.z = q.z();
  imu.orientation.w = q.w();

  imu.angular_velocity.x = state.omega(0);
  imu.angular_velocity.y = state.omega(1);
  imu.angular_velocity.z = state.omega(2);

  imu.linear_acceleration.x = quad.getAcc()[0];
  imu.linear_acceleration.y = quad.getAcc()[1];
  imu.linear_acceleration.z = quad.getAcc()[2];
}
