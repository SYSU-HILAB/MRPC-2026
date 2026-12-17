#include <Eigen/Geometry>
#include <nav_msgs/Odometry.h>
#include <nodelet/nodelet.h>
#include <quadrotor_msgs/Corrections.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <quadrotor_msgs/SO3Command.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <so3_control/SO3Control.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64MultiArray.h>
#include <tf/transform_datatypes.h>

class SO3ControlNodelet : public nodelet::Nodelet
{
public:
  SO3ControlNodelet()
    : position_cmd_updated_(false)
    , position_cmd_init_(false)
    , des_yaw_(0)
    , des_yaw_dot_(0)
    , current_yaw_(0)
    , enable_motors_(true)
    , // FIXME
    use_external_yaw_(false)
  {
  }

  void onInit(void);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
  void publishSO3Command(void);
  void publishSynchronizedCommand(void);
  void position_cmd_callback(
    const quadrotor_msgs::PositionCommand::ConstPtr& cmd);
  void odom_callback(const nav_msgs::Odometry::ConstPtr& odom);
  void enable_motors_callback(const std_msgs::Bool::ConstPtr& msg);
  void corrections_callback(const quadrotor_msgs::Corrections::ConstPtr& msg);
  void imu_callback(const sensor_msgs::Imu& imu);

  SO3Control      controller_;
  ros::Publisher  so3_command_pub_;
  ros::Publisher  bonus_diagnostic_pub_;
  bool bonus_enabled_ = false;
  bool odometry_received_ = false;
  bool assessment_lockstep_ = false;
  ros::Time odometry_stamp_, reference_stamp_, last_synchronized_stamp_;
  ros::Subscriber odom_sub_;
  ros::Subscriber position_cmd_sub_;
  ros::Subscriber enable_motors_sub_;
  ros::Subscriber corrections_sub_;
  ros::Subscriber imu_sub_;

  bool        position_cmd_updated_, position_cmd_init_;
  std::string frame_id_;

  Eigen::Vector3d des_pos_, des_vel_, des_acc_, kx_, kv_;
  double          des_yaw_, des_yaw_dot_;
  double          current_yaw_;
  bool            enable_motors_;
  bool            use_external_yaw_;
  double          kR_[3], kOm_[3], corrections_[3];
};

void
SO3ControlNodelet::publishSO3Command(void)
{
  try {
    controller_.calculateControl(des_pos_, des_vel_, des_acc_, des_yaw_,
                                 des_yaw_dot_, kx_, kv_);
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM("Controller rejected: " << error.what());
    ros::shutdown();
    return;
  }
  if (bonus_enabled_ || controller_.externalEnabled()) {
    std_msgs::Float64MultiArray diagnostic;
    diagnostic.data = {ros::Time::now().toSec(), controller_.externalEnabled() ?
                       controller_.getExternalWallMs() : controller_.getBonusCpuMs(),
                       controller_.getBonusSaturated() ? 1.0 : 0.0};
    bonus_diagnostic_pub_.publish(diagnostic);
  }
  if (!controller_.externalEnabled())
    controller_.calculateAttitudeControl(Eigen::Vector3d(kR_[0], kR_[1], kR_[2]),
                                       Eigen::Vector3d(kOm_[0], kOm_[1], kOm_[2]));

  const Eigen::Vector3d&    force       = controller_.getComputedForce();
  const Eigen::Quaterniond& orientation = controller_.getComputedOrientation();
  const Eigen::Vector3d&    moment      = controller_.getComputedMoment();

  quadrotor_msgs::SO3Command::Ptr so3_command(
    new quadrotor_msgs::SO3Command); //! @note memory leak?
  so3_command->header.stamp    = assessment_lockstep_ ? odometry_stamp_ : ros::Time::now();
  so3_command->header.frame_id = frame_id_;
  so3_command->force.x         = force(0);
  so3_command->force.y         = force(1);
  so3_command->force.z         = force(2);
  so3_command->orientation.x   = orientation.x();
  so3_command->orientation.y   = orientation.y();
  so3_command->orientation.z   = orientation.z();
  so3_command->orientation.w   = orientation.w();
  so3_command->moment.x        = moment(0);
  so3_command->moment.y        = moment(1);
  so3_command->moment.z        = moment(2);
  for (int i = 0; i < 3; i++)
  {
    so3_command->kR[i]  = kR_[i];
    so3_command->kOm[i] = kOm_[i];
  }
  so3_command->aux.current_yaw          = current_yaw_;
  so3_command->aux.kf_correction        = corrections_[0];
  so3_command->aux.angle_corrections[0] = corrections_[1];
  so3_command->aux.angle_corrections[1] = corrections_[2];
  so3_command->aux.enable_motors        = enable_motors_;
  so3_command->aux.use_external_yaw     = use_external_yaw_;
  so3_command_pub_.publish(so3_command);
}

void SO3ControlNodelet::publishSynchronizedCommand(void)
{
  // Either message may arrive first. Match simulation stamps, then acknowledge
  // this state exactly once; the original simulator holds its next step until
  // it receives this SO3Command. No student code is moved into the simulator.
  if (odometry_received_ && position_cmd_init_ &&
      reference_stamp_ == odometry_stamp_ &&
      odometry_stamp_ > last_synchronized_stamp_) {
    last_synchronized_stamp_ = odometry_stamp_;
    publishSO3Command();
  }
}

void
SO3ControlNodelet::position_cmd_callback(
  const quadrotor_msgs::PositionCommand::ConstPtr& cmd)
{
  des_pos_ = Eigen::Vector3d(cmd->position.x, cmd->position.y, cmd->position.z);
  des_vel_ = Eigen::Vector3d(cmd->velocity.x, cmd->velocity.y, cmd->velocity.z);
  des_acc_ = Eigen::Vector3d(cmd->acceleration.x, cmd->acceleration.y,
                             cmd->acceleration.z);

  // Gains are loaded once from the course configuration, not overwritten here.

  des_yaw_              = cmd->yaw;
  des_yaw_dot_          = cmd->yaw_dot;
  position_cmd_updated_ = true;
  position_cmd_init_    = true;
  reference_stamp_ = cmd->header.stamp;

  // A reference can arrive before the first odometry message at startup.
  // The external module must never receive uninitialized state vectors.
  if (assessment_lockstep_) publishSynchronizedCommand();
  else if (odometry_received_) publishSO3Command();
}

void
SO3ControlNodelet::odom_callback(const nav_msgs::Odometry::ConstPtr& odom)
{
  const Eigen::Vector3d position(odom->pose.pose.position.x,
                                 odom->pose.pose.position.y,
                                 odom->pose.pose.position.z);
  const Eigen::Vector3d velocity(odom->twist.twist.linear.x,
                                 odom->twist.twist.linear.y,
                                 odom->twist.twist.linear.z);

  current_yaw_ = tf::getYaw(odom->pose.pose.orientation);

  controller_.setPosition(position);
  controller_.setControlTime(odom->header.stamp.toSec());
  controller_.setVelocity(velocity);
  controller_.setAttitude(Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                             odom->pose.pose.orientation.x,
                                             odom->pose.pose.orientation.y,
                                             odom->pose.pose.orientation.z));
  controller_.setOmega(Eigen::Vector3d(odom->twist.twist.angular.x,
                                       odom->twist.twist.angular.y,
                                       odom->twist.twist.angular.z));
  odometry_received_ = true;
  odometry_stamp_ = odom->header.stamp;

  if (assessment_lockstep_) {
    publishSynchronizedCommand();
    return;
  }

  if (position_cmd_init_)
  {
    // We set position_cmd_updated_ = false and expect that the
    // position_cmd_callback would set it to true since typically a position_cmd
    // message would follow an odom message. If not, the position_cmd_callback
    // hasn't been called and we publish the so3 command ourselves
    // TODO: Fallback to hover if position_cmd hasn't been received for some
    // time
    if (!position_cmd_updated_)
      publishSO3Command();
    position_cmd_updated_ = false;
  }
}

void
SO3ControlNodelet::enable_motors_callback(const std_msgs::Bool::ConstPtr& msg)
{
  if (msg->data)
    ROS_INFO("Enabling motors");
  else
    ROS_INFO("Disabling motors");

  enable_motors_ = msg->data;
}

void
SO3ControlNodelet::corrections_callback(
  const quadrotor_msgs::Corrections::ConstPtr& msg)
{
  corrections_[0] = msg->kf_correction;
  corrections_[1] = msg->angle_corrections[0];
  corrections_[2] = msg->angle_corrections[1];
}

void
SO3ControlNodelet::imu_callback(const sensor_msgs::Imu& imu)
{
  const Eigen::Vector3d acc(imu.linear_acceleration.x,
                            imu.linear_acceleration.y,
                            imu.linear_acceleration.z);
  controller_.setAcc(acc);
}

void
SO3ControlNodelet::onInit(void)
{
  ros::NodeHandle n(getPrivateNodeHandle());
  n.param("assessment_lockstep",assessment_lockstep_,false);

  std::string quadrotor_name;
  n.param("quadrotor_name", quadrotor_name, std::string("quadrotor"));
  frame_id_ = "/" + quadrotor_name;

  double mass;
  n.param("mass", mass, 1.72);
  controller_.setMass(mass);
  std::string external_socket;
  int external_timeout_ms;
  n.param<std::string>("external_controller_socket",external_socket,"");
  n.param("external_timeout_ms",external_timeout_ms,100);
  controller_.setExternalController(external_socket,external_timeout_ms);
  n.param("bonus_enabled", bonus_enabled_, false);
  controller_.setBonusEnabled(bonus_enabled_);
  if (bonus_enabled_ || controller_.externalEnabled())
    bonus_diagnostic_pub_ = n.advertise<std_msgs::Float64MultiArray>("bonus_diagnostic", 10);
  double acceleration_feedback_scale;
  n.param("acceleration_feedback_scale", acceleration_feedback_scale, 1.0);
  controller_.setAccelerationFeedbackScale(acceleration_feedback_scale);
  n.param("gains/pos/x", kx_.x(), 15.7);
  n.param("gains/pos/y", kx_.y(), 8.7);
  n.param("gains/pos/z", kx_.z(), 6.0);
  n.param("gains/vel/x", kv_.x(), 6.4);
  n.param("gains/vel/y", kv_.y(), 13.4);
  n.param("gains/vel/z", kv_.z(), 4.0);

  double Ixx, Iyy, Izz;
  n.param("inertia/xx", Ixx, 6.15e-3);
  n.param("inertia/yy", Iyy, 6.70e-3);
  n.param("inertia/zz", Izz, 1.12e-2);
  controller_.setInertia(Eigen::Vector3d(Ixx, Iyy, Izz).asDiagonal());

  n.param("use_external_yaw", use_external_yaw_, true);

  n.param("gains/rot/x", kR_[0], 2.33);
  n.param("gains/rot/y", kR_[1], 2.54);
  n.param("gains/rot/z", kR_[2], 2.26);
  n.param("gains/ang/x", kOm_[0], 0.16);
  n.param("gains/ang/y", kOm_[1], 0.18);
  n.param("gains/ang/z", kOm_[2], 0.23);

  n.param("corrections/z", corrections_[0], 0.0);
  n.param("corrections/r", corrections_[1], 0.0);
  n.param("corrections/p", corrections_[2], 0.0);

  so3_command_pub_ = n.advertise<quadrotor_msgs::SO3Command>("so3_cmd", 10);

  odom_sub_ = n.subscribe("odom", 10, &SO3ControlNodelet::odom_callback, this,
                          ros::TransportHints().tcpNoDelay());
  position_cmd_sub_ =
    n.subscribe("position_cmd", 10, &SO3ControlNodelet::position_cmd_callback,
                this, ros::TransportHints().tcpNoDelay());

  enable_motors_sub_ =
    n.subscribe("motors", 2, &SO3ControlNodelet::enable_motors_callback, this,
                ros::TransportHints().tcpNoDelay());
  corrections_sub_ =
    n.subscribe("corrections", 10, &SO3ControlNodelet::corrections_callback,
                this, ros::TransportHints().tcpNoDelay());

  imu_sub_ = n.subscribe("imu", 10, &SO3ControlNodelet::imu_callback, this,
                         ros::TransportHints().tcpNoDelay());
}

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(SO3ControlNodelet, nodelet::Nodelet);
