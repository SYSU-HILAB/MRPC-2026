#include <algorithm>
#include <fstream>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <iostream>
#include <math.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <quadrotor_msgs/PolynomialTrajectory.h>
#include <random>
#include <ros/console.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <string>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

// Useful customized headers
#include "Astar_searcher.h"
#include "backward.hpp"
#include "trajectory_generator_waypoint.h"
#include "trajectory_guard.h"
#include <sstream>

using namespace std;
using namespace Eigen;
std::ofstream dataFiles;

TrajectoryGeneratorWaypoint *_trajGene = new TrajectoryGeneratorWaypoint();
Astarpath *_astar_path_finder = new Astarpath();

// Set the obstacle map
double _resolution, _inv_resolution, _path_resolution;
double _x_size, _y_size, _z_size;
Vector3d _map_lower, _map_upper;
int _max_x_id, _max_y_id, _max_z_id;
int demox = 0;
ros::Time start_record_time;
ros::Time finish_record_time;

// Param from launch file
double _vis_traj_width;
double _Vel, _Acc, _Jerk, _TimeScale;
int _dev_order, _min_order;

// ros related
ros::Subscriber _map_sub, _pts_sub, _odom_sub;
std::string planning_stage, input_path_file;
ros::Publisher _raw_path_pub, _waypoint_path_pub;
ros::Publisher _traj_vis_pub, _traj_before_vis_pub,_traj_pub, _path_vis_pub,_astar_path_vis_pub;

// for planning
Vector3d odom_pt, odom_vel, start_pt, target_pt, start_vel;
int _poly_num1D;
MatrixXd _polyCoeff;
VectorXd _polyTime;
double time_duration;
ros::Time time_traj_start;
bool has_odom = false;
bool has_map = false;
bool has_target = false;

// for replanning
enum STATE {
  INIT,
  WAIT_TARGET,
  GEN_NEW_TRAJ,
  EXEC_TRAJ,
  REPLAN_TRAJ,
  EMER_STOP
};
STATE exec_state;
double no_replan_thresh, replan_thresh;
ros::Timer _exec_timer;
ros::Timer _safety_timer_;
void execCallback(const ros::TimerEvent &e);
bool cracked;
int time_Count;
int target_Count;
ros::Timer _record_timer_;

// declare
void changeState(STATE new_state, string pos_call);
void printState();
void visTrajectory(MatrixXd polyCoeff, VectorXd time);
void visTrajectory_before(MatrixXd polyCoeff, VectorXd time);
void visPath(MatrixXd nodes);
void visPathA(MatrixXd nodes);
bool trajOptimization(Eigen::MatrixXd path);
void rcvOdomCallback(const nav_msgs::Odometry::ConstPtr &odom);
void rcvWaypointsCallback(const nav_msgs::Path &wp);
void rcvPointCloudCallBack(const sensor_msgs::PointCloud2 &pointcloud_map);
void trajPublish(MatrixXd polyCoeff, VectorXd time);
bool trajGeneration();
VectorXd timeAllocation(MatrixXd Path);
Vector3d getPos(double t_cur);
Vector3d getVel(double t_cur);

// change the state to the new state
void changeState(STATE new_state, string pos_call) {
  string state_str[6] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "EXEC_TRAJ",
                         "REPLAN_TRAJ","EMER_STOP"};
  int pre_s = int(exec_state);
  exec_state = new_state;
  cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " +
              state_str[int(new_state)]
       << endl;
}

void printState() {
  string state_str[6] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "EXEC_TRAJ",
                         "REPLAN_TRAJ","EMER_STOP"};
  cout << "[Clock]: state: " + state_str[int(exec_state)] << endl;
}

int recovery_attempts = 0;
ros::Time recovery_started;
void holdForRecovery() {
  quadrotor_msgs::PolynomialTrajectory abort;
  abort.action = quadrotor_msgs::PolynomialTrajectory::ACTION_ABORT;
  _traj_pub.publish(abort);
  if (++recovery_attempts > 3) {
    has_target = false;
    changeState(WAIT_TARGET, "RECOVERY_EXHAUSTED");
  } else {
    recovery_started = ros::Time::now();
    changeState(EMER_STOP, "REPLAN_FAILED_HOLD");
  }
}

void rcvOdomCallback(const nav_msgs::Odometry::ConstPtr &odom) {
  odom_pt(0) = odom->pose.pose.position.x;
  odom_pt(1) = odom->pose.pose.position.y;
  odom_pt(2) = odom->pose.pose.position.z;

  odom_vel(0) = odom->twist.twist.linear.x;
  odom_vel(1) = odom->twist.twist.linear.y;
  odom_vel(2) = odom->twist.twist.linear.z;

  has_odom = true;
}

// Control the State changes
void execCallback(const ros::TimerEvent &e) {
  static int num = 0;
  num++;
  if (num == 100) {
    printState();
    if (!has_odom)
      cout << "no odom." << endl;
    if (!has_target)
      cout << "wait for goal." << endl;
    num = 0;
  }

  switch (exec_state) {
  case INIT: {
    if (!has_odom)
      return;
    if (!has_target)
      return;
    changeState(WAIT_TARGET, "STATE");//odom
    break;
  }

  case WAIT_TARGET: {
    if (!has_target)
      return;
    else
      changeState(GEN_NEW_TRAJ, "STATE");
    break;
  }

  case GEN_NEW_TRAJ: {
    if (!has_map) return;
    bool success = trajGeneration();//路径点搜索程序从这里进入
    if (success)
     { if (planning_stage=="flight") changeState(EXEC_TRAJ, "STATE");
       else { has_target=false; changeState(WAIT_TARGET,"PLAN_READY"); } }
    else
      holdForRecovery();
    break;
  }

  case EXEC_TRAJ: {
    time_Count++;
    ros::Time time_now = ros::Time::now();
    double t_cur = (time_now - time_traj_start).toSec();
    double t_replan = ros::Duration(1, 0).toSec();
    t_cur = min(time_duration, t_cur);

    // Check the remaining trajectory against newly observed obstacles, even
    // when the distance-based replanning thresholds have not been reached.
    static ros::Time next_collision_check;
    if (time_now >= next_collision_check) {
      next_collision_check = time_now + ros::Duration(0.2);
      if (_astar_path_finder->safeCheck(_polyCoeff,_polyTime,t_cur) != -1) {
        changeState(REPLAN_TRAJ, "NEW_OBSTACLE");
        return;
      }
    }


    if (t_cur > time_duration - 1e-2) {
      has_target = false;
      changeState(WAIT_TARGET, "STATE");
      return;
    } else if ((target_pt - odom_pt).norm() < no_replan_thresh) {
      return;
    } else if ((start_pt - odom_pt).norm() < replan_thresh) {
      return;
    } else if (t_cur < t_replan) {
      return;
    } else {
      changeState(REPLAN_TRAJ, "STATE");
    }
    break;
  }
  case REPLAN_TRAJ: {
    ros::Time time_now = ros::Time::now();
    double t_cur = (time_now - time_traj_start).toSec();
    double t_delta = ros::Duration(0, 50).toSec();
    t_cur = t_delta + t_cur;
    start_pt = getPos(t_cur);
    start_vel = getVel(t_cur);
    bool success = trajGeneration();
    if (success)
      changeState(EXEC_TRAJ, "STATE");
    else
      holdForRecovery();
    break;
  }

  case EMER_STOP: {
    if ((ros::Time::now()-recovery_started).toSec()>2.0 && odom_vel.norm()<0.2) {
      start_pt = odom_pt;
      start_vel = odom_vel;
      changeState(GEN_NEW_TRAJ, "RECOVERY_FROM_MEASURED_STATE");
    }
    break;
  }
  }
}

void rcvWaypointsCallBack(const nav_msgs::Path &wp) {
  if (wp.poses.empty()) return;
  recovery_attempts = 0;
  if (wp.poses[0].pose.position.z < 0.0)
    return;
  if(demox == 0){
    target_pt << wp.poses[0].pose.position.x, wp.poses[0].pose.position.y,
                 wp.poses[0].pose.position.z;
  }else{
    target_pt << 0, 0, 5;
  }
  ROS_INFO("[node] receive the planning target");
  start_pt = odom_pt;
  start_vel = odom_vel;
  has_target = true;

  if (exec_state == WAIT_TARGET)
    changeState(GEN_NEW_TRAJ, "STATE");
  else if (exec_state == EXEC_TRAJ)
    changeState(REPLAN_TRAJ, "STATE");
}

void rcvPointCloudCallBack(const sensor_msgs::PointCloud2 &pointcloud_map) {

  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::PointCloud<pcl::PointXYZ> cloud_vis;
  sensor_msgs::PointCloud2 map_vis;

 // Course maps are static: retain previously observed obstacles when they
 // leave the camera view. A fresh node creates a fresh map for each task.

  pcl::fromROSMsg(pointcloud_map, cloud);
  
  if ((int)cloud.points.size() == 0)
    return;

  pcl::PointXYZ pt;
  for (int idx = 0; idx < (int)cloud.points.size(); idx++) {
    pt = cloud.points[idx];
    // set obstalces into grid map for path planning
    _astar_path_finder->set_barrier(pt.x, pt.y, pt.z);
  }
  if (!has_map) { ros::param::set(ros::this_node::getName()+"/map_ready",true); ROS_INFO("Planner map ready: %zu obstacle points",cloud.points.size()); }
  has_map=true;
}


bool trajGeneration() {

  std::vector<Vector3d> grid_path;
  if (input_path_file.empty()) {
    if (!_astar_path_finder->AstarSearch(start_pt,target_pt)) {
      _astar_path_finder->resetUsedGrids(); return false;
    }
    grid_path=_astar_path_finder->getPath();
  } else {
    std::ifstream file(input_path_file); std::string line;
    while (std::getline(file,line)) {
      std::replace(line.begin(),line.end(),',',' ');
      std::istringstream values(line); Vector3d point;
      if (!(values>>point.x()>>point.y()>>point.z()) || !point.allFinite()) return false;
      grid_path.push_back(point);
    }
    if (grid_path.size()<2 || (grid_path.front()-start_pt).norm()>.4 ||
        (grid_path.back()-target_pt).norm()>.4) return false;
    for (size_t i=1;i<grid_path.size();++i)
      if (!_astar_path_finder->segmentFree(grid_path[i-1],grid_path[i])) return false;
    ROS_INFO_STREAM("Using chapter 3 path: " << input_path_file);
  }
  // Reset map for next call
      _astar_path_finder->resetUsedGrids();
  MatrixXd path(int(grid_path.size()), 3);
  for (int k = 0; k < int(grid_path.size()); k++) {
    path.row(k) = grid_path[k].transpose();
  }
  visPathA(path);
  if (planning_stage=="path") return true;

  grid_path = _astar_path_finder->pathSimplify(grid_path, _path_resolution);
  // grid_path = _astar_path_finder->getPath();
  path=MatrixXd::Zero(int(grid_path.size()), 3);
  for (int k = 0; k < int(grid_path.size()); k++) {
    path.row(k) = grid_path[k].transpose();
  }

  if (!trajOptimization(path)) return false;
  time_duration = _polyTime.sum();

  // Publish the trajectory
  trajPublish(_polyCoeff, _polyTime);
  time_traj_start = ros::Time::now();
  if (_polyCoeff.rows() > 0)
    return true;
  else
    return false;
}

void issafe(const ros::TimerEvent &e){
    Eigen::Vector3d now_pos;
    now_pos = odom_pt;
    Eigen::Vector3i odom_index = _astar_path_finder->c2i(now_pos);
    if(_astar_path_finder->is_occupy_raw(odom_index) && !cracked){
      ROS_WARN("now place is in obstacle, the drone has cracked!!!");
      cracked = true;
      if(!dataFiles.is_open()){
        dataFiles.open("/home/stuwork/MRPC-2025-homework/code/src/quadrotor_simulator/so3_control/src/issafe.txt", std::ios::out|std::ios::trunc);
      }
      dataFiles << 1;
      dataFiles.flush();
    }
}


bool trajOptimization(Eigen::MatrixXd path) {
  if (path.rows() < 2 || !path.allFinite()) return false;
  auto parameter_failure = [&](const std::string& reason) {
    ros::param::set(ros::this_node::getName()+"/planning/error",reason);
    ROS_ERROR_STREAM(reason);
    return false;
  };
  auto allocation_valid = [&](const VectorXd& times) {
    if (!times.allFinite() || (times.array()<=0).any())
      return parameter_failure("Time allocation is nonfinite or nonpositive; choose representable positive planning targets");
    if (planning_stage=="trajectory" && (times.size()>80 ||
        !std::isfinite(times.sum()*_TimeScale) || times.sum()*_TimeScale>60.0))
      return parameter_failure("Requested time scale requires a trajectory longer than 60 s or more than 80 segments; no parameter was clipped");
    return true;
  };
  if (planning_stage=="trajectory") {
    double length=0;
    for (int i=1;i<path.rows();++i) length+=(path.row(i)-path.row(i-1)).norm();
    const double displacement=(path.bottomRows(1)-path.topRows(1)).norm();
    if (length/_Vel>60.0 || (start_vel.norm()<1e-8 && 2*std::sqrt(displacement/_Acc)>60.0))
      return parameter_failure("Velocity/acceleration target cannot traverse this path within the fixed 60 s duration; increase the target or improve the path");
  }
  const MatrixXd safe_path = path;
  // if( !has_odom ) return;
  // 
  MatrixXd vel = MatrixXd::Zero(2, 3);
  MatrixXd acc = MatrixXd::Zero(2, 3);//首末速度和加速度
  vel.row(0) = start_vel.transpose();
  vel.row(1) <<0,0,0;
  acc.row(0) <<0,0,0;
  acc.row(1) <<0,0,0;
  
  auto generate = [&](const MatrixXd& points) {
    _polyTime=timeAllocation(points);
    for (int attempt=0;attempt<8;++attempt) {
      if (!allocation_valid(_polyTime)) return MatrixXd();
      MatrixXd coefficients=_trajGene->PolyQPGeneration(_dev_order,points,vel,acc,_polyTime);
      if (coefficients.rows()!=_polyTime.size() || !coefficients.allFinite()) return MatrixXd();
      double ratio=1;
      for (int i=0;i<coefficients.rows();++i) {
        auto p=mrpc_guard::bernstein(coefficients.row(i),_polyTime(i));
        auto v=mrpc_guard::derivative(p,_polyTime(i));
        auto a=mrpc_guard::derivative(v,_polyTime(i));
        if (!p.allFinite() || !v.allFinite() || !a.allFinite()) {
          parameter_failure("Polynomial derivative evaluation overflowed; adjust the planning targets");
          return MatrixXd();
        }
        ratio=std::max(ratio,mrpc_guard::normBound(v)/_Vel);
        ratio=std::max(ratio,std::sqrt(mrpc_guard::normBound(a)/_Acc));
      }
      if (ratio<=1.000001) {
        if (!mrpc_guard::validate(coefficients,_polyTime,points,vel,acc,_Vel,_Acc)) return MatrixXd();
        return coefficients;
      }
      _polyTime*=1.05*ratio;
    }
    ROS_ERROR("Motion constraints cannot be satisfied"); return MatrixXd();
  };
  _polyCoeff=generate(path);
  if (_polyCoeff.rows() == 0 || !_polyCoeff.allFinite()) return false;
  // check if the trajectory is safe, if not, do reoptimize
  visTrajectory_before(_polyCoeff, _polyTime);
  int unsafe_segment=-1;
  
  unsafe_segment = _astar_path_finder->safeCheck(_polyCoeff, _polyTime);
  MatrixXd repath;
 bool regen_flag=false;
  int refinements = 0;
  while (unsafe_segment != -1) {
    if (++refinements > 12 || unsafe_segment + 1 >= path.rows()) {
      // A globally smooth polynomial can overshoot a tight, otherwise safe
      // polyline. Keep the checked geometry and stop at its corners instead.
      ROS_WARN("Using conservative stop-at-corners trajectory after refinement");
      path = safe_path;
      _polyTime = timeAllocation(path);
      if (!allocation_valid(_polyTime)) return false;
      _polyCoeff = MatrixXd::Zero(_polyTime.size(), 18);
      for (int i=0; i<_polyTime.size(); ++i) {
        MatrixXd boundary_vel = MatrixXd::Zero(2,3);
        if (i==0) boundary_vel.row(0) = start_vel.transpose();
        VectorXd duration(1); duration(0) = _polyTime(i);
        MatrixXd segment = _trajGene->PolyQPGeneration(_dev_order, path.middleRows(i,2),
            boundary_vel, MatrixXd::Zero(2,3), duration);
        if (segment.rows()!=1 || !segment.allFinite()) return false;
        _polyCoeff.row(i) = segment.row(0);
      }
      if (_astar_path_finder->safeCheck(_polyCoeff,_polyTime)!=-1) {
        ROS_WARN("Conservative trajectory is also infeasible; refusing to publish");
        return false;
      }
      break;
    }
    
    //通过一个循环插入一个新的路径点
    regen_flag=true;
     int count = 0;
    repath=MatrixXd::Zero(path.rows()+1,path.cols());
     while(count<=unsafe_segment)
    {
        repath.row(count)=path.row(count);
        count++;
    }
    repath.row(count)=(path.row(count)+path.row(count-1))/2;
    cout<<"Add a middle point to avoid collision!"<<endl;
    while(count<path.rows())
    {
        repath.row(count+1)=path.row(count);
        count++;
    }
    path=repath;
    // cout<<"new path is "<<path<<endl;
    _polyCoeff = generate(path);
    if (_polyCoeff.rows() == 0 || !_polyCoeff.allFinite()) return false;
    // cout<<"new poly coeff is "<<_polyCoeff<<endl;
    unsafe_segment = _astar_path_finder->safeCheck(_polyCoeff, _polyTime);
  }
  if(regen_flag)
  cout<<"regeneration of safe path success!"<<endl;
  if (planning_stage=="trajectory") {
    // Keep the original spatial polynomial and change only its time scale.
    // Requests below the velocity/acceleration/jerk envelope are capped safely;
    // the accepted PolynomialTrajectory message carries these actual times.
    double speed_bound=0, acceleration_bound=0, jerk_bound=0;
    for (int i=0;i<_polyTime.size();++i) {
      auto p=mrpc_guard::bernstein(_polyCoeff.row(i),_polyTime(i));
      auto v=mrpc_guard::derivative(p,_polyTime(i));
      auto a=mrpc_guard::derivative(v,_polyTime(i));
      auto j=mrpc_guard::derivative(a,_polyTime(i));
      speed_bound=std::max(speed_bound,mrpc_guard::normBound(v));
      acceleration_bound=std::max(acceleration_bound,mrpc_guard::normBound(a));
      jerk_bound=std::max(jerk_bound,mrpc_guard::normBound(j,6));
    }
    double factor=std::max(_TimeScale,std::max(speed_bound/_Vel,std::sqrt(acceleration_bound/_Acc)));
    if (_Jerk>0) factor=std::max(factor,std::cbrt(jerk_bound/_Jerk));
    if (!std::isfinite(factor) || factor<=0 || !std::isfinite(_polyTime.sum()*factor) ||
        _polyTime.sum()*factor>60.0 || (_polyTime.array()*factor<0.05).any() || _polyTime.size()>80)
      return parameter_failure("Requested derivative targets/time scale cannot produce 1-80 segments of at least 0.05 s and total at most 60 s; no parameter was clipped");
    if (std::abs(factor-1)>1e-10) {
      if (start_vel.norm()>1e-8) {
        ROS_ERROR("Static planning retiming requires a zero-velocity start");return false;
      }
      _polyTime*=factor;
      for (int i=0;i<_polyCoeff.rows();++i)
        for (int axis=0;axis<3;++axis)
          for (int k=1;k<6;++k) _polyCoeff(i,axis*6+k)/=std::pow(factor,k);
    }
    ros::param::set(ros::this_node::getName()+"/planning/applied_time_scale",factor);
    ros::param::set(ros::this_node::getName()+"/planning/speed_bound",speed_bound/factor);
    ros::param::set(ros::this_node::getName()+"/planning/acceleration_bound",acceleration_bound/(factor*factor));
    ros::param::set(ros::this_node::getName()+"/planning/jerk_bound",jerk_bound/std::pow(factor,3));
    ROS_INFO("Original polynomial retimed: requested %.4f, applied %.4f; bounds v=%.4f a=%.4f j=%.4f",
             _TimeScale,factor,speed_bound/factor,acceleration_bound/(factor*factor),jerk_bound/std::pow(factor,3));
  }
  if (!mrpc_guard::validate(_polyCoeff,_polyTime,path,vel,acc,_Vel,_Acc)) {
    ROS_ERROR("Rejected trajectory: endpoint, C2 continuity, velocity or acceleration violation");
    return false;
  }
  // visulize path and trajectory
  visPath(path);
  visTrajectory(_polyCoeff, _polyTime);
  return true;
}

void trajPublish(MatrixXd polyCoeff, VectorXd time) {
  if (polyCoeff.size() == 0 || time.size() == 0) {
    ROS_WARN("[trajectory_generator_waypoint] empty trajectory, nothing to "
             "publish.");
    return;
  }

  unsigned int poly_number;

  static int count =
      1; // The first trajectory_id must be greater than 0. zxzxzxzx

  quadrotor_msgs::PolynomialTrajectory traj_msg;

  traj_msg.header.seq = count;
  traj_msg.header.stamp = ros::Time::now();
  traj_msg.header.frame_id = std::string("world");
  traj_msg.trajectory_id = count;
  traj_msg.action = quadrotor_msgs::PolynomialTrajectory::ACTION_ADD;

  traj_msg.num_order = 2 * _dev_order - 1; // the order of polynomial
  traj_msg.num_segment = time.size();

  Vector3d initialVel, finalVel;
  initialVel = _trajGene->getVelPoly(_polyCoeff, 0, 0);
  finalVel = _trajGene->getVelPoly(_polyCoeff, traj_msg.num_segment - 1,
                                   _polyTime(traj_msg.num_segment - 1));
  traj_msg.start_yaw = atan2(initialVel(1), initialVel(0));
  traj_msg.final_yaw = atan2(finalVel(1), finalVel(0));

  poly_number = traj_msg.num_order + 1;

  for (unsigned int i = 0; i < traj_msg.num_segment; i++) {
    for (unsigned int j = 0; j < poly_number; j++) {
      traj_msg.coef_x.push_back(polyCoeff(i, j) * pow(time(i), j));
      traj_msg.coef_y.push_back(polyCoeff(i, poly_number + j) *
                                pow(time(i), j));
      traj_msg.coef_z.push_back(polyCoeff(i, 2 * poly_number + j) *
                                pow(time(i), j));
    }
    traj_msg.time.push_back(time(i));
    traj_msg.order.push_back(traj_msg.num_order);
  }
  traj_msg.mag_coeff = 1;

  count++;
  ROS_WARN("[traj..gen...node] traj_msg publish");
  _traj_pub.publish(traj_msg);
}

//To_Do
VectorXd timeAllocation(MatrixXd Path) {
  VectorXd time(Path.rows() - 1);
  MatrixXd piece;
  double dist;
  const double t = _Vel / _Acc;
  const double d = 0.5 * _Acc * t * t;
  //使用梯形曲线分配时间
 for(int i=0;i<int(time.size());i++)
 {
   piece= Path.row(i+1)-Path.row(i);
   dist = piece.norm();
       if (dist < d + d)
    {
        time(i)= 2.0 * sqrt(dist / _Acc);
    }
    else
    {
        time(i) =2.0 * t + (dist - 2.0 * d) / _Vel;
    }
 }
  return 2*time;
}

void visTrajectory(MatrixXd polyCoeff, VectorXd time) {
  visualization_msgs::Marker _traj_vis;

  _traj_vis.header.stamp = ros::Time::now();
  _traj_vis.header.frame_id = "world";

  _traj_vis.ns = "traj_node/trajectory";
  _traj_vis.id = 0;
  _traj_vis.type = visualization_msgs::Marker::SPHERE_LIST;
  _traj_vis.action = visualization_msgs::Marker::ADD;
  _traj_vis.scale.x = _vis_traj_width;
  _traj_vis.scale.y = _vis_traj_width;
  _traj_vis.scale.z = _vis_traj_width;
  _traj_vis.pose.orientation.x = 0.0;
  _traj_vis.pose.orientation.y = 0.0;
  _traj_vis.pose.orientation.z = 0.0;
  _traj_vis.pose.orientation.w = 1.0;

  _traj_vis.color.a = 1.0;
  _traj_vis.color.r = 0.0;
  _traj_vis.color.g = 0.5;
  _traj_vis.color.b = 1.0;

  _traj_vis.points.clear();
  Vector3d pos;
  geometry_msgs::Point pt;

  for (int i = 0; i < time.size(); i++) {
    for (double t = 0.0; t < time(i); t += 0.01) {
      pos = _trajGene->getPosPoly(polyCoeff, i, t);
      pt.x = pos(0);
      pt.y = pos(1);
      pt.z = pos(2);
      _traj_vis.points.push_back(pt);
    }
  }
  _traj_vis_pub.publish(_traj_vis);
}

void visTrajectory_before(MatrixXd polyCoeff, VectorXd time) {
  visualization_msgs::Marker _traj_vis;

  _traj_vis.header.stamp = ros::Time::now();
  _traj_vis.header.frame_id = "world";

  _traj_vis.ns = "traj_node/trajectory";
  _traj_vis.id = 0;
  _traj_vis.type = visualization_msgs::Marker::SPHERE_LIST;
  _traj_vis.action = visualization_msgs::Marker::ADD;
  _traj_vis.scale.x = _vis_traj_width;
  _traj_vis.scale.y = _vis_traj_width;
  _traj_vis.scale.z = _vis_traj_width;
  _traj_vis.pose.orientation.x = 0.0;
  _traj_vis.pose.orientation.y = 0.0;
  _traj_vis.pose.orientation.z = 0.0;
  _traj_vis.pose.orientation.w = 1.0;

  _traj_vis.color.a = 1.0;
  _traj_vis.color.r = 1.0;
  _traj_vis.color.g = 0.5;
  _traj_vis.color.b = 0.0;

  _traj_vis.points.clear();
  Vector3d pos;
  geometry_msgs::Point pt;

  for (int i = 0; i < time.size(); i++) {
    for (double t = 0.0; t < time(i); t += 0.01) {
      pos = _trajGene->getPosPoly(polyCoeff, i, t);
      pt.x = pos(0);
      pt.y = pos(1);
      pt.z = pos(2);
      _traj_vis.points.push_back(pt);
    }
  }
  _traj_before_vis_pub.publish(_traj_vis);
}

void publishPath(const MatrixXd& nodes,ros::Publisher& publisher) {
  nav_msgs::Path path;path.header.frame_id="world";path.header.stamp=ros::Time::now();
  for (int i=0;i<nodes.rows();++i) {
    geometry_msgs::PoseStamped point;point.header=path.header;point.pose.orientation.w=1;
    point.pose.position.x=nodes(i,0);point.pose.position.y=nodes(i,1);point.pose.position.z=nodes(i,2);
    path.poses.push_back(point);
  }
  publisher.publish(path);
}
void visPath(MatrixXd nodes) {
  publishPath(nodes,_waypoint_path_pub);
  visualization_msgs::Marker points;

  int id = 0;
  points.id = id;
  points.type = visualization_msgs::Marker::SPHERE_LIST;
  points.header.frame_id = "world";
  points.header.stamp = ros::Time::now();
  points.ns = "traj_node/path";
  points.action = visualization_msgs::Marker::ADD;
  points.pose.orientation.w = 1.0;
  points.pose.orientation.x = 0.0;
  points.pose.orientation.y = 0.0;
  points.pose.orientation.z = 0.0;
  points.scale.x = 0.2;
  points.scale.y = 0.2;
  points.scale.z = 0.2;
  points.color.a = 1.0;
  points.color.r = 0.0;
  points.color.g = 0.0;
  points.color.b = 1.0;

  geometry_msgs::Point p;
  for (int i = 0; i < int(nodes.rows()); i++) {
    p.x = nodes(i, 0);
    p.y = nodes(i, 1);
    p.z = nodes(i, 2);

    points.points.push_back(p);
  }
  _path_vis_pub.publish(points);
}

void visPathA(MatrixXd nodes) {
  publishPath(nodes,_raw_path_pub);
  visualization_msgs::Marker points;

  int id = 0;
  points.id = id;
  points.type = visualization_msgs::Marker::SPHERE_LIST;
  points.header.frame_id = "world";
  points.header.stamp = ros::Time::now();
  points.ns = "traj_node/path";
  points.action = visualization_msgs::Marker::ADD;
  points.pose.orientation.w = 1.0;
  points.pose.orientation.x = 0.0;
  points.pose.orientation.y = 0.0;
  points.pose.orientation.z = 0.0;
  points.scale.x = 0.2;
  points.scale.y = 0.2;
  points.scale.z = 0.2;
  points.color.a = 1.0;
  points.color.r =1.0;
  points.color.g = 0.0;
  points.color.b = 0.0;

  geometry_msgs::Point p;
  for (int i = 0; i < int(nodes.rows()); i++) {
    p.x = nodes(i, 0);
    p.y = nodes(i, 1);
    p.z = nodes(i, 2);

    points.points.push_back(p);
  }
  _astar_path_vis_pub.publish(points);
}

Vector3d getPos(double t_cur) {
  double time = 0;
  Vector3d pos = Vector3d::Zero();
  for (int i = 0; i < _polyTime.size(); i++) {
    for (double t = 0.0; t < _polyTime(i); t += 0.01) {
      time = time + 0.01;
      if (time > t_cur) {
        pos = _trajGene->getPosPoly(_polyCoeff, i, t);
        return pos;
      }
    }
  }
  return pos;
}

Vector3d getVel(double t_cur) {
  double time = 0;
  Vector3d Vel = Vector3d::Zero();
  for (int i = 0; i < _polyTime.size(); i++) {
    for (double t = 0.0; t < _polyTime(i); t += 0.01) {
      time = time + 0.01;
      if (time > t_cur) {
        Vel = _trajGene->getVelPoly(_polyCoeff, i, t);
        return Vel;
      }
    }
  }
  return Vel;
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "traj_node");
  ros::NodeHandle nh("~");

  nh.param("planning/vel", _Vel, 1.0);
  nh.param("planning/acc", _Acc, 1.0);
  nh.param("planning/jerk", _Jerk, 0.0);
  nh.param("planning/time_scale", _TimeScale, 1.0);
  if (!std::isfinite(_Vel)||!std::isfinite(_Acc)||!std::isfinite(_Jerk)||!std::isfinite(_TimeScale)||
      _Vel<=0||_Acc<=0||_Jerk<0||_TimeScale<=0) {
    ROS_FATAL("Invalid planning targets: velocity >0, acceleration >0, jerk >=0, time scale >0; all values must be finite");return 2;
  }
  nh.param("planning/dev_order", _dev_order, 3);
  nh.param("planning/min_order", _min_order, 3);
  nh.param<std::string>("planning/stage",planning_stage,"flight");
  nh.param<std::string>("planning/path_file",input_path_file,"");
  nh.param("vis/vis_traj_width", _vis_traj_width, 0.15);
  nh.param("map/resolution", _resolution, 0.2);
  nh.param("map/x_size", _x_size, 50.0);
  nh.param("map/y_size", _y_size, 50.0);
  nh.param("map/z_size", _z_size, 5.0);
  nh.param("path/resolution", _path_resolution, 0.05);
  nh.param("replanning/thresh_replan", replan_thresh, -1.0);
  nh.param("replanning/thresh_no_replan", no_replan_thresh, -1.0);
  nh.param("planning/demox", demox, 0);

  _poly_num1D = 2 * _dev_order;
  cracked = false;
  exec_state = INIT;
  time_Count=0;
  target_Count = 0;
  
  std::string issafe_path = "/home/stuwork/MRPC-2025-homework/code/src/quadrotor_simulator/so3_control/src/issafe.txt";
  std::ofstream clear_file(issafe_path, std::ios::out | std::ios::trunc);
  clear_file.close();

  _exec_timer = nh.createTimer(ros::Duration(0.01), execCallback);
  _safety_timer_ = nh.createTimer(ros::Duration(0.05), issafe);

  _odom_sub = nh.subscribe("odom", 10, rcvOdomCallback);
  _map_sub = nh.subscribe("local_pointcloud", 1, rcvPointCloudCallBack);
  _pts_sub = nh.subscribe("waypoints", 1, rcvWaypointsCallBack);

  _raw_path_pub=nh.advertise<nav_msgs::Path>("astar_path",1,true);
  _waypoint_path_pub=nh.advertise<nav_msgs::Path>("waypoint_path",1,true);
  _traj_pub =
      nh.advertise<quadrotor_msgs::PolynomialTrajectory>("trajectory", 50, true);
  _traj_vis_pub = nh.advertise<visualization_msgs::Marker>("vis_trajectory", 1, true);
  _traj_before_vis_pub = nh.advertise<visualization_msgs::Marker>("vis_trajectory_before", 1, true);
  _path_vis_pub = nh.advertise<visualization_msgs::Marker>("vis_path", 1, true);
  _astar_path_vis_pub = nh.advertise<visualization_msgs::Marker>("vis_path_astar", 1, true);
  // set the obstacle map
  _map_lower << -_x_size / 2.0, -_y_size / 2.0, 0.0;
  _map_upper << +_x_size / 2.0, +_y_size / 2.0, _z_size;
  _inv_resolution = 1.0 / _resolution;
  _max_x_id = (int)(_x_size * _inv_resolution);
  _max_y_id = (int)(_y_size * _inv_resolution);
  _max_z_id = (int)(_z_size * _inv_resolution);

  _astar_path_finder = new Astarpath();
  _astar_path_finder->begin_grid_map(_resolution, _map_lower, _map_upper,
                                  _max_x_id, _max_y_id, _max_z_id);

  ros::Rate rate(100);
  bool status = ros::ok();
  while (status) {
    ros::spinOnce();
    status = ros::ok();
    rate.sleep();
  }

  return 0;
}
