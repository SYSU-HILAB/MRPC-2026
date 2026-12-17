"""Original ROS A* and polynomial planner, with a persistent optional RViz session."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))
from verify_course_run import cleanup_tagged
from .contract import digest,save_json,hash_object
from .engine import key_for_engine
from .trajectory import validate,derivative_bounds
from .planning import load_config

def main():
    p=argparse.ArgumentParser();p.add_argument('--map',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--planner',type=Path,required=True)
    p.add_argument('--config',type=Path)
    for name in ('max-velocity','max-acceleration','max-jerk','time-scale'):
        p.add_argument('--'+name,type=float,default=None)
    p.add_argument('--rviz',action='store_true')
    a=p.parse_args();out=a.output;out.mkdir(parents=True,exist_ok=True)
    planning=load_config(a.config,max_velocity=a.max_velocity,max_acceleration=a.max_acceleration,
                         max_jerk=a.max_jerk,time_scale=a.time_scale)
    save_json(out/'planning-config.json',planning)
    spec=json.loads(a.map.read_text())
    with socket.socket() as free:free.bind(('127.0.0.1',0));port=free.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:'+str(port),ROS_IP='127.0.0.1',ROS_LOG_DIR=str(out/'roslogs'))
    (out/'ros-env.sh').write_text('source /mrpc-data/engine/devel/setup.bash\nexport ROS_MASTER_URI='+os.environ['ROS_MASTER_URI']+'\nexport ROS_IP=127.0.0.1\n')
    import rospy,rosgraph
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry,Path as RosPath
    from sensor_msgs.msg import PointCloud2
    from rosgraph_msgs.msg import Clock
    from quadrotor_msgs.msg import PolynomialTrajectory
    command=['roslaunch','-p',str(port),'trajectory_generator','planning.launch','fixed_map:='+str(a.map),'stage:=trajectory','use_sim_time:=true']
    command+=['size_'+axis+':='+str(size) for axis,size in zip('xyz',spec['size'])]
    command+=[key+':='+str(value) for key,value in planning.items()]
    process=None;start=time.monotonic();ready=None;received={}
    def interrupt(*unused):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt);signal.signal(signal.SIGINT,interrupt)
    try:
        with (out/'launch.log').open('w') as log:
            process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            while not rosgraph.is_master_online():
                if process.poll() is not None or time.monotonic()-start>20:raise RuntimeError('ROS master 启动失败')
                time.sleep(.05)
            rospy.init_node('v8_planning_session',disable_signals=True)
            # This static planning session has no dynamics. A monotonic ROS
            # display clock prevents host/WSL wall-clock jumps from clearing
            # RViz's latched paths and TF buffer. Real flights still use the
            # original simulator's integration clock in ros_run.py.
            display_clock=rospy.Publisher('/clock',Clock,queue_size=1,latch=True)
            def capture(key,msg):received[key]=msg
            subscriptions=[]
            for name,typ,topic in [('map',PointCloud2,'/random_complex/global_map'),
                                  ('astar_path',RosPath,'/trajectory_generator_node/astar_path'),
                                  ('waypoint_path',RosPath,'/trajectory_generator_node/waypoint_path'),
                                  ('trajectory',PolynomialTrajectory,'/trajectory_generator_node/trajectory')]:
                subscriptions.append(rospy.Subscriber(topic,typ,lambda m,k=name:capture(k,m),queue_size=1))
            odom=rospy.Publisher('/visual_slam/odom',Odometry,queue_size=1,latch=True)
            goals=rospy.Publisher('/waypoint_generator/waypoints',RosPath,queue_size=1,latch=True)
            state=Odometry();state.header.frame_id='world';state.pose.pose.orientation.w=1
            state.pose.pose.position.x,state.pose.pose.position.y,state.pose.pose.position.z=spec['start']
            goal=RosPath();goal.header.frame_id='world';pose=PoseStamped();pose.pose.orientation.w=1
            pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=spec['goal'];goal.poses=[pose]
            if a.rviz:subprocess.Popen(['rviz','-d',str(ROOT/'notebook_course/rviz/course.rviz')],stdout=log,stderr=subprocess.STDOUT)
            save_json(out/'session.json',dict(master_uri=os.environ['ROS_MASTER_URI'],command=command,
                        clock='monotonic display clock; static planning only, no dynamics'))
            sent=False
            while True:
                planning_error=rospy.get_param('/trajectory_generator_node/planning/error','')
                if planning_error:
                    raise RuntimeError('规划参数不可行：'+planning_error)
                display_clock.publish(Clock(clock=rospy.Time.from_sec(1.+time.monotonic()-start)))
                state.header.stamp=rospy.Time.now();odom.publish(state)
                if not sent and 'map' in received and rospy.get_param('/trajectory_generator_node/map_ready',False):
                    goals.publish(goal);sent=True
                if ready is None and all(k in received for k in ('astar_path','waypoint_path','trajectory')):
                    msg=received['trajectory']
                    record=dict(schema='mrpc-v8-trajectory-1',map_id=spec['id'],map_sha256=digest(a.map),
                                planner_sha256=digest(a.planner),engine_source_key=key_for_engine(ROOT),
                                planning_config=planning,planning_config_sha256=hash_object(planning),
                                trajectory={k:getattr(msg,k) for k in msg.__slots__ if k!='header'})
                    for name in ('astar_path','waypoint_path'):
                        record[name]=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in received[name].poses]
                    # ROS deserialization uses tuples for some arrays; the
                    # public artifact has one JSON/list representation.
                    record=json.loads(json.dumps(record,allow_nan=False))
                    record['trajectory'].update(start_yaw=0.,final_yaw=0.,mag_coeff=1.)
                    record['planning']=dict(requested=planning,
                         applied_time_scale=rospy.get_param('/trajectory_generator_node/planning/applied_time_scale',1.),
                         method='original_cpp_time_allocation_and_uniform_polynomial_retiming')
                    try:
                        record['checks']=validate(record,spec,digest(a.map))
                        for order,key in ((1,'max_velocity'),(2,'max_acceleration'),(3,'max_jerk')):
                            bound=derivative_bounds(record,order)
                            record['planning'][key+'_bound']=bound['upper_bound']
                            if bound['upper_bound']>planning[key]+2e-5:
                                raise ValueError('原轨迹超过本次规划目标 '+key)
                    except ValueError as exc:
                        record['checks']=dict(status='failed',reason=str(exc))
                    save_json(out/'candidate.json',record)
                    if record['checks']['status']=='passed':save_json(out/'artifact.json',record)
                    save_json(out/'planning-result.json',record['checks']);ready=time.monotonic()
                    print('实际 A* 节点数：',len(record['astar_path']),'；轨迹段数：',msg.num_segment,flush=True)
                    print('规划目标：',planning,'；实际时间倍率：',record['planning']['applied_time_scale'],flush=True)
                if ready is None and time.monotonic()-start>45:raise TimeoutError('45 秒内没有有效轨迹，请查看 A* 填空与 launch.log')
                if ready is not None and (not a.rviz or (out/'stop').exists()):break
                if ready is not None and a.rviz and not (out/'rviz-capture.log').exists() and time.monotonic()-ready>3:
                    with (out/'rviz-capture.log').open('w') as capture_log:
                        try:
                            subprocess.run(['python3',str(ROOT/'notebook_course/v8/capture_rviz.py'),
                                            '--log-directory',str(out/'roslogs'),'--output',str(out/'rviz.png')],
                                           stdout=capture_log,stderr=subprocess.STDOUT,timeout=10)
                        except subprocess.TimeoutExpired:
                            capture_log.write('截图超时；RViz会话继续保留。\n')
                if process.poll() is not None:raise RuntimeError('规划节点提前退出')
                time.sleep(.03)
    finally:
        if process and process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=8)
            except subprocess.TimeoutExpired:pass
        remaining=cleanup_tagged(out/'roslogs');save_json(out/'cleanup.json',dict(remaining_owned_pids=remaining,wall_s=time.monotonic()-start))
    if not (out/'artifact.json').exists():raise RuntimeError('轨迹未通过安全检查，见 candidate.json / planning-result.json')

if __name__=='__main__':main()
