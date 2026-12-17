#!/usr/bin/env python3
"""Record a real ROS course run. Local diagnostics only, not a grading service.

Run inside the course container after sourcing a built catkin workspace.
Each invocation owns an isolated ROS master and only stops its own processes.
No controller implementation or fabricated result is included here.
"""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import shutil
import socket
import subprocess
import threading
import time


def tagged_processes(logdir):
    """Find only descendants carrying this run's unique ROS_LOG_DIR tag."""
    tag = ('ROS_LOG_DIR=' + str(logdir)).encode()
    result = []
    for p in Path('/proc').iterdir():
        if p.name.isdigit() and int(p.name) != os.getpid():
            try:
                if tag in (p / 'environ').read_bytes().split(b'\0'):
                    result.append(int(p.name))
            except (OSError, PermissionError):
                pass
    return result


def cleanup_tagged(logdir):
    # ROS nodes create their own process groups; killing only roslaunch's group
    # can leave RViz or the master behind after an interrupted GUI run.
    for sig, budget in ((signal.SIGINT, 6), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
        for pid in tagged_processes(logdir):
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + budget
        while tagged_processes(logdir) and time.monotonic() < deadline:
            time.sleep(0.1)
    return tagged_processes(logdir)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--launch', default='test_control.launch')
    ap.add_argument('--duration', type=float, default=15.0)
    ap.add_argument('--goal', type=float, nargs=3)
    ap.add_argument('--port', type=int, default=11426)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--headless', action='store_true')
    ap.add_argument('--course-commit', default=os.environ.get('MRPC_COURSE_COMMIT'))
    ap.add_argument('--launch-arg', action='append', default=[])
    ap.add_argument('--goal-ros-time', type=float, help='optional fixed goal start in simulation seconds')
    ap.add_argument('--mission-limit', type=float, help='optional timeout measured in ROS seconds after goal')
    args = ap.parse_args()
    if args.duration <= 0:
        ap.error('duration must be positive')
    if not args.course_commit and not shutil.which('git'):
        ap.error('git unavailable: pass --course-commit from the host repository')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    # Refuse to attach to, or terminate, an existing ROS master.
    with socket.socket() as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(('127.0.0.1', args.port))
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:%d' % args.port
    os.environ['ROS_IP'] = '127.0.0.1'
    os.environ['ROS_LOG_DIR'] = str(out / 'roslogs')
    import rospy
    import rosbag
    import rosgraph
    from nav_msgs.msg import Odometry, Path as RosPath
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Float64MultiArray
    from quadrotor_msgs.msg import PositionCommand, SO3Command, PolynomialTrajectory

    cmd = ['roslaunch', '-p', str(args.port), 'trajectory_generator', args.launch]
    cmd.extend(args.launch_arg)
    if args.headless:
        cmd.append('use_rviz:=false')
    metadata = {'command': cmd, 'started_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
                'requested_goal': args.goal, 'wall_limit_s': args.duration,
                'scope': 'local diagnostic; wall/ROS time, not deterministic official grading',
                'master_uri': os.environ['ROS_MASTER_URI']}
    metadata['course_commit'] = args.course_commit or subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip()
    metadata['goal_ros_time_requested'] = args.goal_ros_time
    metadata['mission_limit_s'] = args.mission_limit
    metadata['runner_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    metadata['ros_package_path'] = os.environ.get('ROS_PACKAGE_PATH', '')
    import rospkg
    import roslib.packages
    packages = rospkg.RosPack()
    metadata['executable_sha256'] = {}
    for pkg, node in [('trajectory_generator','trajectory_generator_node'), ('map_render','pcl_render_node'),
                      ('so3_quadrotor_simulator','quadrotor_simulator_so3'), ('traj_server','traj_server_node')]:
        for binary in (roslib.packages.find_node(pkg, node) or []):
            metadata['executable_sha256'][binary] = hashlib.sha256(Path(binary).read_bytes()).hexdigest()
    metadata['source_sha256'] = {}
    metadata['controller_library_sha256'] = {}
    for library in ('libSO3Control.so','libso3_control_nodelet.so'):
        for directory in os.environ.get('LD_LIBRARY_PATH','').split(':'):
            binary = Path(directory)/library
            if directory and binary.is_file():
                metadata['controller_library_sha256'][str(binary)] = hashlib.sha256(binary.read_bytes()).hexdigest()
                break
    for name in ('trajectory_generator', 'quadrotor_dynamics', 'so3_control', 'so3_quadrotor_simulator', 'map_generator', 'traj_server'):
        root = Path(packages.get_path(name))
        for p in sorted(root.rglob('*')):
            if p.is_file() and 'ode' not in p.parts and (p.suffix in ('.cpp','.h','.yaml','.launch','.xml','.py') or p.name == 'CMakeLists.txt'):
                metadata['source_sha256'][str(p)] = hashlib.sha256(p.read_bytes()).hexdigest()
    lock = threading.RLock()
    samples, refs, commands, trajectories, bonus_diagnostics = [], [], [], [], []
    trajectory_records, path_records = [], []
    last_odom_wall = [None]
    maps = {}
    pointcloud_counts = {}
    processes = []
    roslog = (out / 'launch.log').open('w')
    bag = rosbag.Bag(str(out / 'raw.bag'), 'w')
    result = {'status': 'not_started'}
    subscribers = []
    try:
        launch = subprocess.Popen(cmd, stdout=roslog, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(launch)
        deadline = time.monotonic() + 20
        while not rosgraph.is_master_online():
            if launch.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('ROS master did not start; see launch.log')
            time.sleep(0.1)
        # The master can become reachable before roslaunch has uploaded params.
        # rospy decides whether to subscribe to /clock only during init_node.
        # Initializing too early silently mixes wall goal stamps with sim odom.
        clock_gate = rosgraph.Master('/mrpc_verification_clock_gate')
        while True:
            try:
                clock_enabled = clock_gate.getParam('/use_sim_time') is True
            except Exception:
                clock_enabled = False
            if clock_enabled:
                break
            if launch.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('course launch did not enable /use_sim_time before recorder initialization')
            time.sleep(0.05)
        metadata['clock_policy'] = 'wait for use_sim_time before rospy init; require clock/odom agreement before goal'
        rospy.init_node('mrpc_verification_recorder', anonymous=True, disable_signals=True)

        def callback(topic, msg):
            with lock:
                if isinstance(msg, PointCloud2):
                    pointcloud_counts[topic] = pointcloud_counts.get(topic, 0) + 1
                    if topic in maps:
                        return
                    maps[topic] = {'sha256_data': hashlib.sha256(msg.data).hexdigest(),
                                   'width': msg.width, 'height': msg.height,
                                   'frame_id': msg.header.frame_id}
                bag.write(topic, msg, rospy.Time.now())
                if isinstance(msg, Odometry):
                    last_odom_wall[0] = time.monotonic()
                    p, v, q = msg.pose.pose.position, msg.twist.twist.linear, msg.pose.pose.orientation
                    samples.append([msg.header.stamp.to_sec(), p.x, p.y, p.z, v.x, v.y, v.z,
                                    q.x, q.y, q.z, q.w])
                elif isinstance(msg, PositionCommand):
                    p, v, a = msg.position, msg.velocity, msg.acceleration
                    refs.append([msg.header.stamp.to_sec(), p.x, p.y, p.z, v.x, v.y, v.z,
                                 a.x, a.y, a.z, msg.yaw, msg.yaw_dot])
                elif isinstance(msg, SO3Command):
                    commands.append(msg.header.stamp.to_sec())
                elif isinstance(msg, PolynomialTrajectory):
                    trajectories.append(msg.header.stamp.to_sec())
                    trajectory_records.append(dict(stamp=msg.header.stamp.to_sec(),**{k:getattr(msg,k) for k in msg.__slots__ if k!='header'}))
                elif isinstance(msg,RosPath):
                    path_records.append(dict(topic=topic,stamp=msg.header.stamp.to_sec(),points=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in msg.poses]))
                elif isinstance(msg, Float64MultiArray):
                    bonus_diagnostics.append(list(msg.data))

        topics = [('/visual_slam/odom', Odometry), ('/traj_server/position_command', PositionCommand),
                  ('/so3_cmd', SO3Command), ('/trajectory_generator_node/trajectory', PolynomialTrajectory),
                  ('/random_complex/global_map', PointCloud2), ('/random_complex/global_ground', PointCloud2)]
        topics.extend([('/trajectory_generator_node/astar_path',RosPath),('/trajectory_generator_node/waypoint_path',RosPath)])
        topics.append(('/pcl_render_node/local_pointcloud', PointCloud2))
        topics.append(('/so3_control/bonus_diagnostic', Float64MultiArray))
        for topic, msgtype in topics:
            subscribers.append(rospy.Subscriber(topic, msgtype, lambda msg, t=topic: callback(t, msg),
                                                queue_size=100, tcp_nodelay=True))
        goal_pub = rospy.Publisher('/goal', PoseStamped, queue_size=1, latch=True)
        start = time.monotonic()
        goal_at = None
        parameters_saved = False
        stable_since = None
        arrived = False
        stop_reason = None
        last_log_check = start
        while time.monotonic() - start < args.duration and launch.poll() is None:
            now = time.monotonic()
            with lock:
                ready = len(samples) >= 200 and len(refs) >= 100 and pointcloud_counts.get('/pcl_render_node/local_pointcloud', 0) > 0
                last = samples[-1] if samples else None
            clock_now = rospy.Time.now().to_sec()
            ready = ready and last is not None and clock_now > 0 and abs(clock_now-last[0]) <= 0.5
            if ready and not parameters_saved:
                subprocess.run(['rosparam', 'dump', str(out / 'parameters.yaml')], check=True)
                metadata['parameters_sha256'] = hashlib.sha256((out / 'parameters.yaml').read_bytes()).hexdigest()
                parameters_saved = True
            goal_due = (now-start >= 4) if args.goal_ros_time is None else (clock_now >= args.goal_ros_time)
            if args.goal and goal_at is None and ready and goal_due:
                goal = PoseStamped()
                goal.header.stamp = rospy.Time.now()
                goal.header.frame_id = 'world'
                goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = args.goal
                goal.pose.orientation.w = 1.0
                goal_pub.publish(goal)
                goal_at = now
                metadata['goal_stamp'] = goal.header.stamp.to_sec()
            if goal_at and last:
                if args.mission_limit is not None and last[0]-metadata['goal_stamp'] >= args.mission_limit:
                    stop_reason = 'mission_timeout'
                    break
                if last[3] <= 1e-6:
                    stop_reason = 'ground_contact'
                    break
                distance = math.sqrt(sum((last[i + 1] - args.goal[i]) ** 2 for i in range(3)))
                speed = math.sqrt(sum(v * v for v in last[4:7]))
                fresh = last_odom_wall[0] is not None and now - last_odom_wall[0] < 0.2
                if fresh and distance <= 0.3 and speed <= 0.3:
                    stable_since = stable_since if stable_since is not None else last[0]
                    if last[0] - stable_since >= 2.0:
                        arrived = True
                        break
                else:
                    stable_since = None
                if now-last_log_check >= 1.0:
                    log_text = (out/'launch.log').read_text(errors='replace')
                    if 'RECOVERY_EXHAUSTED' in log_text:
                        stop_reason = 'planning_failed'
                        break
                    last_log_check = now
            time.sleep(0.02)
        with lock:
            result = {'status': 'arrived' if arrived else ('goal_timeout' if args.goal else 'observed'),
                      'odom_count': len(samples), 'reference_count': len(refs), 'so3_count': len(commands),
                      'trajectory_count': len(trajectories), 'maps': maps,
                      'pointcloud_counts': pointcloud_counts,
                      'last_state': samples[-1] if samples else None,
                      'wall_elapsed_s': time.monotonic() - start,
                      'arrival_rule_diagnostic_only': 'fresh odometry; distance <= 0.3 m and speed <= 0.3 m/s for 2 ROS seconds'}
            if samples:
                result['full_run_min_height_m'] = min(row[3] for row in samples)
                if result['full_run_min_height_m'] <= 1e-6:
                    result['status'] = 'ground_contact'
            if goal_at:
                result['wall_since_goal_s'] = time.monotonic() - goal_at
            if launch.poll() is not None:
                result['status'] = 'launch_exited'
            if stop_reason:
                result['status'] = stop_reason
            mission_samples = [row for row in samples if row[0] >= metadata.get('goal_stamp', float('inf'))]
            if mission_samples:
                result['mission_ros_elapsed_s'] = mission_samples[-1][0] - metadata['goal_stamp']
                result['mission_min_height_m'] = min(row[3] for row in mission_samples)
                result['reached_goal'] = arrived
                if result['mission_min_height_m'] <= 1e-6:
                    result['status'] = 'ground_contact'
            if not samples or not refs or not commands:
                result['status'] = 'missing_data'
            roslog.flush()
            if 'process has died' in (out / 'launch.log').read_text(errors='replace'):
                result['status'] = 'node_failure'
            result['course_collision_warning'] = 'the drone has cracked' in (out / 'launch.log').read_text(errors='replace')
            if result['course_collision_warning']:
                result['status'] = 'obstacle_contact'
            metadata['log_size_before_shutdown'] = (out/'launch.log').stat().st_size
    except Exception as exc:
        result = {'status': 'runner_error', 'error': str(exc)}
    finally:
        for sub in subscribers:
            sub.unregister()
        if rospy.core.is_initialized():
            rospy.signal_shutdown('Verification completed')
        # Only signal process groups created by this run. roslaunch handles its nodes.
        for proc in processes:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    try:
                        proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait()
        metadata['launch_exit_codes'] = [p.returncode for p in processes]
        metadata['remaining_owned_pids'] = cleanup_tagged(out / 'roslogs')
        with lock:
            bag.close()
        roslog.close()
        log_bytes = (out/'launch.log').read_bytes()
        shutdown_log = log_bytes[metadata.get('log_size_before_shutdown',len(log_bytes)):].decode(errors='replace')
        result['shutdown_mutex_warning'] = 'mutex lock failed' in shutdown_log
        if args.goal and samples and 'goal_stamp' in metadata:
            try:
                import numpy as np
                from sensor_msgs import point_cloud2
                from collision_diagnostic import swept_clearance
                cloud = None
                with rosbag.Bag(str(out/'raw.bag')) as recorded:
                    for _, msg, _ in recorded.read_messages(topics=['/random_complex/global_map']):
                        cloud = np.array(list(point_cloud2.read_points(msg, field_names=('x','y','z'), skip_nans=True)))
                mission = np.array([r[1:4] for r in samples])
                if cloud is None or len(cloud)==0 or len(mission)==0:
                    raise ValueError('missing global map or mission states for collision check')
                result.update(swept_clearance(mission,cloud))
                if result['independent_obstacle_contact_possible'] and result['status']=='arrived':
                    result['status'] = 'obstacle_clearance_failure'
            except Exception as exc:
                result['collision_check_error'] = str(exc)
                result['status'] = 'verification_error'
        for name, rows, header in [('odom', samples, ['stamp','x','y','z','vx','vy','vz','qx','qy','qz','qw']),
                                   ('reference', refs, ['stamp','x','y','z','vx','vy','vz','ax','ay','az','yaw','yaw_dot']),
                                   ('bonus', bonus_diagnostics, ['stamp','update_cpu_ms','saturated'])]:
            with (out / (name + '.csv')).open('w') as f:
                writer = csv.writer(f)
                writer.writerow(header)
                writer.writerows(rows)
        code = 0 if result['status'] in ('arrived', 'observed') and not metadata['remaining_owned_pids'] else 2
        metadata['runner_exit_code'] = code
        (out/'trajectory-events.json').write_text(json.dumps(trajectory_records,indent=2)+'\n')
        (out/'path-events.json').write_text(json.dumps(path_records,indent=2)+'\n')
        (out / 'metadata.json').write_text(json.dumps(metadata, indent=2) + '\n')
        (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2), flush=True)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
