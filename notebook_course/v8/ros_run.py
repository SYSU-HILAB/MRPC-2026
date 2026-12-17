#!/usr/bin/env python3
"""Trusted original-ROS flight recorder. Student code runs in a separate worker."""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import shutil
import socket
import subprocess
import sys
import threading
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/'scripts'))
from notebook_course.v8.trajectory import validate,sha256,coefficients,grade_chapter02
from notebook_course.v8.contract import save_json
from verify_course_run import cleanup_tagged

class PauseTimeout(TimeoutError):
    def __init__(self,message,diagnostics):
        super().__init__(message)
        self.diagnostics=dict(diagnostics)


class DisplayCompletionError(Exception):
    """Internal control flow: close a completed run before evaluating evidence."""


def pause_owned_simulator(master_uri, log_directory, timeout=5.,clock_timeout=1.,stable_window=.25):
    """Pause only physics, retaining the completed node's ROS/XMLRPC APIs."""
    from xmlrpc.client import ServerProxy,Transport
    import rospy
    from std_msgs.msg import Bool
    started=time.monotonic();deadline=started+timeout
    diagnostics=dict(request_timeout_s=timeout,clock_timeout_s=clock_timeout,
                     stable_window_s=stable_window,clock_changes_after_ack=0)
    class BoundedTransport(Transport):
        def make_connection(self,host):
            remaining=deadline-time.monotonic()
            if remaining<=0:raise TimeoutError('定位本次仿真节点超时')
            connection=super().make_connection(host)
            connection.timeout=min(2.,remaining)
            return connection
    with ServerProxy(master_uri,transport=BoundedTransport()) as master:
        code,message,uri=master.lookupNode('/v8_record_gate','/quadrotor_simulator_so3')
    if code!=1:raise RuntimeError('无法找到本次仿真节点：'+str(message))
    with ServerProxy(uri,transport=BoundedTransport()) as simulator:
        code,message,pid=simulator.getPid('/v8_record_gate')
    if code!=1:raise RuntimeError('无法冻结本次仿真进程：'+str(message))
    proc=Path('/proc')/str(pid)
    tag=('ROS_LOG_DIR='+str(log_directory)).encode()
    if tag not in (proc/'environ').read_bytes().split(b'\0') or b'quadrotor_simulator_so3' not in (proc/'cmdline').read_bytes():
        raise RuntimeError('拒绝冻结不属于本次会话的仿真进程')
    acknowledged=threading.Event()
    ack_received=[]
    def receive_ack(message):
        if message.data and not acknowledged.is_set():
            ack_received.append(time.monotonic());acknowledged.set()
    prefix='/quadrotor_simulator_so3/'
    subscriber=rospy.Subscriber(prefix+'debug_paused',Bool,receive_ack,queue_size=1)
    publisher=rospy.Publisher(prefix+'debug_pause',Bool,queue_size=1,latch=True)
    try:
        # The simulator acknowledges only after its current SO3 transaction
        # completes and its truth stream is flushed, before another integration.
        while not acknowledged.is_set():
            if rospy.is_shutdown():raise RuntimeError('等待暂停确认期间 ROS 已关闭')
            if time.monotonic()>deadline:
                diagnostics.update(phase='request',request_wall_s=time.monotonic()-started)
                raise PauseTimeout('原仿真器未在请求期限内确认物理暂停',diagnostics)
            if publisher.get_num_connections():publisher.publish(Bool(data=True))
            acknowledged.wait(.02)
        diagnostics['request_wall_s']=ack_received[0]-started
        if ack_received[0]>deadline:
            diagnostics['phase']='request'
            raise PauseTimeout('物理暂停确认到达时已超过请求期限',diagnostics)
        # Drain any already in-flight /clock messages, then observe a fixed
        # clock using wall time. rospy.sleep would never finish while paused.
        # This phase gets its own finite budget: a valid late acknowledgement
        # must still leave a complete observation window for a constant clock.
        clock_started=time.monotonic();clock_deadline=clock_started+clock_timeout
        stamp=rospy.Time.now().to_nsec();stable_since=clock_started
        while time.monotonic()-stable_since<stable_window:
            if rospy.is_shutdown():raise RuntimeError('验证暂停时钟期间 ROS 已关闭')
            if time.monotonic()>clock_deadline:
                diagnostics.update(phase='clock',clock_observation_wall_s=time.monotonic()-clock_started,
                                   last_simulation_time_ns=stamp)
                raise PauseTimeout('暂停确认后未观察到连续 %.3f 秒的固定时钟（记录到 %d 次变化）' %
                                   (stable_window,diagnostics['clock_changes_after_ack']),diagnostics)
            time.sleep(.01)
            current=rospy.Time.now().to_nsec()
            if current!=stamp:
                diagnostics['clock_changes_after_ack']+=1
                stamp=current;stable_since=time.monotonic()
        return dict(pid=pid,mechanism='terminal_physics_pause',ack_topic=prefix+'debug_paused',
                    simulation_time_ns=stamp,clock_stable_wall_s=time.monotonic()-stable_since,
                    **diagnostics)
    finally:
        subscriber.unregister();publisher.unregister()

def write_reference(path, rows):
    with path.open('w') as stream:
        writer=csv.writer(stream)
        writer.writerow(['t','x','y','z','vx','vy','vz','ax','ay','az','yaw','yaw_dot'])
        writer.writerows(rows)

def main():
    p=argparse.ArgumentParser();p.add_argument('--map',type=Path,required=True)
    p.add_argument('--trajectory',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--socket',required=True);p.add_argument('--profile',default='challenge')
    p.add_argument('--rviz',action='store_true');p.add_argument('--realtime-factor',type=float,default=2)
    p.add_argument('--hold-rviz',action='store_true',help='完成后保留最终ROS场景，直到输出目录出现stop文件')
    p.add_argument('--lockstep',action='store_true')
    p.add_argument('--record-rviz',action='store_true',help='记录本次 RViz 的真实画面和仿真时间')
    p.add_argument('--wait-start',action='store_true',help='调试时等待原生 rosparam 命令开始飞行')
    p.add_argument('--timeout',type=float,default=90)
    a=p.parse_args()
    if a.hold_rviz and not a.rviz:p.error('--hold-rviz 需要 --rviz')
    if a.record_rviz and not a.rviz:p.error('--record-rviz 需要 --rviz')
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
    record=json.loads(a.trajectory.read_text());spec=json.loads(a.map.read_text())
    # Teacher-owned arithmetic, independent of any checks/metrics in the input.
    requirements=grade_chapter02(record,spec,map_sha256=sha256(a.map))
    save_json(out/'requirements.json',requirements)
    try:
        check=validate(record,spec,sha256(a.map))
    except (ValueError,TypeError,KeyError) as error:
        save_json(out/'metrics.json',dict(status='failed',metrics=None,reason=str(error)))
        return 2
    # Whitelist the wire message fields before the ROS publisher sees them.
    source=record['trajectory']; keys=('num_order','num_segment','coef_x','coef_y','coef_z','time','order')
    canonical=dict(trajectory={k:source[k] for k in keys})
    canonical['trajectory'].update(start_yaw=0.,final_yaw=0.,mag_coeff=1.,action=1,trajectory_id=1,debug_info='v8 validated reference')
    from notebook_course.v8.trajectory import evaluate
    times,_=coefficients(record)
    # Display only search/path points actually carried by the planning artifact.
    # Polynomial endpoints are not evidence of an A* search.
    import numpy as np
    for key in ('astar_path','waypoint_path'):
        points=np.asarray(record.get(key,[]),dtype=float)
        if points.size==0:canonical[key]=[];continue
        if points.ndim!=2 or points.shape[1]!=3 or len(points)>10000 or not np.isfinite(points).all():
            raise ValueError('无效的路径显示数据：'+key)
        canonical[key]=points.tolist()
    reference=out/'accepted-trajectory.json';reference.write_text(json.dumps(canonical,allow_nan=False))
    with socket.socket() as available:available.bind(('127.0.0.1',0));port=available.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:'+str(port),ROS_IP='127.0.0.1',ROS_LOG_DIR=str(out/'roslogs'))
    (out/'ros-env.sh').write_text('source /mrpc-data/engine/devel/setup.bash\nexport ROS_MASTER_URI='+os.environ['ROS_MASTER_URI']+'\nexport ROS_IP=127.0.0.1\n')
    import rospy,rosgraph
    from quadrotor_msgs.msg import PositionCommand
    command=['roslaunch','-p',str(port),'trajectory_generator','demo.launch',
             'fixed_map:='+str(a.map.resolve()),'reference_file:='+str(reference),
             'external_controller_socket:='+a.socket,
             'truth_log:='+str(out/('truth-live.csv' if a.hold_rviz else 'truth.csv')),
             'model_profile:='+a.profile,'use_rviz:='+str(a.rviz).lower(),
             'assessment_lockstep:='+str(a.lockstep).lower(),
             'simulation_rate:=2000','realtime_factor:='+str(a.realtime_factor),'sensing_horizon:=25']
    if a.hold_rviz:command.append('debug_physics_pause_enabled:=true')
    if a.wait_start:command += ['disturbance_log:='+str(out/'disturbance.csv'),'assessment_startup_timeout:=620']
    for i,axis in enumerate('xyz'):
        command+=['start_'+axis+':='+str(spec['start'][i]),'map_size_'+axis+':='+str(spec['size'][i])]
    rows=[];process=None;recording=None;record_log=None;started=time.monotonic();error=None;paused_pid=None;report=None;display_warning=None
    rows_lock=threading.Lock();reference_open=threading.Event();reference_open.set();subscriber=None
    def finish_reference():
        if subscriber is not None:subscriber.unregister()
        # A callback already dispatched before unregister may still finish.
        # Freeze acceptance and copy under the same lock used by that callback.
        with rows_lock:
            reference_open.clear()
            return list(rows)
    context=dict(schema='mrpc-v8-ros-run-1',map_id=spec['id'],map_sha256=sha256(a.map),
                 trajectory_sha256=sha256(a.trajectory),profile=a.profile,model_source='teacher_fixed',
                 start_s=5.,command=command,trajectory_check=check,master_uri=os.environ['ROS_MASTER_URI'])
    context.update(assessment_lockstep=a.lockstep,realtime_factor=a.realtime_factor)
    (out/'run-context.json').write_text(json.dumps(context,indent=2,ensure_ascii=False))
    def interrupt(*unused):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt);signal.signal(signal.SIGINT,interrupt)
    try:
        with (out/'launch.log').open('w') as log:
            process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            while not rosgraph.is_master_online():
                if process.poll() is not None or time.monotonic()-started>25:raise RuntimeError('ROS master 启动失败')
                time.sleep(.05)
            while True:
                try:
                    if rosgraph.Master('/v8_record_gate').getParam('/use_sim_time'):break
                except Exception:pass
                if time.monotonic()-started>25:raise RuntimeError('未建立仿真时钟')
                time.sleep(.05)
            rospy.init_node('v8_trusted_recorder',disable_signals=True)
            if a.record_rviz:
                record_log=(out/'rviz-recording.log').open('w')
                recording=subprocess.Popen(['python3',str(ROOT/'notebook_course/v8/capture_rviz.py'),
                    '--log-directory',str(out/'roslogs'),'--output',str(out/'rviz-frames'),
                    '--fps','10','--start','5','--end',str(5.+check['duration_s']+2.5)],
                    stdout=record_log,stderr=subprocess.STDOUT)
            def reference_sample(m):
                row=[m.header.stamp.to_sec(),m.position.x,m.position.y,m.position.z,
                     m.velocity.x,m.velocity.y,m.velocity.z,m.acceleration.x,m.acceleration.y,m.acceleration.z,m.yaw,m.yaw_dot]
                with rows_lock:
                    if reference_open.is_set():rows.append(row)
            subscriber=rospy.Subscriber('/traj_server/position_command',PositionCommand,reference_sample,queue_size=1000)
            if a.lockstep:
                while subscriber.get_num_connections()<1:
                    if process.poll() is not None or time.monotonic()-started>25:raise RuntimeError('轨迹服务器连接失败')
                    time.sleep(.01)
                if a.wait_start:
                    rospy.set_param('/mrpc_student_start',False)
                    rospy.set_param('/mrpc_record_duration',int(10.+check['duration_s'])+1)
                    save_json(out/'ros-ready.json',dict(master_uri=os.environ['ROS_MASTER_URI']))
                    wait_deadline=time.monotonic()+600
                    while not rospy.get_param('/mrpc_student_start',False):
                        if (out/'stop').exists():raise RuntimeError('已结束本次调试会话')
                        if process.poll() is not None:raise RuntimeError('调试节点提前退出')
                        if time.monotonic()>wait_deadline:raise TimeoutError('等待调试启动超过10分钟')
                        time.sleep(.05)
                    started=time.monotonic()
                rospy.set_param('/mrpc_assessment_recorder_ready',True)
            deadline=5.+check['duration_s']+5.1
            if a.wait_start:deadline=int(10.+check['duration_s'])+1.2
            while rospy.Time.now().to_sec()<deadline:
                if (out/'stop').exists():raise RuntimeError('已结束本次调试会话')
                if process.poll() is not None:raise RuntimeError('ROS 节点提前退出，见 launch.log')
                if time.monotonic()-started>a.timeout:raise TimeoutError('完整飞行达到墙钟上限')
                if a.rviz and rospy.Time.now().to_sec()>5.+.7*check['duration_s'] and not (out/'rviz-capture.log').exists():
                    with (out/'rviz-capture.log').open('w') as capture_log:
                        try:
                            subprocess.run(['python3',str(ROOT/'notebook_course/v8/capture_rviz.py'),
                                            '--log-directory',str(out/'roslogs'),'--output',str(out/'rviz.png')],
                                           stdout=capture_log,stderr=subprocess.STDOUT,timeout=10)
                        except subprocess.TimeoutExpired:
                            capture_log.write('截图超时；不影响飞行记录或RViz会话。\n')
                time.sleep(.01)
            if a.wait_start:
                # Native rosbag --duration closes using simulation time. Leave
                # the ROS master alive until its writer has flushed the bag.
                active=Path('/tmp/m0-demo.bag.active')
                for _ in range(600):
                    if not active.exists():break
                    time.sleep(.05)
                if active.exists():raise RuntimeError('rosbag尚未关闭；见diagnostics/rosbag.log')
                import rosbag
                with rosbag.Bag('/tmp/m0-demo.bag') as bag:
                    topic_info=bag.get_type_and_topic_info().topics
                    expected=('/visual_slam/odom','/traj_server/position_command','/so3_cmd')
                    if any(topic not in topic_info or topic_info[topic].message_count<2 for topic in expected):
                        raise RuntimeError('录包缺少状态、参考或控制指令；见 diagnostics/rosbag.log')
                    save_json(out/'rosbag-summary.json',dict(topics={topic:topic_info[topic].message_count for topic in expected},
                        start_s=bag.get_start_time(),end_s=bag.get_end_time()))
                shutil.copyfile('/tmp/m0-demo.bag','/mrpc-data/diagnostics/m0-demo.bag')
            if a.hold_rviz:
                # The recorder has passed the fixed observation deadline. Pause
                # physics before waiting for a human, so logs and metrics cannot
                # keep changing while the student inspects the final scene.
                try:
                    pause_state=pause_owned_simulator(os.environ['ROS_MASTER_URI'],out/'roslogs')
                except Exception as pause_error:
                    # The complete assessment window has already been recorded.
                    # Stop this owned ROS session normally, then evaluate its
                    # closed truth file. A display failure is not a flight score.
                    display_warning=type(pause_error).__name__+': '+str(pause_error)
                    context.update(display_state='closing_after_pause_error',display_warning=display_warning,
                                   physics_pause_error=getattr(pause_error,'diagnostics',{}))
                    print('最终场景未能保留，将关闭本次显示并校验已完成的飞行记录：'+display_warning,flush=True)
                    pause_state=None
                if pause_state is None:
                    # Leave the try block through normal cleanup; never copy a
                    # still-changing live stream or create a false hold-ready.
                    raise DisplayCompletionError()
                paused_pid=pause_state['pid']
                frozen_reference=finish_reference()
                # GUI runs log to a separate live file from startup. Avoid
                # renaming an open NTFS/DrvFS file: publish a closed, immutable
                # byte-for-byte snapshot instead. A final shutdown callback may
                # append only to the live log, never to returned evidence.
                shutil.copyfile(out/'truth-live.csv',out/'truth-frozen.tmp')
                (out/'truth-frozen.tmp').replace(out/'truth.csv')
                write_reference(out/'reference-frozen.tmp',frozen_reference)
                (out/'reference-frozen.tmp').replace(out/'reference.csv')
                from notebook_course.v8.metrics import summarize
                report=summarize(out/'truth.csv',record,spec,reference_csv=out/'reference.csv')
                save_json(out/'metrics.json',report)
                context.update(status='recorded',recording_wall_s=time.monotonic()-started,
                               display_state='holding_final_scene',paused_simulator_pid=paused_pid,
                               physics_pause=pause_state,
                               evidence_freeze='physics paused with ROS APIs alive; immutable truth.csv and reference.csv')
                save_json(out/'run-context.json',context)
                save_json(out/'hold-ready.json',dict(status='holding_final_scene',metric_status=report['status'],
                          recording_wall_s=context['recording_wall_s'],simulation_time_s=rospy.Time.now().to_sec(),
                          physics_pause=pause_state))
                print('飞行记录完成；RViz保留最终场景，直到lab.stop_debug()或下一次运行。',flush=True)
                while not (out/'stop').exists():
                    if process.poll() is not None:raise RuntimeError('保留场景期间ROS进程退出')
                    time.sleep(.1)
    except DisplayCompletionError:
        pass
    except BaseException as exc:
        error=type(exc).__name__+': '+str(exc)
    finally:
        if recording is not None:
            if recording.poll() is None:
                recording.terminate()
                try:recording.wait(timeout=3)
                except subprocess.TimeoutExpired:recording.kill();recording.wait()
            context['rviz_recording_exit_code']=recording.returncode
        if record_log is not None:record_log.close()
        if process and process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=8)
            except subprocess.TimeoutExpired:pass
        remaining=cleanup_tagged(out/'roslogs')
        if remaining and error is None:error='本次 ROS 会话仍有残留进程，不能冻结有效记录'
        frozen_reference=finish_reference()
        if report is None:write_reference(out/'reference.csv',frozen_reference)
        context.update(wall_s=time.monotonic()-started,remaining_owned_pids=remaining,error=error,status='failed' if error or remaining else 'recorded')
        if paused_pid is not None:context['display_state']='closed'
        (out/'run-context.json').write_text(json.dumps(context,indent=2,ensure_ascii=False))
    if error:raise RuntimeError(error)
    from notebook_course.v8.metrics import summarize
    if report is None:
        if display_warning:
            shutil.copyfile(out/'truth-live.csv',out/'truth-frozen.tmp')
            (out/'truth-frozen.tmp').replace(out/'truth.csv')
        report=summarize(out/'truth.csv',record,spec,reference_csv=out/'reference.csv')
        if display_warning:
            report.update(display_warning=display_warning,display_state='closed_after_pause_error')
            context.update(display_state='closed_after_pause_error',evidence_freeze='ROS session closed; truth and reference independently validated')
            save_json(out/'run-context.json',context)
        (out/'metrics.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(json.dumps(report,ensure_ascii=False),flush=True)
    return 0 if report['status']=='passed' else 2

if __name__=='__main__':raise SystemExit(main())
