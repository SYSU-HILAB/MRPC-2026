"""Run the course experiments and local self-checks in Docker."""
import argparse
import cmath
import csv
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import time
import uuid
from concurrent.futures import ThreadPoolExecutor

from . import runtime, lifecycle
from .contract import save_json,read_json,digest,hash_object,complete_chapter02,chapter02_checks

ROOT=Path(__file__).resolve().parents[2]
COURSE=ROOT/'notebook_course/v8'

def container_path(path,data):
    path=Path(path).resolve();data=Path(data).resolve()
    for base,mount in ((data,Path('/mrpc-data')),(ROOT,Path('/home/ros1_ws'))):
        try:return str(mount/path.relative_to(base))
        except ValueError:pass
    raise ValueError('运行文件必须位于本课程或本次数据目录：'+str(path))

def ipc_directory():
    path=Path('/ipc') if os.environ.get('MRPC_HOST_IPC') else Path('/tmp')/('mrpc-v8-ipc-'+str(os.getuid()))
    path.mkdir(mode=0o700,parents=True,exist_ok=True)
    return path

def docker(data,command,log,*,gui=False,timeout=600,setup=True):
    data=Path(data).resolve();data.mkdir(parents=True,exist_ok=True)
    log=Path(log);log.parent.mkdir(parents=True,exist_ok=True)
    name='mrpc-v8-engine-'+uuid.uuid4().hex[:12]
    args=['docker','run','--rm','--name',name,'--label','mrpc.v8.engine=true','--network','none',
          '--cpus','4','--memory','3g','--pids-limit','256','--cap-drop','ALL','--security-opt','no-new-privileges',
          '--read-only','--tmpfs','/tmp:rw,nosuid,size=256m',
          '--user',str(os.getuid())+':'+str(os.getgid()),
          '--mount','type=bind,src='+runtime.host_path(ROOT)+',dst=/home/ros1_ws,readonly',
          '--mount','type=bind,src='+runtime.host_path(data)+',dst=/mrpc-data',
          '--mount','type=bind,src='+runtime.host_path(ipc_directory())+',dst=/ipc',
          '-e','PYTHONDONTWRITEBYTECODE=1','-e','HOME=/tmp','-e','ROS_HOME=/tmp/ros',
          '-e','DISABLE_ROS1_EOL_WARNINGS=1','--workdir','/home/ros1_ws']
    args += lifecycle.worker_options(data)
    if gui:
        args+=runtime.gui_docker_args()
    pre='source /opt/ros/noetic/setup.bash\n'
    if setup:pre+='source /mrpc-data/engine/devel/setup.bash\n'
    args += [runtime.IMAGE,*lifecycle.guarded(['bash','-c',pre+'exec '+shlex.join([str(x) for x in command])])]
    save_json(log.with_suffix('.container.json'),dict(name=name,command=command))
    if gui:
        print('调试容器：'+name+'；保留与清理由本次实验入口管理。',flush=True)
        print('另开终端进入：docker exec -it '+name+' bash',flush=True)
        print('进入后 source /mrpc-data/engine/devel/setup.bash；ROS_MASTER_URI 见本次目录的 ros-env.sh。',flush=True)
    started=time.monotonic()
    with log.open('w') as stream:
        try:
            code=subprocess.run(args,stdout=stream,stderr=subprocess.STDOUT,timeout=timeout).returncode
        finally:
            subprocess.run(['docker','rm','-f',name],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    if code:
        raise RuntimeError('运行失败（退出码 %d），日志：%s\n%s' % (code,log,log.read_text(errors='replace')[-2500:]))
    return dict(wall_s=time.monotonic()-started,container=name)

def prepare_engine(data,planner=None):
    data=Path(data).resolve();data.mkdir(parents=True,exist_ok=True)
    lock=(data/'engine.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX)
    try:
        command=['python3','-m','notebook_course.v8.engine','--data','/mrpc-data/engine']
        if planner:
            copied=data/'planner-source/planner.inc';copied.parent.mkdir(exist_ok=True)
            shutil.copyfile(planner,copied);command+=['--planner',container_path(copied,data)]
        docker(data,command,data/'engine-build.log',timeout=900,setup=False)
        return read_json(data/'engine/engine.json')
    finally:fcntl.flock(lock,fcntl.LOCK_UN);lock.close()

def run_flight(data,output,trajectory,controller,parameters,map_id,*,stage='03',gui=False,profile='challenge',prepared=False,gui_session=None,record_rviz=False,wait_start=False):
    data=Path(data).resolve();out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
    copied=out/'input-trajectory.json';shutil.copyfile(trajectory,copied)
    if not prepared:prepare_engine(data)
    source=Path(controller).resolve()
    parameters_file=Path(parameters) if isinstance(parameters,(str,Path)) else None
    if stage=='02':
        source=COURSE/'cpp/starter_controller.h'
        parameters={'kp':[2.,2.,2.],'kd':[2.5,2.5,2.5],'kR':[.12,.1307317073,.2185365854],'kOmega':[.045,.0490243902,.0819512195]}
    elif isinstance(parameters,(str,Path)):parameters=read_json(parameters)
    cache=data/'modules'/digest(source)
    module=runtime.compile_module(source,cache,owner_data=data)
    record=dict(stage=stage,map_id=map_id,run_id=out.name,status='not_run',
                controller_source='course_baseline' if stage=='02' else 'student',
                controller_sha256=digest(source),parameters_sha256=hash_object(parameters),
                trajectory_sha256=digest(copied),binary_sha256=module['binary_sha256'],profile=profile,
                model_source='teacher_fixed',metrics=None,wall_s=None)
    # Snapshot binding uses exact submitted JSON bytes, not a reserialized copy.
    if stage!='02' and parameters_file is not None:
        record['parameters_sha256']=digest(parameters_file)
    socket_path=ipc_directory()/('c-'+uuid.uuid4().hex[:12]+'.sock')
    begin=time.monotonic();broker=None;viewer_future=None;viewer_pool=None;holding=False
    try:
        broker=runtime.ControllerBroker(module['executable'],socket_path,parameters,out/'controller',owner_data=data)
        broker.start()
        command=['python3','-m','notebook_course.v8.ros_run','--map',
                 container_path(COURSE/'maps'/(map_id+'.json'),data),
                 '--trajectory',container_path(copied,data),'--output',container_path(out/'flight',data),
                 '--socket','/ipc/'+socket_path.name,'--profile',profile,
                 '--lockstep','--realtime-factor','1' if gui or wait_start else '0']
        if wait_start:command.append('--wait-start')
        if gui:command.append('--rviz')
        if record_rviz:
            if not gui:raise ValueError('RViz 录屏需要 gui=True')
            command.append('--record-rviz')
        if gui and gui_session is not None:
            command.append('--hold-rviz')
            viewer_pool=ThreadPoolExecutor(max_workers=1)
            viewer_future=viewer_pool.submit(docker,data,command,out/'run.log',gui=True,timeout=None)
            # The trusted recorder freezes physics and writes these files before
            # the UI returns. Human viewing time never enters the assessment.
            while not (out/'flight/hold-ready.json').is_file():
                if viewer_future.done():
                    viewer_future.result()
                    break
                if time.monotonic()-begin>(715 if wait_start else 115):
                    raise TimeoutError('飞行未在规定时间内完成，见 '+str(out/'run.log'))
                time.sleep(.05)
            if (out/'flight/hold-ready.json').is_file():
                holding=True
                gui_session.update(output=out/'flight',future=viewer_future,pool=viewer_pool)
        else:
            docker(data,command,out/'run.log',gui=gui,timeout=710 if wait_start else 110)
    except Exception as error:
        record.update(status='worker_error',reason=str(error))
    finally:
        if viewer_future is not None and not holding:
            (out/'flight').mkdir(exist_ok=True)
            (out/'flight/stop').touch()
            try:viewer_future.result(timeout=15)
            except Exception:pass
        if viewer_pool is not None:viewer_pool.shutdown(wait=False)
        if broker:broker.close()
        report=out/'flight/metrics.json'
        if report.is_file():
            result=read_json(report);record.update(result)
        if broker and broker.error:
            record.update(status='timeout' if 'timeout' in broker.error.lower() or 'timed out' in broker.error.lower() else 'worker_error',
                          reason=broker.error,controller_error=broker.error,metrics=None)
        if stage=='02':
            evidence=out/'flight/requirements.json'
            checks=read_json(evidence) if evidence.is_file() else chapter02_checks()
            record['requirement_checks']=complete_chapter02(checks,record)
        record['wall_s']=time.monotonic()-begin
        save_json(out/'result.json',record)
    return record

def grade_rotation(answers):
    """Undo the yaw and check the recovered axes and input vector independently."""
    undo_yaw = cmath.rect(1.0, math.radians(-30))

    def residual(world, body):
        x, y, z = world
        if not all(math.isfinite(v) for v in world):
            raise ValueError('坐标必须是有限数值')
        delta = complex(x, y) * undo_yaw - complex(body[0], body[1])
        # Express the residual in the same frame as the component tolerance.
        xy = delta * undo_yaw.conjugate()
        return max(abs(xy.real), abs(xy.imag), abs(z - body[2]))

    checks = []
    for key in ('rotation_matrix', 'world_vector'):
        value = answers.get(key)
        try:
            if key == 'rotation_matrix':
                if len(value) != 3 or any(len(row) != 3 for row in value):
                    raise ValueError('矩阵应为 3×3')
                axes = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
                error = max(residual(axis, basis) for axis, basis in zip(zip(*value), axes))
            else:
                error = residual(value, (1, 2, 0))
            if not math.isfinite(error):
                error = None
        except (TypeError, ValueError, OverflowError):
            error = None
        passed = error is not None and error <= 1e-6
        checks.append(dict(check_id=key, status='passed' if passed else 'failed',
                           max_abs_error=error, tolerance=1e-6))
    earned = 5 * sum(item['status'] == 'passed' for item in checks)
    return dict(status='passed' if earned == 10 else 'partial', earned=earned, checks=checks)


def model_assessment(data,output,source,answers,*,prepared=False):
    data=Path(data).resolve();out=Path(output);out.mkdir(parents=True,exist_ok=True)
    if not prepared:prepare_engine(data)
    fixed={'rotation':grade_rotation(answers),'dynamics':dict(status='not_run',earned=0)}
    model=dict(status='not_run',earned=0)
    try:
        module=runtime.compile_module(source,data/'model-modules'/digest(source),kind='model',
                dynamics_library=data/'engine/devel/lib/libquadrotor_dynamics.a',owner_data=data)
        checks=[]
        # Public probes: hover and a tilted body with nonzero angular rates.
        # Each observation contains three linear and three angular accelerations.
        cases=[dict(m=1.72,g=9.81,T=16.8732,R=[1,0,0,0,1,0,0,0,1],J=[.00615,.0067,.0112],
                    v=[0,0,0],w=[0,0,0],F=[0,0,0],D=[0,0,0],M=[0,0,0],E=[0,0,0],
                    observation=[0.,0.,0.,0.,0.,0.]),
               dict(m=1.72,g=9.81,T=17.2,R=[0,0,1,0,1,0,-1,0,0],J=[.00615,.0067,.0112],
                    v=[1,-.5,1.142857142857143],w=[.5,-.35,.2],F=[.4,-.2,.15],D=[.056,-.028,.064],
                    M=[.015,-.021,.009],E=[.002,.003,-.002],
                    observation=[10.2,-.1,-9.76,2.815447154471545,-2.611194029850747,.63359375])]
        for i,k in enumerate(cases):
            values=[k['m'],k['g'],k['T'],*k['R'],*k['J'],*k['v'],*k['w'],*k['F'],*k['D'],*k['M'],*k['E']]
            payload=' '.join(format(v,'.17g') for v in values)+'\n'
            result=runtime.run_model(module['executable'],out/('probe-'+str(i)),scenario='probe',probe_input=payload,owner_data=data)
            actual=[float(v) for v in (out/('probe-'+str(i))/'probe.txt').read_text().split()]
            error=max(abs(x-y) for x,y in zip(actual,k['observation'])) if len(actual)==6 else math.inf
            passed=len(actual)==6 and all(math.isfinite(x) for x in actual) and error<=1e-8
            checks.append(dict(check_id='rigid_body_'+str(i),status='passed' if passed else 'failed',
                               actual=actual,max_abs_error=error if math.isfinite(error) else None,tolerance=1e-8))
        fixed['dynamics']=dict(status='passed' if all(c['status']=='passed' for c in checks) else 'failed',earned=5*sum(c['status']=='passed' for c in checks),checks=checks)
        trials=[]
        for name in ('hover','pulse'):
            runtime.run_model(module['executable'],out/name,scenario=name,duration=2.,owner_data=data)
            with (out/name/'state.csv').open() as stream:rows=list(csv.DictReader(stream))
            finite=all(math.isfinite(float(v)) for row in rows for v in row.values())
            end=rows[-1];delta=math.sqrt(sum((float(end[k])-v)**2 for k,v in zip(('x','y','z'),(0,0,2))))
            good=finite and len(rows)==201 and abs(float(end['t'])-2)<1e-6 and (delta<1e-7 if name=='hover' else .01<delta<.8)
            # A useful pulse requires the RHS checks too; zero dynamics must not pass hover alone.
            if name=='pulse':good=good and fixed['dynamics']['status']=='passed'
            trials.append(dict(check_id=name,status='passed' if good else 'failed',final_displacement_m=delta,samples=len(rows)))
        model=dict(status='passed' if all(r['status']=='passed' for r in trials) else 'failed',earned=5*sum(r['status']=='passed' for r in trials),checks=trials)
    except Exception as error:
        fixed['dynamics'].update(reason=str(error));model.update(reason=str(error))
    result=dict(fixed_checks=fixed,model_result=model,runs=[],source_sha256=digest(source))
    save_json(out/'result.json',result)
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--data',type=Path,required=True);p.add_argument('--prepare',action='store_true')
    a=p.parse_args()
    if a.prepare:print(json.dumps(prepare_engine(a.data),ensure_ascii=False))
