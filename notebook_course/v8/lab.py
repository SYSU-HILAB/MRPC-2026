"""Notebook guide to the real ROS project and immutable submission attempts."""
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import os
import hashlib
import re
import shlex
from pathlib import Path
import shutil
import time
import uuid

from . import contract as c,runner
from . import planning
from .deployment import data_locations


def _flight_summary(run):
    values = run.get('metrics')
    if run['status'] != 'passed' or not values:
        return '{} 未通过 · {}'.format(run['map_id'], run.get('reason') or run['status'])
    metrics = tuple(values[key] for key in c.METRICS)
    return run['map_id'] + ' 通过 · 用时 %.2f s，位置 %.4f m，速度 %.4f m/s，姿态 %.4f rad' % metrics


def _show_planning_checks(checks):
    """Keep local feedback independent of the batch grader's provisional weights."""
    labels = {'path_valid': '路径有效', 'continuity': '轨迹连续',
              'motion_bounds': '运动约束', 'trajectory_safety': '轨迹安全',
              'flight_success': '仿真飞行'}
    statuses = {'passed': '通过', 'failed': '未通过', 'not_run': '未运行'}
    passed = sum(item['status'] == 'passed' for item in checks.values())
    print(f'第二章检查通过 {passed}/{len(checks)} 项')
    for name, item in checks.items():
        status = statuses.get(item['status'], item['status'])
        print('  ', labels.get(name, name), status, item.get('reason', ''))


class CourseLab:
    def __init__(self,root,student_id=None):
        self.root=Path(root).resolve()
        self.work=self.root/'notebook_course/v8'
        identifier=hashlib.sha256(str(self.root).encode()).hexdigest()[:12]
        default_data,_=data_locations(identifier)
        self.data=Path(os.environ.get('MRPC_V8_DATA',str(default_data))).resolve()
        self.data.mkdir(parents=True,exist_ok=True)
        for name in ('answers.json','parameters.json'):
            if not (self.work/name).exists():shutil.copyfile(self.work/'student'/name,self.work/name)
        self.identity=self.data/'identity.json'
        if student_id is not None:
            c._student_id(student_id)
            if self.identity.exists() and c.read_json(self.identity)['student_id']!=student_id:
                raise ValueError('学号首次运行后已绑定本数据目录，请勿直接修改。请保留原学号，或用 lab = CourseLab(ROOT) 读取；更换学号请在启动时用 --data-dir 指定新目录。')
            c.save_json(self.identity,dict(student_id=student_id))
        if not self.identity.exists():raise ValueError('请先运行第一章，填写自己的学号。')
        self.student_id=c.read_json(self.identity)['student_id']
        self.snapshots=self.data/'snapshots'
        self.pool=ThreadPoolExecutor(max_workers=1)
        self.debug=[]
        print('当前学号：'+self.student_id+'；实验数据目录：'+runner.runtime.host_path(self.data))

    def _output(self,label):
        return self.data/'runs'/(datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+label+'-'+uuid.uuid4().hex[:6])

    def _inputs(self,out):
        target=out/'inputs';target.mkdir(parents=True,exist_ok=True)
        for name in c.BASE_FILES+c.LEARNING_FILES:
            source=self.work/name
            if source.is_file():
                dest=target/name;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(source,dest)
        return target

    def save_answers(self,rotation_matrix,world_vector):
        def plain(value):return value.tolist() if hasattr(value,'tolist') else value
        values=dict(rotation_matrix=plain(rotation_matrix),world_vector=plain(world_vector))
        c.validate_answers(values);c.save_json(self.work/'answers.json',values)
        result=runner.grade_rotation(values)
        print('旋转与坐标转换自测：',result['earned'],'/ 10；容差 1e-6。')
        return result

    def set_parameters(self,kp=None,kd=None,kR=None,kOmega=None):
        value=c.read_json(self.work/'parameters.json')
        for key,vector in dict(kp=kp,kd=kd,kR=kR,kOmega=kOmega).items():
            if vector is not None:value[key]=list(vector)
        c.validate_parameters(value)
        c.save_json(self.work/'parameters.json',value);return value

    def restore_controller(self,record):
        """Restore the exact code AND gains used in a previous local flight."""
        inputs=Path(record['output']).resolve()/'inputs'
        try:inputs.relative_to((self.data/'runs').resolve())
        except ValueError:raise ValueError('请选择本数据目录中的运行记录')
        source=inputs/'student/controller.h';parameters=inputs/'parameters.json'
        if (c.digest(source)!=record.get('controller_sha256') or
                c.digest(parameters)!=record.get('parameters_sha256')):
            raise ValueError('记录中的源码或参数已改变，不能恢复该方案')
        value=c.read_json(parameters);c.validate_parameters(value)
        shutil.copyfile(source,self.work/'student/controller.h')
        shutil.copyfile(parameters,self.work/'parameters.json')
        print('已恢复该次运行的 student/controller.h 和 parameters.json。')
        return value

    def check_outer_loop(self):
        from . import learning
        source=self.work/'student/controller.h'
        result=learning.check_outer_loop(source,self.data,self._output('outer-loop-check'))
        for case in result['checks']:print(case['check_id'],case['status'],case.get('reason',''))
        if result['status']=='passed':
            print('3A–3C 自测通过。请继续试飞。')
        else:print('基础位置与速度环检查未通过：',result.get('reason') or '检查上方失败用例')
        return result

    def compare_flights(self,records,*,same_reference=True,compare_profiles=False):
        from . import teaching_plots
        return teaching_plots.flights(records,same_reference=same_reference,compare_profiles=compare_profiles)

    def report_tracking(self,record):
        """Print position, velocity, and attitude tracking error for one flight."""
        from . import teaching_plots
        return teaching_plots.report_tracking(record)

    def planning_parameters(self,map_id=None):
        path=self.work/'planning.json'
        saved=c.read_json(path) if path.is_file() else dict(default={},maps={})
        value=dict(saved.get('default',{}))
        if map_id is not None:value.update(saved.get('maps',{}).get(map_id,{}))
        return planning.validate_config(value)

    def set_planning(self,*,map_id=None,**changes):
        if map_id is not None and map_id not in ('M0','M1','M2','M3','M4','M5'):
            raise ValueError('地图编号为 M0–M5')
        value=self.planning_parameters(map_id);value.update(changes)
        value=planning.validate_config(value)
        path=self.work/'planning.json'
        saved=c.read_json(path) if path.is_file() else dict(default={},maps={})
        if map_id is None:saved['default']=value
        else:saved.setdefault('maps',{})[map_id]=value
        c.save_json(path,saved)
        print('已设置 '+(map_id or '通用')+' 规划参数：',value)
        print('参数文件：'+runner.runtime.host_path(path)+'；下一次规划或五图实验自动生效。')
        return value

    def _snapshot(self,stage,inputs,record,out):
        meta=c.create_snapshot(inputs,self.snapshots,stage,record,student_id=self.student_id)
        c.save_json(out/'snapshot-link.json',dict(snapshot_id=meta['snapshot_id']))
        print('已保存运行快照：'+meta['snapshot_id']+'；可用 history / select 选择本章提交。')
        return meta

    def model(self,gui=False):
        out=self._output('model');inputs=self._inputs(out)
        result=runner.model_assessment(self.data,out/'model',inputs/'student/dynamics.h',c.read_json(inputs/'answers.json'))
        meta=self._snapshot('01',inputs,result,out)
        print('数学题：',sum(x['earned'] for x in result['fixed_checks'].values()),'/ 20；原模型实验：',result['model_result']['earned'],'/ 10')
        print('实际状态 CSV：'+str(out/'model/pulse/state.csv'))
        result.update(snapshot_id=meta['snapshot_id'],output=str(out));return result

    def source_location(self):
        project=self.data/'engine/project'
        host_root=runner.runtime.host_path(self.root)
        print('作业目录：'+host_root)
        print('在该目录运行 git status / git diff -- notebook_course/v8/student，查看自己的 C++ 改动。')
        print('修改文件：'+str(self.work/'student'))
        print('可编辑的原 ROS 源码：'+runner.runtime.host_path(self.root/'src'))
        print('规划参数：'+runner.runtime.host_path(self.work/'planning.json'))
        print('自动生成的构建副本（不要在此修改源码）：'+str(project))
        print('构建日志：'+str(self.data/'engine-build.log'))
        print('实际构建：catkin_make --build /mrpc-data/engine/build -DCATKIN_DEVEL_PREFIX=/mrpc-data/engine/devel -j2')
        print('规划节点：trajectory_generator_node；控制节点：so3_control；原仿真节点：quadrotor_simulator_so3')
        print('运行 launch、ROS_MASTER_URI 及连接命令记录在每次 runs 目录；gui=True 时可用 docker exec 进入仍在运行的会话。')
        return str(project)

    def prepare_workspace(self,planner=False):
        """Synchronize sources; the following Notebook cell runs catkin itself."""
        command=['python3','-m','notebook_course.v8.engine','--data','/mrpc-data/engine','--prepare-only']
        if planner:
            copied=self.data/'planner-source/planner.inc';copied.parent.mkdir(exist_ok=True)
            shutil.copyfile(self.work/'student/planner.inc',copied)
            command+=['--planner',runner.container_path(copied,self.data)]
        runner.docker(self.data,command,self.data/'workspace-prepare.log',setup=False,timeout=60)
        print('工作空间已准备；请执行下方 catkin_make 编译单元。')
        if planner:print('A* 填空更新到：src/trajectory_generator/src/Astar_searcher.cpp')

    def _ros_environment(self,out):
        out=Path(out)
        container_file=out/'run.container.json'
        if not container_file.exists():container_file=out.parent/'run.container.json'
        container=c.read_json(container_file)['name']
        env=dict(ROS_CONTAINER=container,ROS_SESSION_ENV=runner.container_path(out/'ros-env.sh',self.data))
        (self.data/'active-ros-session.env').write_text(''.join(k+'='+shlex.quote(v)+'\n' for k,v in env.items()))

    def _plan(self,map_id,inputs,out,gui,config):
        if map_id not in ('M0','M1','M2','M3','M4','M5'):raise ValueError('地图编号为 M0–M5')
        runner.prepare_engine(self.data,inputs/'student/planner.inc')
        out.mkdir(parents=True,exist_ok=True)
        c.save_json(out/'requested-planning.json',config)
        command=['python3','-m','notebook_course.v8.ros_plan','--map',
                 runner.container_path(self.work/'maps'/(map_id+'.json'),self.data),
                 '--output',runner.container_path(out,self.data),'--planner',
                 runner.container_path(inputs/'student/planner.inc',self.data),
                 '--config',runner.container_path(out/'requested-planning.json',self.data)]
        if gui:command.append('--rviz')
        if gui:
            future=self.pool.submit(runner.docker,self.data,command,out/'run.log',gui=True,timeout=None)
            self.debug.append((out,future))
            c.save_json(self.data/'debug-session.json',dict(output=str(out)))
            started=time.monotonic()
            while not (out/'planning-result.json').is_file():
                if future.done():future.result();raise RuntimeError('没有生成轨迹，见 '+str(out/'run.log'))
                if time.monotonic()-started>60:raise TimeoutError('规划等待超时，见 '+str(out/'run.log'))
                time.sleep(.1)
            container=c.read_json(out/'run.container.json')['name']
            self._ros_environment(out)
            print('RViz 会话保留；另开终端连接：')
            print('docker exec -it '+container+' bash --rcfile '+runner.container_path(out/'ros-env.sh',self.data))
            print('进入后可运行 rosnode list、rostopic list、rostopic echo -n 1 /trajectory_generator_node/trajectory；结束请运行 lab.stop_debug()。')
            check=c.read_json(out/'planning-result.json')
            if check['status']!='passed':raise ValueError(check['reason']+'；RViz 保留失败曲线供检查，完成后运行 lab.stop_debug()。')
        else:runner.docker(self.data,command,out/'run.log',timeout=70)
        return out/'artifact.json'

    def plan(self,map_id='M0',gui=False,**planning_changes):
        self.stop_debug()
        if planning_changes:self.set_planning(map_id=map_id,**planning_changes)
        config=self.planning_parameters(map_id)
        out=self._output('plan-'+map_id);inputs=self._inputs(out)
        artifact=self._plan(map_id,inputs,out/'planning',gui,config)
        destination=self.work/'trajectories'/(map_id+'.json');destination.parent.mkdir(exist_ok=True)
        shutil.copyfile(artifact,destination)
        record=c.read_json(artifact)
        print('原工程已生成 '+map_id+' 轨迹；时间 %.3f s；连续安全检查通过。'%record['checks']['duration_s'])
        print('将交给控制器的文件：'+str(destination))
        print('实际规划参数与导数上界：',record.get('planning',record.get('planning_config')))
        return record

    def _chosen_snapshot(self,stage):
        selection=self.snapshots/'selection.json'
        if not selection.is_file():return None
        return c.read_json(selection).get('stages',{}).get(stage)

    def _latest_passed_snapshot(self,stage,map_id):
        rows=[]
        for row in c.list_snapshots(self.snapshots):
            if row.get('stage')!=stage or row.get('status')=='invalid':continue
            if row.get('course_version')!=c.COURSE_VERSION:continue
            runs=row.get('preview',{}).get('runs',[])
            passed=any(run.get('map_id')==map_id and run.get('status')=='passed' for run in runs)
            trajectory=self.snapshots/row['snapshot_id']/'trajectories'/(map_id+'.json')
            if passed and trajectory.is_file():rows.append(row)
        if not rows:return None
        return max(rows,key=lambda row:row.get('created_at') or '')['snapshot_id']

    def freeze_reference(self,map_id='M0',*,selected_stage=None):
        source=self.work/'trajectories'/(map_id+'.json')
        if selected_stage is not None:
            stage=c._stage(selected_stage)
            selected=self._chosen_snapshot(stage)
            if selected is None:
                selected=self._latest_passed_snapshot(stage,map_id)
                if selected is None:
                    raise ValueError('第'+stage+'章没有当前版本的成功运行。请先完成该章飞行；若已有记录，用 lab.select 选定一次。')
                c.select_snapshot(self.snapshots,stage,selected)
                print('第'+stage+'章尚未选定提交记录，已采用最近一次成功运行 '+selected+'，并记为该章提交。可用 lab.select 更换。')
            folder=self.snapshots/selected
            meta=c.verify_snapshot(folder)
            if meta['course_version']!=c.COURSE_VERSION:raise ValueError('请重新运行并选择当前版本的记录。')
            source=folder/'trajectories'/(map_id+'.json')
        if not source.is_file():raise ValueError('先在第二章生成 '+map_id+' 轨迹。')
        digest=c.digest(source);target=self.data/'references'/(digest+'.json')
        target.parent.mkdir(exist_ok=True)
        if not target.exists():shutil.copyfile(source,target)
        if c.digest(target)!=digest:raise ValueError('冻结的参考文件已被修改，请重新规划并冻结。')
        print('已冻结 '+map_id+' 参考：'+digest[:12]+'；控制器对照均使用此文件。')
        return dict(path=str(target),sha256=digest,map_id=map_id)

    def fly(self,stage='03',gui=False,profile=None,reference=None,*,_out=None,_wait_start=False):
        stage=str(stage).zfill(2)
        if stage not in ('02','03'):raise ValueError('单图运行用于第二、三章。')
        self.stop_debug();out=_out or self._output('flight-'+stage);inputs=self._inputs(out)
        source=Path(reference['path']) if reference else self.work/'trajectories/M0.json'
        if not source.exists():raise ValueError('先完成第二章 lab.plan()，生成自己的 M0 轨迹。')
        if reference and (reference.get('map_id')!='M0' or c.digest(source)!=reference.get('sha256')):
            raise ValueError('冻结参考的地图或内容已改变；请重新冻结并重新开始对照。')
        target=inputs/'trajectories/M0.json';target.parent.mkdir();shutil.copyfile(source,target)
        actual_profile=profile or c.STAGE_PROFILES[stage]
        if actual_profile not in ('clean','modal10','modal30','propeller','delay','varying',
                                  'baseline','baseline_delay','baseline_varying','challenge'):
            raise ValueError('实验条件无效，请使用本章规定的配置。')
        session={} if gui else None
        try:
            result=runner.run_flight(self.data,out/'flight',target,inputs/'student/controller.h',inputs/'parameters.json','M0',stage=stage,gui=gui,profile=actual_profile,gui_session=session,wait_start=_wait_start)
        except Exception as exc:
            result=dict(stage=stage,map_id='M0',status='compile_error' if 'compile' in str(exc).lower() or '编译' in str(exc) else 'failed',
                        reason=str(exc),metrics=None,profile=actual_profile)
        self._retain_gui(session,result)
        if stage=='02':
            checks=result.get('requirement_checks',c.chapter02_checks())
            result.update(requirement_checks=checks)
            _show_planning_checks(checks)
        if actual_profile!=c.STAGE_PROFILES[stage]:
            print('本次为诊断；本章提交条件为 '+c.STAGE_PROFILES[stage]+'。')
            result['output']=str(out)
            return result
        meta=self._snapshot(stage,inputs,dict(runs=[result]),out)
        print('本次状态：'+result['status']+'；'+str(result.get('metrics') or result.get('reason')))
        result.update(snapshot_id=meta['snapshot_id'],output=str(out));return result

    def start_flight(self,stage='03',gui=True,profile=None,reference=None):
        """Open a ROS session; the student starts recording and flight with ROS CLI."""
        self.stop_debug()
        out=self._output('debug-'+str(stage))
        future=self.pool.submit(self.fly,stage,gui,profile,reference,_out=out,_wait_start=True)
        deadline=time.monotonic()+120
        while not (out/'flight/flight/ros-ready.json').is_file():
            if future.done():
                result=future.result()
                raise RuntimeError(result.get('reason','调试会话未启动'))
            if time.monotonic()>deadline:
                (out/'flight/flight').mkdir(parents=True,exist_ok=True)
                (out/'flight/flight/stop').touch()
                raise TimeoutError('启动超过120秒；见 '+str(out))
            time.sleep(.05)
        self.debug.append((out/'flight/flight',future))
        c.save_json(self.data/'debug-session.json',dict(output=str(out/'flight/flight')))
        self._ros_environment(out/'flight/flight')
        print('ROS 已就绪；运行下一格 rosbag record 和 rosparam set 后开始飞行。')
        return future

    def _current_trajectory(self,map_id,inputs,out):
        """Use exactly the same planned artifact for single-map practice and suites."""
        from .engine import key_for_engine
        candidate=self.work/'trajectories'/(map_id+'.json')
        config=self.planning_parameters(map_id)
        existing=c.read_json(candidate) if candidate.is_file() else {}
        if (existing.get('planner_sha256')==c.digest(inputs/'student/planner.inc') and
            existing.get('engine_source_key')==key_for_engine(self.root) and
            existing.get('planning_config_sha256')==c.hash_object(config)):
            return candidate
        artifact=self._plan(map_id,inputs,out,False,config)
        candidate.parent.mkdir(exist_ok=True)
        shutil.copyfile(artifact,candidate)
        return candidate

    def trial(self,map_id='M1',gui=False):
        """Practice one chapter-four map through the same planner/controller/ROS chain."""
        if map_id not in ('M1','M2','M3','M4','M5'):raise ValueError('第四章单图练习选择 M1–M5。')
        self.stop_debug();out=self._output('trial-'+map_id);inputs=self._inputs(out)
        session={} if gui else None
        try:
            artifact=self._current_trajectory(map_id,inputs,out/'planning')
            target=inputs/'trajectories'/(map_id+'.json');target.parent.mkdir()
            shutil.copyfile(artifact,target)
            result=runner.run_flight(self.data,out/'flight',target,inputs/'student/controller.h',
                inputs/'parameters.json',map_id,stage='04',gui=gui,profile='challenge',gui_session=session)
        except Exception as exc:
            result=dict(stage='04',map_id=map_id,status='failed',reason=str(exc),metrics=None,profile='challenge')
        self._retain_gui(session,result)
        result.update(output=str(out),practice_only=True)
        c.save_json(out/'trial-result.json',result)
        print(_flight_summary(result))
        print('单图试飞只供调试。提交第四章前，请完成一轮五图评测。')
        return result

    def suite(self,gui=False):
        self.stop_debug();out=self._output('suite');inputs=self._inputs(out)
        (inputs/'trajectories').mkdir();runs=[]
        runner.prepare_engine(self.data)
        for map_id in ('M1','M2','M3','M4','M5'):
            print('正在运行 '+map_id,flush=True)
            target=inputs/'trajectories'/(map_id+'.json')
            try:
                artifact=self._current_trajectory(map_id,inputs,out/(map_id+'-plan'))
                shutil.copyfile(artifact,target)
                session={} if gui and map_id=='M5' else None
                result=runner.run_flight(self.data,out/(map_id+'-flight'),target,inputs/'student/controller.h',inputs/'parameters.json',map_id,stage='04',gui=gui,profile='challenge',prepared=True,gui_session=session)
                self._retain_gui(session,result)
            except Exception as exc:
                c.save_json(target,None)
                result=dict(stage='04',map_id=map_id,status='failed',reason=str(exc),metrics=None)
            runs.append(result)
            print(_flight_summary(result))
        meta=self._snapshot('04',inputs,dict(runs=runs),out)
        return dict(snapshot_id=meta['snapshot_id'],runs=runs,output=str(out))

    def _retain_gui(self,session,record=None):
        if record and record.get('display_warning'):
            print('飞行记录已完成独立检查；本次RViz未能保留：'+record['display_warning'])
        if not session or 'future' not in session:return
        out=Path(session['output'])
        self.debug.append((out,session['future']))
        self._ros_environment(out)
        c.save_json(self.data/'debug-session.json',dict(output=str(out)))
        print('飞行结束，最终RViz画面继续保留；观察后运行 lab.stop_debug()，或开始下一次实验。')

    def compare(self,before,after,*,same_reference=False):
        """Compare actual records; never invent marks or cohort rank locally."""
        left={x['map_id']:x for x in before.get('runs',[before])}
        right={x['map_id']:x for x in after.get('runs',[after])}
        if set(left)!=set(right):raise ValueError('两次记录的地图集合不同，不能直接比较。')
        labels=('用时 s','位置 RMSE m','速度 RMSE m/s','姿态 RMSE rad')
        rows=[]
        for map_id in left:
            a,b=left[map_id],right[map_id]
            if a.get('profile')!=b.get('profile'):
                raise ValueError('扰动条件不同，不能将结果归因于本次算法改进。')
            same=a.get('trajectory_sha256')==b.get('trajectory_sha256')
            if same_reference and not same:
                raise ValueError('参考轨迹已改变；控制对照须复用同一条轨迹。')
            print(map_id,'参考轨迹相同' if same else '参考轨迹已改变：这是规划与控制的整体比较')
            if not a.get('metrics') or not b.get('metrics'):
                print('  修改前：',a.get('status'),a.get('reason',''))
                print('  修改后：',b.get('status'),b.get('reason',''))
                continue
            for metric,label in zip(c.METRICS,labels):
                old,new=a['metrics'][metric],b['metrics'][metric]
                delta=new-old
                print('  %s：%.5f → %.5f，变化 %+.5f'%(label,old,new,delta))
                rows.append(dict(map_id=map_id,metric=metric,before=old,after=new,change=delta))
        print('先确认无碰撞且稳定到达，再比较用时与各项误差。最终排名规则将在正式提交前统一公布。')
        return rows

    def plot_model(self,record):
        import numpy as np
        import matplotlib.pyplot as plt
        source=Path(record['output'])/'model/pulse/state.csv'
        if not source.exists():
            print('模型运行未生成状态；先处理上方编译或运行错误。');return
        data=np.genfromtxt(source,delimiter=',',names=True)
        fig,axes=plt.subplots(1,2,figsize=(10,3))
        for key in ('x','y','z'):axes[0].plot(data['t'],data[key],label=key)
        for key in ('wx','wy','wz'):axes[1].plot(data['t'],data[key],label=key)
        for ax in axes:ax.set_xlabel('t [s]');ax.legend();ax.grid(alpha=.3)
        axes[0].set_ylabel('position [m]');axes[1].set_ylabel('angular velocity [rad/s]')
        fig.suptitle('Original model: pulse response');fig.tight_layout();plt.show()

    def plot_flight(self,record):
        import numpy as np
        import matplotlib.pyplot as plt
        out=Path(record['output'])/'flight/flight'
        if not (out/'truth.csv').exists():
            print('没有完整飞行记录；先处理上方失败原因。');return
        data=np.genfromtxt(out/'truth.csv',delimiter=',',names=True)
        reference=c.read_json(out/'accepted-trajectory.json')
        from .trajectory import evaluate
        desired=evaluate(reference,data['t']-5.)
        fig,axes=plt.subplots(1,2,figsize=(10,3))
        for j,key in enumerate(('x','y','z')):
            axes[0].plot(data['t'],data[key]-desired[:,j],label=key)
            axes[1].plot(data['t'],data['v'+key]-desired[:,j+3],label='v'+key)
        for ax in axes:ax.set_xlabel('t [s]');ax.legend();ax.grid(alpha=.3)
        axes[0].set_ylabel('position error [m]');axes[1].set_ylabel('velocity error [m/s]')
        fig.suptitle('Original ROS flight: actual minus frozen reference');fig.tight_layout();plt.show()

    def history(self,stage):
        rows=[x for x in c.list_snapshots(self.snapshots) if x.get('stage')==str(stage).zfill(2)]
        for row in rows:
            preview=row['preview']
            old=row.get('course_version')!=c.COURSE_VERSION
            print(row['snapshot_id'],row['created_at'],row.get('course_version'),
                  '历史版本，保留供查阅；请按当前规则重新运行' if old else '当前版本')
            if str(stage).zfill(2)=='01':
                earned=sum(x.get('earned',0) for x in preview.get('fixed_checks',{}).values())+preview.get('model_result',{}).get('earned',0)
                print('  本次模型与固定检查：%s / 30'%earned)
            for run in preview.get('runs',[]):
                if run.get('requirement_checks'):
                    _show_planning_checks(run['requirement_checks'])
                if run.get('display_warning'):print('  显示提示：',run['display_warning'])
                print(' ', _flight_summary(run))

    def select(self,stage,run_id):
        stage=c._stage(stage)
        if not isinstance(run_id,str) or not re.fullmatch(stage+r'-[0-9a-f]{32}',run_id):
            raise ValueError('请选择本章的快照编号。')
        meta=c.verify_snapshot(self.snapshots/run_id)
        if meta.get('course_version')!=c.COURSE_VERSION:
            raise ValueError('这是历史版本的运行，仍保留供查阅；请按当前规则重新运行本章并选择新记录。')
        result=c.select_snapshot(self.snapshots,stage,run_id)
        print('本章提交已选定：'+run_id+'；后续修改不会改写这个快照。');return result

    def export(self):
        version=datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6]
        target=self.data/'exports'/(self.student_id+'-'+version+'.zip');target.parent.mkdir(exist_ok=True)
        manifest = c.export_submission(self.snapshots, target, self.student_id,
            chapter04_notebook=self.work / 'notebooks/04_五图评测与提交.ipynb')
        if c.CHAPTER04_TEXT in manifest['files']:
            print('已附第 4.3 节三栏简答，关联五图记录', manifest['stages']['04']['snapshot_id'])
        else:
            print('未选择五图记录，本次导出不含第四章及简答。')
        download=self.work/'submission'/target.name;download.parent.mkdir(exist_ok=True)
        shutil.copyfile(target,download)
        host=runner.runtime.host_path(target)
        print('只需提交此压缩包：'+host+'；不包含 ROS 工程、构建目录或原始日志。')
        try:
            from IPython.display import HTML,display
            from urllib.parse import quote
            display(HTML('<a download href="/files/'+quote(download.relative_to(self.root).as_posix())+'">下载 '+target.name+'</a>'))
        except ImportError:pass
        return host

    def stop_debug(self):
        registry=self.data/'debug-session.json'
        if registry.is_file():
            previous=Path(c.read_json(registry)['output']).resolve()
            try:previous.relative_to((self.data/'runs').resolve())
            except ValueError:raise ValueError('调试记录不属于本次数据目录。')
            if previous.is_dir():(previous/'stop').touch()
            registry.unlink()
        for out,future in self.debug:
            (out/'stop').touch()
            try:future.result(timeout=15)
            except Exception as exc:print('调试会话已结束：',exc)
        self.debug=[]
        (self.data/'active-ros-session.env').unlink(missing_ok=True)
