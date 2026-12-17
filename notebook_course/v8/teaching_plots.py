"""Plots of measured records and explicitly labelled model predictions."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
from mpl_toolkits.mplot3d import Axes3D  # Register 3D projection on the supplied Matplotlib.
from . import contract as c, trajectory, metrics

COLORS=('#6b7280','#0072b2','#009e73','#cc79a7')


def flight_directory(record):
    root=Path(record['output'])
    for candidate in (root/'flight/flight',root/'flight'):
        if (candidate/'truth.csv').is_file():return candidate
    raise FileNotFoundError('本次运行没有实际状态记录：'+str(root))


def flights(records,*,same_reference=True,compare_profiles=False):
    if not records:raise ValueError('至少提供一条真实运行记录')
    references={r.get('trajectory_sha256') for r in records.values()}
    profiles={r.get('profile') for r in records.values()}
    if same_reference and (len(references)!=1 or None in references):
        raise ValueError('控制器对照必须使用同一冻结轨迹')
    if not compare_profiles and len(profiles)!=1:
        raise ValueError('扰动不同；分项诊断请显式设置 compare_profiles=True')
    print('方案 | 条件 | 用时 s | 位置RMSE m | 速度RMSE m/s | 姿态RMSE rad | 安全/到达')
    fig=plt.figure(figsize=(10,7))
    spatial=fig.add_subplot(221,projection='3d')
    axes=[fig.add_subplot(222),fig.add_subplot(223),fig.add_subplot(224)]
    shown=set()
    for n,(label,record) in enumerate(records.items()):
        values=record.get('metrics')
        if values:
            print('%s | %s | %.2f | %.4f | %.4f | %.4f | %s'%(label,record['profile'],
                *(values[k] for k in c.METRICS),record['status']))
        else:print(label,record.get('status'),record.get('reason',''))
        try:folder=flight_directory(record)
        except FileNotFoundError:continue
        rows=np.genfromtxt(folder/'truth.csv',delimiter=',',names=True)
        reference=c.read_json(folder/'accepted-trajectory.json')
        times=np.asarray(reference['trajectory']['time']);end=sum(times)+10.
        rows=rows[(rows['t']>=5-1e-8)&(rows['t']<=end+1e-8)]
        desired=trajectory.evaluate(reference,rows['t']-5.)
        position=np.column_stack([rows[k] for k in 'xyz'])
        velocity=np.column_stack([rows['v'+k] for k in 'xyz'])
        rotation=metrics.quaternion_rotations(np.column_stack([rows[k] for k in ('qx','qy','qz','qw')]))
        expected_rotation=metrics.reference_rotations(desired[:,6:9])
        cosine=(np.sum(rotation*expected_rotation,axis=(1,2))-1)/2
        attitude=np.arccos(np.clip(cosine,-1,1))
        color=COLORS[n%len(COLORS)]
        spatial.plot(*position.T,color=color,label=label)
        if record.get('trajectory_sha256') not in shown:
            spatial.plot(*desired[:,:3].T,'k--',lw=.8,label='reference')
            shown.add(record.get('trajectory_sha256'))
        for ax,y in zip(axes,(np.linalg.norm(position-desired[:,:3],axis=1),
                            np.linalg.norm(velocity-desired[:,3:6],axis=1),attitude)):
            ax.plot(rows['t']-5,y,color=color,label=label)
    spatial.set_xlabel('x [m]');spatial.set_ylabel('y [m]');spatial.set_zlabel('z [m]')
    for axis in (spatial.xaxis, spatial.yaxis, spatial.zaxis):
        axis.set_major_locator(MaxNLocator(4))
    spatial.legend(loc='upper left',fontsize=8)
    for ax,label in zip(axes,('position error norm [m]','velocity error norm [m/s]','attitude error angle [rad]')):
        ax.set_xlabel('simulation t [s]');ax.set_ylabel(label);ax.legend(fontsize=8);ax.grid(alpha=.25)
    title='Original ROS: fixed-reference controller comparison' if same_reference else 'Original ROS: joint planning/control comparison'
    if compare_profiles:title='Original ROS: fixed-reference disturbance comparison'
    fig.suptitle(title);fig.tight_layout(rect=(0,0,1,.94));plt.show();return fig


def report_tracking(record):
    """Print and plot per-axis tracking error for one completed flight."""
    values=record.get('metrics')
    if not values:
        print(record.get('status'), record.get('reason','没有可计算的跟踪误差'))
        return None
    try:
        folder=flight_directory(record)
        reference=c.read_json(folder/'accepted-trajectory.json')
        detail=metrics.axis_tracking(folder/'truth.csv', reference)
    except (OSError, FileNotFoundError, metrics.EvidenceError, ValueError) as exc:
        print('无法按轴重算跟踪误差：', exc)
        print('评分汇总：用时 %.2f s，位置 %.5f m，速度 %.5f m/s，姿态 %.5f rad'%tuple(values[k] for k in c.METRICS))
        return None
    print('跟踪误差（%s / %s，轨迹开始至参考结束后 5 s）'%(
        record.get('map_id','M0'), record.get('profile','')))
    def row(name, unit, axes, norm):
        text='  '.join('%s=%.5f'%(axis, value) for axis, value in zip('xyz', axes))
        print('%s RMSE [%s]  %s  三维=%.5f'%(name, unit, text, norm))
    row('位置','m', detail['position_rmse_m'], detail['position_rmse_norm_m'])
    row('速度','m/s', detail['velocity_rmse_mps'], detail['velocity_rmse_norm_mps'])
    components=detail['attitude_component_rmse_rad']
    print('姿态误差角 RMSE=%.5f rad  几何误差分量 RMSE（无量纲） x=%.5f  y=%.5f  z=%.5f'%(
        detail['attitude_rmse_rad'], *components))
    print('到达用时 %.2f s；状态 %s'%(values['time_s'], record.get('status')))
    print('三维位置、三维速度和姿态误差角与评分指标使用同一算法。姿态分量是姿态环几何误差，不是欧拉角之差。')
    time=detail['time_s']
    fig,axes=plt.subplots(3,1,figsize=(9,7),sharex=True)
    for index,name in enumerate('xyz'):
        axes[0].plot(time, detail['position_error_m'][:,index], label=name)
        axes[1].plot(time, detail['velocity_error_mps'][:,index], label='v'+name)
    axes[2].plot(time, detail['attitude_error_rad'], color='#0072b2', label='angle')
    axes[0].set_ylabel('position error [m]')
    axes[1].set_ylabel('velocity error [m/s]')
    axes[2].set_ylabel('attitude error [rad]')
    axes[2].set_xlabel('time from trajectory start [s]')
    for ax in axes:
        ax.legend(fontsize=8);ax.grid(alpha=.25)
    fig.suptitle('Tracking errors on ' + record.get('map_id', 'M0'))
    fig.tight_layout();plt.show()
    return detail
