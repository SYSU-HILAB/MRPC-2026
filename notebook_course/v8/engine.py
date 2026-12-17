"""Prepare and build the original ROS workspace, together or as explicit steps.

Official assessment never installs a student's planner: it receives validated
trajectory coefficients. Notebook cells can run the ordinary catkin commands
between --prepare-only and --record-build.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import time

ROOT = Path(__file__).resolve().parents[2]
ROS_PYTHON = '/usr/bin/python3'
SOURCE_SUFFIXES = {'.cpp', '.h', '.py', '.launch', '.xml', '.yaml', '.msg'}
ARTIFACTS = (
    'devel/setup.bash',
    'devel/lib/libquadrotor_dynamics.a',
    'devel/lib/libso3_control_nodelet.so',
    'devel/lib/libSO3Control.so',
    'devel/lib/so3_quadrotor_simulator/quadrotor_simulator_so3',
    'devel/lib/traj_server/traj_server_node',
    'devel/lib/trajectory_generator/trajectory_generator_node',
)


def source_digest(source):
    result = hashlib.sha256()
    for path in sorted(source.rglob('*')):
        if path.is_file() and not path.is_symlink() and (path.suffix in SOURCE_SUFFIXES or path.name == 'CMakeLists.txt'):
            result.update(str(path.relative_to(source)).encode())
            result.update(path.read_bytes())
    return result.hexdigest()


def key_for_engine(root):
    # Keep the existing public key algorithm so old evidence remains readable.
    result = hashlib.sha256()
    for path in sorted((root / 'src').rglob('*')):
        if path.is_file() and not path.is_symlink() and (path.suffix in SOURCE_SUFFIXES or path.name == 'CMakeLists.txt'):
            result.update(str(path.relative_to(root)).encode())
            result.update(path.read_bytes())
    result.update((root / 'notebook_course/v8/framework_trajectory.h').read_bytes())
    return result.hexdigest()


def read_record(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def save_record(path, record):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(path)


def artifact_hashes(data):
    missing = [name for name in ARTIFACTS if not (data / name).is_file() or not (data / name).stat().st_size]
    if missing:
        raise RuntimeError('构建产物缺失，请先成功执行 catkin_make：' + ', '.join(missing))
    return {name: hashlib.sha256((data / name).read_bytes()).hexdigest() for name in ARTIFACTS}


def validate_build_configuration(data):
    """The ROS worker does not mount the Notebook's Python virtualenv."""
    cache = data / 'build/CMakeCache.txt'
    if not cache.is_file():
        raise RuntimeError('没有 catkin 的 CMakeCache.txt；请先执行 catkin_make。')
    lines = cache.read_text().splitlines()
    expected = 'CMAKE_HOME_DIRECTORY:INTERNAL=' + str(data / 'project/src')
    if expected not in lines:
        raise RuntimeError('CMakeCache.txt 属于其他工作区，请检查 catkin_make 的目录与参数。')
    interpreters = [line.split('=', 1)[1] for line in lines
                    if re.match(r'^PYTHON_EXECUTABLE:[^=]+=', line)]
    setup = data / 'devel/_setup_util.py'
    shebang = ''
    if setup.is_file():
        with setup.open() as stream:
            shebang = stream.readline().strip()
    if interpreters != [ROS_PYTHON] or shebang != '#!' + ROS_PYTHON:
        raise RuntimeError('ROS 构建必须使用 ' + ROS_PYTHON +
                           '；请重新执行 catkin_make -DPYTHON_EXECUTABLE=' + ROS_PYTHON +
                           '，再登记构建。Notebook 虚拟环境不挂载到仿真容器。')


def prepare_workspace(data, planner=None):
    """Synchronize sources and install the planner; never invoke a compiler."""
    data = Path(data).resolve()
    data.mkdir(parents=True, exist_ok=True)
    project = data / 'project'
    key = key_for_engine(ROOT)
    previous = read_record(data / 'workspace.json')
    built = read_record(data / 'engine.json')
    baseline = previous or built
    installed_digest = None
    if baseline.get('source_key') != key or not (project / 'src').is_dir():
        # Python 3.8 copytree cannot overwrite an existing source symlink.
        for source in (ROOT / 'src').rglob('*'):
            if source.is_symlink():
                target = project / 'src' / source.relative_to(ROOT / 'src')
                if target.is_symlink() or target.is_file():
                    target.unlink()
        shutil.copytree(ROOT / 'src', project / 'src', dirs_exist_ok=True, symlinks=True,
                        ignore=shutil.ignore_patterns('build', 'devel', '__pycache__'))
        shutil.copytree(ROOT / 'notebook_course/rviz', project / 'notebook_course/rviz', dirs_exist_ok=True)
        shutil.copyfile(ROOT / 'notebook_course/v8/framework_trajectory.h',
                        project / 'src/trajectory_generator/include/student_trajectory.h')
        (project / '.catkin_workspace').touch()
    elif previous.get('workspace_sha256'):
        installed_digest = source_digest(project / 'src')
        if installed_digest != previous['workspace_sha256']:
            raise RuntimeError('生成工作区的源码在准备后发生变化；请将修改保存在作业目录 src 中，再重新准备工作区。')

    original = (ROOT / 'src/trajectory_generator/src/Astar_searcher.cpp').read_text()
    planner_sha = None
    if planner:
        implementation = Path(planner).read_text()
        for name in ('getHeu', 'AstarSearch', 'getPath'):
            if len(re.findall(r'Astarpath::' + name + r'\s*\(', implementation)) != 1:
                raise ValueError('必须恰好定义一次 Astarpath::' + name)
        begin = original.index('double Astarpath::getHeu(')
        end = original.index('std::vector<Vector3d> Astarpath::pathSimplify', begin)
        installed = original[:begin] + implementation + '\n' + original[end:]
        planner_sha = hashlib.sha256(Path(planner).read_bytes()).hexdigest()
    else:
        # A previous planning build must never leak student C++ into the fixed
        # trajectory assessment. This also applies after a manual catkin build.
        installed = original
    target = project / 'src/trajectory_generator/src/Astar_searcher.cpp'
    if target.read_text() != installed:
        target.write_text(installed)
        installed_digest = None
    record = dict(schema='mrpc-v8.1-workspace-1', source_key=key, project=str(project),
                  devel=str(data / 'devel'), planner_sha256=planner_sha,
                  workspace_sha256=installed_digest or source_digest(project / 'src'))
    save_record(data / 'workspace.json', record)
    return record


def record_build(data, wall_s=None):
    """Record an explicitly completed catkin build; never compile implicitly.

    This is a local cache marker, not a student grading certificate. Official
    assessment builds its own fixed workspace and never accepts this file.
    """
    data = Path(data).resolve()
    workspace = read_record(data / 'workspace.json')
    if not workspace:
        raise RuntimeError('请先运行 --prepare-only，准备原 ROS 工作区。')
    if workspace['source_key'] != key_for_engine(ROOT) or workspace['workspace_sha256'] != source_digest(data / 'project/src'):
        raise RuntimeError('源码在准备后发生变化，请重新准备并成功构建后再登记。')
    validate_build_configuration(data)
    record = dict(workspace, artifact_sha256=artifact_hashes(data), wall_s=wall_s,
                  python_executable=ROS_PYTHON,
                  build_method='explicit_catkin_make' if wall_s is None else 'managed_catkin_make')
    save_record(data / 'engine.json', record)
    return record


def prepare(data, planner=None):
    """Compatibility entry for batch assessment and automatic local planning."""
    data = Path(data).resolve()
    workspace = prepare_workspace(data, planner)
    built = read_record(data / 'engine.json')
    same = all(built.get(key) == workspace[key] for key in ('source_key', 'planner_sha256', 'workspace_sha256'))
    configuration_valid = False
    try:
        validate_build_configuration(data)
        configuration_valid = True
    except RuntimeError:
        pass
    if same and configuration_valid:
        try:
            if built.get('artifact_sha256') == artifact_hashes(data):
                return built
        except RuntimeError:
            pass
    command = ['catkin_make', '--build', str(data / 'build'),
               '-DCATKIN_DEVEL_PREFIX=' + str(data / 'devel'),
               '-DPYTHON_EXECUTABLE=' + ROS_PYTHON, '-j2']
    # Only the A* extension changed: retain all simulator and controller objects.
    if configuration_valid and built.get('source_key') == workspace['source_key'] and all((data / name).is_file() for name in ARTIFACTS):
        command.append('trajectory_generator_node')
    print('工程目录：', data / 'project', flush=True)
    print('实际构建命令：', shlex.join(command), flush=True)
    started = time.monotonic()
    with (data / 'build.log').open('w') as log:
        result = subprocess.run(['bash', '-c', 'source /opt/ros/noetic/setup.bash\n' + shlex.join(command)],
                                cwd=data / 'project', stdout=log, stderr=subprocess.STDOUT)
    if result.returncode:
        print((data / 'build.log').read_text()[-5000:])
        raise RuntimeError('构建失败，见 ' + str(data / 'build.log'))
    return record_build(data, wall_s=time.monotonic() - started)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--planner', type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--prepare-only', action='store_true')
    mode.add_argument('--record-build', action='store_true')
    args = parser.parse_args()
    if args.record_build and args.planner:
        parser.error('--record-build uses the planner recorded by --prepare-only; omit --planner')
    function = record_build if args.record_build else prepare_workspace if args.prepare_only else prepare
    record = function(args.data) if args.record_build else function(args.data, args.planner)
    print(json.dumps(record, ensure_ascii=False))
