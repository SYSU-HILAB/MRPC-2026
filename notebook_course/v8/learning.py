"""Short local checks for the three outer-loop blanks; flight ranks use replay."""
from pathlib import Path
import subprocess
import time
import uuid
from . import contract as c, runtime, lifecycle


def check_outer_loop(source,data,output):
    source=Path(source);data=Path(data);output=Path(output);output.mkdir(parents=True,exist_ok=True)
    begun=time.monotonic();checks=[];error=None
    name='mrpc-v8-outer-'+uuid.uuid4().hex[:12]
    try:
        module=runtime.compile_module(source,data/'outer-modules'/c.digest(source),kind='outer',owner_data=data)
        invocation=runtime.docker_limits(name,runtime.IMAGE,owner_data=data)
        invocation+=['--mount','type=bind,src='+runtime.host_path(module['executable'])+',dst=/worker,readonly',
                     runtime.IMAGE,*lifecycle.guarded(['/worker'])]
        result=subprocess.run(invocation,capture_output=True,text=True,timeout=10)
        if result.returncode:raise ValueError(result.stderr[-1000:])
        rows=result.stdout.strip().splitlines()
        if len(rows)!=5:raise ValueError('位置与速度环自测输出应有五行')
        for index,(label,expected) in enumerate([
            ('zero',[0.,0.,0.]),('position',[.4,-.2,.6]),('velocity',[-1.,.75,-.5]),
            ('feedforward',[.3,-.2,.1]),('combined',[-.3,.35,.2])]):
            actual=[float(v) for v in rows[index].split()]
            passed=len(actual)==3 and all(c._finite(a) and abs(a-b)<=1e-8 for a,b in zip(actual,expected))
            checks.append(dict(check_id='3ABC-'+label,status='passed' if passed else 'failed',
                actual=actual,expected=expected,tolerance=1e-8,unit='m/s²',
                reason='' if passed else '核对误差减法、类内 kp/kd 逐轴相乘、加速度前馈，以及重力是否被重复加入'))
    except Exception as exc:error=type(exc).__name__+': '+str(exc)
    finally:subprocess.run(['docker','rm','-f',name],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    report=dict(status='passed' if not error and len(checks)==5 and all(x['status']=='passed' for x in checks) else 'failed',
                checks=checks,reason=error,source_sha256=c.digest(source),wall_s=time.monotonic()-begun)
    c.save_json(output/'result.json',report)
    return report
