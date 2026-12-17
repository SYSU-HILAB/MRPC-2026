"""Positive finite planning targets, with no global velocity/acceleration cap.

No ROS or numpy dependency: the Notebook can inspect and save this configuration
before starting the original C++ planner in its container.
"""
import json
import math
from pathlib import Path

RULES = Path(__file__).with_name('rules.json')

def parameter_spec():
    return json.loads(RULES.read_text())['planning_parameters']

def validate_config(value):
    if not isinstance(value,dict):raise ValueError('规划参数必须为对象')
    spec=parameter_spec()
    extra=set(value)-set(spec)
    if extra:raise ValueError('未知规划参数：'+', '.join(sorted(extra)))
    result={}
    for key,rule in spec.items():
        number=value.get(key,rule['default'])
        if isinstance(number,bool) or not isinstance(number,(int,float)):
            raise ValueError(key+' 必须为有限数值')
        try:
            number=float(number)
        except OverflowError:
            raise ValueError(key+' 必须为有限数值') from None
        if not math.isfinite(number):
            raise ValueError(key+' 必须为有限数值')
        lower=rule.get('minimum')
        if lower is not None and (number<=lower if rule.get('exclusive_minimum') else number<lower):
            raise ValueError('%s 必须%s %g %s'%(key,'大于' if rule.get('exclusive_minimum') else '不小于',lower,rule['unit']))
        result[key]=float(number)
    return result

def load_config(path=None, **overrides):
    value=json.loads(Path(path).read_text()) if path is not None else {}
    value.update({key:item for key,item in overrides.items() if item is not None})
    return validate_config(value)
