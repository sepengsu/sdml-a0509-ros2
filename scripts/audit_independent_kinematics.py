"""Check the frozen query design without generating any torque labels."""
import argparse,sys
from pathlib import Path
import numpy as np,mujoco
from prepare_exp04_actual import independent_plan
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'data_analysis'));sys.path.insert(0,str(ROOT/'pkan-robot-modeling'))
from h1_metrics import read_json,write_json,sha256
from src.model.collect_friction import _model_ids,_perturb_plan
p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);a=p.parse_args();cfg=read_json(a.config);root=Path(cfg['output']);dest=root/'design_kinematics.json'
if dest.exists():raise FileExistsError(dest)
design_path=root/'prepared/independent_design.json';design=read_json(design_path);fm=read_json(Path(cfg['source'])/'manifest.json');model=mujoco.MjModel.from_xml_path(str(Path(cfg['model_root'])/'ag145_p10.xml'));data=mujoco.MjData(model);_,_,limits=_model_ids(model);records=[]
for trajectory in design['trajectory_ids']:
    t,q,v,acc,_,_=_perturb_plan(independent_plan(design,trajectory),f'T{trajectory}',1,fm['config'],limits)
    contacts=0
    for point in q:
        data.qpos[:]=point;mujoco.mj_forward(model,data);contacts+=int(data.ncon>0)
    assert contacts==0
    records.append({'trajectory':trajectory,'states':len(q),'contact_states':contacts,'q_min_rad':q.min(0),'q_max_rad':q.max(0),'max_abs_dq_rad_s':np.abs(v).max(0),'max_abs_ddq_rad_s2':np.abs(acc).max(0)})
write_json(dest,{'status':'passed','design_sha256':sha256(design_path),'runs':records,
 'scope':'frozen design joint limits and kinematic contacts only; NO inverse torque, friction labels or model predictions generated',
 'code_sha256':sha256(__file__)})
print('FROZEN DESIGN KINEMATICS PASSED',len(records),'runs',flush=True)
