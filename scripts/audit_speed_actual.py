"""Bounded recomputation of archived speed torque definitions, no new rollout."""
import argparse,sys
from pathlib import Path
import numpy as np,mujoco
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'data_analysis'));sys.path.insert(0,str(ROOT/'pkan-robot-modeling'))
from h1_metrics import read_json,write_json,write_csv,sha256,metric_rows
from src.model.collect_friction import _inverse,_model_ids
p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
if a.output.exists():raise FileExistsError(a.output)
if not a.output.as_posix().lower().startswith('h:/a0509-data/graduate/'):raise ValueError('H only')
a.output.mkdir(parents=True);manifest=read_json(a.source/'manifest.json');models={};rows=[];inputs=[];max_engine=0.;max_force=0.;counts={}
for r in manifest['trials']:
    if r['status']!='complete':continue
    condition=r['condition'];path=a.source/'simulation'/r['trajectory']/condition/f"trial_{r['trial']:03d}"/'samples.npz'
    assert sha256(path)==r['npz_sha256']
    with np.load(path) as z:x=z['features'];ref=z['tau_reference_nm'];act=z['tau_actuator_nm'];t=z['time_s']
    assert all(np.isfinite(v).all() for v in [x,ref,act,t]) and x.shape[1]==22
    if condition not in models:
        m=mujoco.MjModel.from_xml_path(str(a.source/'models'/(condition+'.xml')));md=mujoco.MjData(m);qp,df,_=_model_ids(m);models[condition]=(m,md,qp,df)
    m,md,qp,df=models[condition];ix=np.linspace(0,len(x)-1,200,dtype=int)
    pred=np.array([_inverse(m,md,v[:6],v[6:12],v[12:18],qp,df) for v in x[ix]])
    max_engine=max(max_engine,float(np.abs(pred-ref[ix]).max()));max_force=max(max_force,float(np.abs(ref-act).max()))
    assert max_engine<2e-5 and max_force<1e-3
    context={'condition':condition,'trajectory':r['trajectory'],'actual_speed_scale':r['actual_speed_scale'],'joint_order':'J1-J6','comparison':'recomputed_inverse_vs_reference'}
    rows+=metric_rows(pred-ref[ix],context);rows+=metric_rows(ref-act,{**context,'comparison':'archived_inverse_vs_actuator_full_run'})
    inputs.append({'path':str(path),'sha256':r['npz_sha256'],'rows':len(x),'sampled_inverse_rows':len(ix),'actual_speed_scale':r['actual_speed_scale']})
    counts[str(r['actual_speed_scale'])]=counts.get(str(r['actual_speed_scale']),0)+1
write_csv(a.output/'torque_metrics.csv',rows);write_json(a.output/'manifest.json',{'status':'passed','runs':len(inputs),'source_rows':sum(r['rows'] for r in inputs),
 'recomputed_rows':sum(r['sampled_inverse_rows'] for r in inputs),'actual_speed_counts':counts,'max_sampled_inverse_error_nm':max_engine,
 'max_all_row_inverse_actuator_error_nm':max_force,'inputs':inputs,'source_manifest_sha256':sha256(a.source/'manifest.json'),'code_sha256':sha256(__file__),
 'physics':'native D passive damping, no added friction; inverse checked at actual integrated states, same parameters per condition across speed',
 'scope':'torque-definition and same-RBD feasibility audit only, not 7-model speed generalization; no paired baseline claim or acceleration-only factor isolation',
 'collection':'no new simulations or training'})
print('SPEED AUDIT',len(inputs),max_engine,max_force,flush=True)
