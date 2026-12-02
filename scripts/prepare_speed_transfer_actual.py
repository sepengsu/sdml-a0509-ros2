"""Counterfactual friction at existing actual speed states, not new rollouts."""
import argparse,sys
from pathlib import Path
import numpy as np,mujoco
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'data_analysis'));sys.path.insert(0,str(ROOT/'pkan-robot-modeling'))
from src.model.collect_friction import _inverse,_model_ids,_smooth_friction,_asymmetric_friction,_lugre_friction,scenarios
from h1_metrics import read_json,write_json,sha256
from prepare_exp04_actual import features
p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);p.add_argument('--speed-root',type=Path,required=True);a=p.parse_args();cfg=read_json(a.config)
root=Path(cfg['speed_transfer_output']);assert read_json(Path(cfg['output'])/'training/training_seal.json')['status']=='sealed'
if root.exists():raise FileExistsError(root)
if not root.as_posix().lower().startswith('h:/a0509-data/graduate/'):raise ValueError('H only')
root.mkdir(parents=True);manifest=read_json(a.speed_root/'manifest.json');fconfig=read_json(Path(cfg['source'])/'manifest.json')['config'];m=mujoco.MjModel.from_xml_path(str(a.speed_root/'models/ag145_p10.xml'));md=mujoco.MjData(m);qp,df,_=_model_ids(m)
dry={}
for level,scale in fconfig['levels'].items():
    model=mujoco.MjModel.from_xml_path(str(a.speed_root/'models/ag145_p10.xml'));model.dof_frictionloss[:]=np.array(fconfig['friction_base_nm'])*scale;dry[level]=(model,mujoco.MjData(model))
parts={};records=[];maximum=0.
for r in manifest['trials']:
    if r['condition']!='ag145_p10' or r['trajectory'] not in ['T13','T14','T16']:continue
    source=a.speed_root/'simulation'/r['trajectory']/r['condition']/f"trial_{r['trial']:03d}"/'samples.npz';assert sha256(source)==r['npz_sha256']
    with np.load(source) as z:raw=z['features'][::10];t=z['time_s'][::10];ref=z['tau_reference_nm'][::10]
    assert np.allclose(np.diff(t),.1,atol=1e-8)
    reference=np.array([_inverse(m,md,x[:6],x[6:12],x[12:18],qp,df) for x in raw]);maximum=max(maximum,float(np.abs(reference-ref).max()));assert maximum<2e-5
    coulomb={level:np.array([_inverse(model,data,x[:6],x[6:12],x[12:18],qp,df) for x in raw])-reference for level,(model,data) in dry.items()}
    delta=[];v=raw[:,6:12].astype('float64');fc=np.array(fconfig['friction_base_nm']);b=np.array(fconfig['viscous_base_nm_s_rad'])
    for scenario in scenarios(fconfig):
        kind=scenario['model'];scale=scenario['scale']
        if kind=='coulomb':value=coulomb[scenario['level']];assert np.all(np.abs(value)<=fc*scale+5e-5)
        elif kind=='viscous':value=scale*b*v
        elif kind=='stribeck':value=_smooth_friction(v,fc*scale,b*scale,fconfig)
        elif kind=='asymmetric':value=_asymmetric_friction(v,fc*scale,b*scale,fconfig)
        else:value=_lugre_friction(t,v,fc*scale,b*scale,fconfig)
        delta.append(value)
    ids,state,history=features(raw,20);keep=(t[ids]>=30)&(t[ids]<=t[-1]-30);ix=ids[keep]
    entry={'state':state[keep],'history':history[keep],'delta':np.array(delta).transpose(1,0,2)[ix].astype('float32'),
           'reference':reference[ix],'trajectory':np.full(len(ix),int(r['trajectory'][1:]),dtype='int16'),'time_s':t[ix],
           'speed_scale':np.full(len(ix),r['actual_speed_scale'],dtype='float32')}
    for k,val in entry.items():parts.setdefault(k,[]).append(val)
    records.append({'source':str(source),'sha256':r['npz_sha256'],'source_rows':r['sample_count'],'query_rows':len(ix),
                    'trajectory':r['trajectory'],'actual_speed_scale':r['actual_speed_scale']})
assert len(records)==3
np.savez_compressed(root/'data.npz',**{k:np.concatenate(v) for k,v in parts.items()})
write_json(root/'manifest.json',{'status':'passed','rows':sum(r['query_rows'] for r in records),'runs':records,'data_sha256':sha256(root/'data.npz'),
    'source_manifest_sha256':sha256(a.speed_root/'manifest.json'),'selection_seal_sha256':sha256(Path(cfg['output'])/'training/training_seal.json'),
    'max_same_RBD_vs_archived_inverse_nm':maximum,'model_condition':'AG1451kg fixed, actual speed states downsampled100Hz->10Hz, trim30s both ends',
    'target':'same-state RBD + synthetic friction; NOT archived actuator torque under added friction',
    'history':'past20velocity samples; original LuGre generator initialized at full run t0, then trimmed; no true internal z input',
    'scope':'old trajectories exploratory transfer, speed and trajectory distribution confounded, no paired1x baseline or speed-only causal claim',
    'code_sha256':sha256(__file__)})
print('SPEED TRANSFER PREPARED',sum(r['query_rows'] for r in records),flush=True)
