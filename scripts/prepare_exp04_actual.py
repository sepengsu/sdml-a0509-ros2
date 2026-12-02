"""Validate existing friction data and generate only sealed independent offline queries."""
from __future__ import annotations
import argparse,json,sys,time,shutil
from pathlib import Path
import numpy as np
import mujoco

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'pkan-robot-modeling'));sys.path.insert(0,str(ROOT/'data_analysis'))
from src.model.collect_friction import _inverse,_model_ids,_build_chunk
from h1_metrics import read_json,write_json,sha256,feature_keys


def features(x,lags=20):
    q,v,a=x[:,:6],x[:,6:12],x[:,12:18]
    current=np.c_[np.sin(q),np.cos(q),v/.2,a/2].astype('float32')
    ids=np.arange(lags,len(x))
    history=np.concatenate([current[ids]]+[v[ids-k]/.2 for k in range(1,lags+1)],axis=1).astype('float32')
    return ids,current[ids],history


def independent_plan(design,trajectory):
    rng=np.random.default_rng(design['seed']+trajectory);t=np.arange(0,design['duration_s']+.05,.1)
    f=rng.uniform(*design['frequency_hz_range'],(3,6));phase=rng.uniform(-np.pi,np.pi,(3,6));omega=2*np.pi*f
    arg=t[:,None,None]*omega[None]+phase[None];amp=np.array(design['amplitude_rad'])/3
    q=np.array(design['center_rad'])+np.sum(np.sin(arg)*amp,axis=1)
    v=np.sum(np.cos(arg)*omega*amp,axis=1);a=np.sum(-np.sin(arg)*omega**2*amp,axis=1)
    return t,q,v,a


def main():
    p=argparse.ArgumentParser();p.add_argument('stage',choices=['prepare','independent']);p.add_argument('--config',type=Path,required=True)
    args=p.parse_args();cfg=read_json(args.config);out=Path(cfg['output']);source=Path(cfg['source'])
    if not out.as_posix().lower().startswith('h:/a0509-data/graduate/'):raise ValueError('H output only')
    fm=read_json(source/'manifest.json');model_path=Path(cfg['model_root'])/'ag145_p10.xml'
    model=mujoco.MjModel.from_xml_path(str(model_path));data=mujoco.MjData(model);qp,df,limits=_model_ids(model)
    raw_before=sha256(source/'manifest.json');start=time.perf_counter()
    if args.stage=='prepare':
        folder=out/'prepared'
        if folder.exists():raise FileExistsError(folder)
        folder.mkdir(parents=True);parts={};records=[];maxdiff=0.;rows=0
        for r in fm['trials']:
            if r['condition']!='ag145_p10':continue
            f=source/r['relative_npz']
            if sha256(f)!=r['npz_sha256']:raise ValueError('source hash')
            with np.load(f,allow_pickle=False) as z:x=z['features'];y=z['delta_friction_nm'];ref=z['tau_reference_nm'];t=z['time_s']
            if not all(np.isfinite(a).all() for a in [x,y,ref,t]):raise ValueError('nonfinite')
            pred=np.array([_inverse(model,data,a[:6],a[6:12],a[12:18],qp,df) for a in x])
            maxdiff=max(maxdiff,float(np.max(np.abs(pred-ref))))
            if maxdiff>cfg['original_scene_tolerance_nm']:raise ValueError(('scene restoration failed',maxdiff))
            ix,state,history=features(x,cfg['history_lags']);trajectory=int(r['trajectory'][1:])
            split=0 if trajectory in cfg['train_trajectories'] else 1 if trajectory in cfg['validation_trajectories'] else 2
            entry={'state':state,'history':history,'raw_features':x[ix,:18], 'delta':y[ix], 'reference':ref[ix],
                   'time_s':t[ix], 'trajectory':np.full(len(ix),trajectory,dtype='int16'),
                   'trial':np.full(len(ix),r['trial'],dtype='int8'),'split':np.full(len(ix),split,dtype='int8'),
                   'source_row':ix.astype('int32')}
            for k,v in entry.items():parts.setdefault(k,[]).append(v)
            rows+=len(x);records.append({'source':str(f),'sha256':r['npz_sha256'],'rows':len(x),'retained':len(ix),'trajectory':trajectory,'trial':r['trial']})
        combined={k:np.concatenate(v) for k,v in parts.items()};assert rows==188208 and len(records)==48
        overlap={}
        for rep in ['state','history']:
            keys=feature_keys(combined[rep]);sets=[set(keys[combined['split']==s].tolist()) for s in [0,1,2]]
            overlap[rep]={f'{a}_{b}':len(sets[a]&sets[b]) for a,b in [(0,1),(0,2),(1,2)]}
            if any(overlap[rep].values()):raise ValueError(('split duplicate',overlap))
        np.savez_compressed(folder/'data.npz',**combined)
        design={'seed':cfg['independent_design']['seed'],'duration_s':cfg['independent_design']['duration_s'],
                'center_rad':[0.,-.6,1.1,0.,.7,0.], 'amplitude_rad':[.16,.12,.16,.14,.12,.16],
                'frequency_hz_range':[.025,.08],'trajectory_ids':cfg['independent_design']['trajectories'],
                'collector':'original _build_chunk; new analytic multi-sines; offline, no controller or robot'}
        write_json(folder/'independent_design.json',design)
        shutil.copyfile(model_path,folder/'source_model.xml')
        result={'status':'passed','source_rows':rows,'retained_rows':len(combined['state']),
                'split_rows':{str(s):int(np.sum(combined['split']==s)) for s in [0,1,2]},
                'max_scene_reference_difference_nm':maxdiff,'tolerance_nm':cfg['original_scene_tolerance_nm'],
                'D_nm_s_rad':model.dof_damping.tolist(),'armature':model.dof_armature.tolist(),'frictionloss':model.dof_frictionloss.tolist(),
                'damping_definition':'passive physical resistance -D*dq, distinct from controller Kd=20; inverse required torque includes +D*dq',
                'physical_baseline':'true AG145+1kg rigid scene with known damping; no rigid-body condition shift; B0=B1=B2 (zero unknown rigid parameters)',
                'feature_info':'24 state or 144 state+past20 velocity samples; no ID/strength/CoM/internal z',
                'rows_excluded':'first20 of each chunk excluded in both groups for common causal history support',
                'split_exact_feature_overlap':overlap,'source_chunks':records,'scenario_order':fm['scenario_order'],
                'data_sha256':sha256(folder/'data.npz'),'design_sha256':sha256(folder/'independent_design.json'),
                'config':cfg,'elapsed_seconds':time.perf_counter()-start}
        write_json(folder/'manifest.json',result);print('PREPARED',len(combined['state']),maxdiff,flush=True)
    else:
        train=out/'training';seal=read_json(train/'training_seal.json')
        physical=read_json(train/'parametric_refined/complete.json')
        if physical['status']!='passed' or physical['case_count']!=78:raise ValueError('physical calibration search unfinished')
        spline=read_json(train/'joint_state_spline/complete.json')
        if spline['status']!='passed' or spline['case_count']!=78:raise ValueError('input-aligned spline fitting unfinished')
        design=read_json(out/'prepared/independent_design.json')
        if seal['design_sha256']!=sha256(out/'prepared/independent_design.json'):raise ValueError('unsealed design')
        folder=out/'independent'
        if folder.exists():raise FileExistsError(folder)
        folder.mkdir();base=design['seed'];parts={};records=[]
        qpos,dofs,limits=_model_ids(model);dry={}
        for name,scale in fm['config']['levels'].items():
            m=mujoco.MjModel.from_xml_path(str(model_path));m.dof_frictionloss[:]=np.array(fm['config']['friction_base_nm'])*scale
            dry[name]=(m,mujoco.MjData(m))
        for trajectory in design['trajectory_ids']:
            t,q,v,a=independent_plan(design,trajectory)
            arrays,record=_build_chunk(f'T{trajectory}','ag145_p10',1,(t,q,v,a),((model,data,qpos,dofs,limits),dry),fm['config'],None)
            path=folder/f'T{trajectory}.npz';np.savez_compressed(path,**arrays)
            # Build history before trimming from the same original perturbed analytic plan.
            from src.model.collect_friction import _perturb_plan,_features
            _,qq,vv,aa,_,_=_perturb_plan((t,q,v,a),f'T{trajectory}',1,fm['config'],limits)
            raw=_features('ag145_p10',qq,vv,aa);ids,st,hi=features(raw,cfg['history_lags'])
            use=(t[ids]>=fm['config']['trim_seconds_each_end'])&(t[ids]<=t[-1]-fm['config']['trim_seconds_each_end'])
            assert len(st[use])==len(arrays['time_s'])
            if not np.array_equal(raw[ids[use]],arrays['features']):raise ValueError('independent state/history and label generator alignment failed')
            entry={'state':st[use],'history':hi[use],'raw_features':raw[ids[use],:18],
                   'delta':arrays['delta_friction_nm'],'reference':arrays['tau_reference_nm'],'time_s':arrays['time_s'],
                   'trajectory':np.full(use.sum(),trajectory,dtype='int16'),'trial':np.ones(use.sum(),dtype='int8'),
                   'source_row':ids[use].astype('int32')}
            for k,value in entry.items():parts.setdefault(k,[]).append(value)
            records.append({**record,'path':str(path),'sha256':sha256(path)})
        all_data={k:np.concatenate(v) for k,v in parts.items()};np.savez_compressed(folder/'data.npz',**all_data)
        with np.load(out/'prepared/data.npz') as original:
            for rep in ['state','history']:
                if set(feature_keys(all_data[rep]).tolist())&set(feature_keys(original[rep]).tolist()):raise ValueError('independent duplicate')
        write_json(folder/'manifest.json',{'status':'passed','runs':records,'rows':len(all_data['state']),
                    'selection_seal_sha256':sha256(train/'training_seal.json'),'data_sha256':sha256(folder/'data.npz'),
                    'physical_selection_sha256':sha256(train/'parametric_refined/complete.json'),
                    'state_spline_selection_sha256':sha256(train/'joint_state_spline/complete.json'),
                    'offline_only':True,'no_independent_torque_used_in_training':True,'elapsed_seconds':time.perf_counter()-start})
        print('INDEPENDENT',len(all_data['state']),flush=True)
    assert sha256(source/'manifest.json')==raw_before


if __name__=='__main__':main()
