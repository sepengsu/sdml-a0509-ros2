"""PSFB-KAN sealed offline query, no robot connection or closed-loop rollout."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'experiments/psfb_kan'))
from common import *
import mujoco
from src.model.collect_friction import _inverse,_model_ids,_smooth_friction,_asymmetric_friction,_lugre_friction
sys.path.insert(0,str(ROOT/'experiments/c1c2_core'))
from create_query import curve
def main():
    c=config();locked=dest(c,'provenance','PSFB-KAN_ALL_CHOICES_SEALED.json');assert read(locked)['status']=='sealed'
    design=c['query'];rng=np.random.default_rng(design['seed']);names=['bare_p0','ag145_p0','ag145_p05','ag145_p10','mdpg_p0','mdpg_p05','mdpg_p10'];mods=[mujoco.MjModel.from_xml_path(str(Path(c['models'])/(n+'.xml'))) for n in names];md=[mujoco.MjData(m) for m in mods];qp,df,limits=_model_ids(mods[0]);settings=read(ROOT/'pkan-robot-modeling/src/model/friction_collection_config.json');fc=np.array(settings['friction_base_nm']);visc=np.array(settings['viscous_base_nm_s_rad']);parts={};contacts=0
    cm=read(Path(c['combined'])/'manifest.json');coms=[]
    for scene in cm['scenes']:
        model=mujoco.MjModel.from_xml_path(scene['source']);body=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'experiment_payload');model.body_mass[body]*=scene['mass_kg'];model.body_inertia[body]*=scene['mass_kg'];data=mujoco.MjData(model);mujoco.mj_setConst(model,data);coms.append((model,data))
    def add(k,v):parts.setdefault(k,[]).append(v)
    for tid in design['trajectories']:
        omega=2*np.pi*rng.uniform(*design['frequency_hz'],size=(6,2));phase=rng.uniform(-np.pi,np.pi,(6,2));phasepoints=np.arange(design['trim_phase_s'],design['duration_phase_s']+1e-6,design['phase_step_s'])
        for speed in design['speeds']:
            t=np.arange(0,design['duration_phase_s']/speed+.10001,.1);q,v,a=curve(t*speed,omega,phase,np.array(design['center_rad']),np.array(design['amplitude_rad']));v*=speed;a*=speed**2
            assert np.all(q>limits[:,0]) and np.all(q<limits[:,1]);take=np.rint(phasepoints/speed/.1).astype(int);assert abs(t[take]-phasepoints/speed).max()<1e-8
            qt,vt,at=curve(phasepoints,omega,phase,np.array(design['center_rad']),np.array(design['amplitude_rad']));vt*=speed;at*=speed**2;x=np.c_[np.sin(qt),np.cos(qt),vt/.2,at/2].astype('float32');lags=[curve(phasepoints-lag*.1*speed,omega,phase,np.array(design['center_rad']),np.array(design['amplitude_rad']))[1]*speed/.2 for lag in range(1,21)];true=[];comtrue=[]
            for model,data in zip(mods,md):true.append(np.array([_inverse(model,data,qt[i],vt[i],at[i],qp,df) for i in range(len(qt))]));contacts=max(contacts,data.ncon)
            for model,data in coms:comtrue.append(np.array([_inverse(model,data,qt[i],vt[i],at[i],qp,df) for i in range(len(qt))]));contacts=max(contacts,data.ncon)
            delta=[]
            for law in ['coulomb','viscous','stribeck','asymmetric','lugre']:
                for strength in [.5,1.,1.5]:
                    if law=='coulomb':
                        model=mods[3];model.dof_frictionloss[:]=strength*fc;values=np.array([_inverse(model,md[3],qt[i],vt[i],at[i],qp,df) for i in range(len(qt))])-true[3];model.dof_frictionloss[:]=0
                    elif law=='viscous':values=vt*(strength*visc)
                    elif law=='stribeck':values=_smooth_friction(vt,strength*fc,strength*visc,settings)
                    elif law=='asymmetric':values=_asymmetric_friction(vt,strength*fc,strength*visc,settings)
                    else:values=_lugre_friction(t,v,strength*fc,strength*visc,settings)[take]
                    delta.append(values)
            for key,value in {'raw_state':np.c_[qt,vt,at],'state':x,'history':np.c_[x,*lags].astype('float32'),'torque':np.stack(true,1),'combined_rigid':np.stack(comtrue,1),'delta':np.stack(delta,1),'trajectory':np.full(len(qt),tid,dtype='int16'),'speed':np.full(len(qt),speed),'phase_s':phasepoints}.items():add(key,value)
            print('QUERY',tid,speed,len(qt),flush=True)
    arrays={k:np.concatenate(v) for k,v in parts.items()};key=lambda a:np.ascontiguousarray(a,dtype='float32').view(np.dtype((np.void,18*4))).ravel();overlap=[]
    for p,k in [(c['bare'],'raw_state'),(str(Path(c['friction'])/'data.npz'),'raw_features'),('H:/a0509-data/graduate/datasets/20261125_c1c2_core_v01/independent_paired_query.npz','raw_state')]:
        old=load_npz(p,[k])[k];n=len(np.intersect1d(key(arrays['raw_state']),key(old)));assert n==0;overlap.append({'path':p,'exact_float32_overlap':n})
    target=dest(c,'datasets','PSFB-KAN_INDEPENDENT_QUERY.npz');save_npz(target,**arrays)
    dump(dest(c,'provenance','PSFB-KAN_QUERY_MANIFEST.json'),{'status':'PASS','created_utc':now(),'path':str(target),'sha256':sha(target),'states':len(arrays['state']),'trajectories':design['trajectories'],'speeds':design['speeds'],'selection_seal_sha256':sha(locked),'overlap':overlap,'max_contacts':contacts,'new_closed_loop_runs':0,'robot_executions':0,'generator':str(Path(__file__)),'generator_sha256':sha(__file__),'friction_formula_sha256':sha(ROOT/'pkan-robot-modeling/src/model/collect_friction.py'),'meaning':'offline inverse dynamics at paired analytic phase, dq*s/ddq*s^2, physical-time history; load-independent synthetic friction; no sensor noise'})
if __name__=='__main__':main()
