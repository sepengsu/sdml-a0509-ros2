"""Bounded independent H1 queries using the unchanged archived CoM integrator."""
from __future__ import annotations
import argparse
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import numpy as np

WORKSPACE=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(WORKSPACE/'data_analysis'))
from h1_metrics import read_json,write_json,sha256


def design(config,path):
    path=Path(path)
    if path.exists():raise FileExistsError(path)
    rng=np.random.default_rng(config['holdout']['seed'])
    centers=[[-.43,-.18,.33,.09,-.15,-.05],[-.62,-.02,.41,-.11,-.28,.12],
             [-.29,-.29,.18,.16,-.08,.18],[-.57,.06,.29,-.07,-.31,-.16]]
    designs={}
    for name,center in zip(config['holdout']['trajectories'],centers):
        components=[]
        for joint,amplitude in enumerate([.50,.48,.38,.32,.29,.30]):
            amp=amplitude*rng.uniform(.8,1.)
            cycles=rng.uniform(1.55,2.35)
            components.append([joint,float(np.degrees(amp)),float(cycles),float(rng.uniform(0,2*np.pi))])
            components.append([joint,float(np.degrees(amp*.15)),float(cycles*rng.uniform(1.7,2.1)),float(rng.uniform(0,2*np.pi))])
        designs[name]={'center_rad':center,'components_joint_amplitude_deg_cycles_phase_rad':components}
    result={'profile':'h1_independent_fourier_v1','seed':config['holdout']['seed'],
            'motion_duration_s':config['holdout']['motion_duration_s'],'ramp_s':config['holdout']['ramp_s'],
            'pre_hold_s':1.,'post_hold_s':1.,'sample_hz':100,'physics_dt_s':.002,
            'trajectories':designs,'new_physical_rollouts_not_observed_for_model_selection':True,
            'independence':'new frozen trajectory definitions; deterministic simulation, not independent hardware repeats'}
    write_json(path,result);print('DESIGN',str(path),'SHA256',sha256(path),flush=True)


def collector(config,design_path,output):
    source=Path(config['source']);file=source/'com_collect.py'
    spec=importlib.util.spec_from_file_location('archived_h1_com_collector',file)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    module.initialize(WORKSPACE/'sdml-a0509-ros2')
    frozen=read_json(design_path)
    # The original evaluator is generic over the design dictionary and timing.
    # Only its in-memory configuration is changed; no original source is edited.
    module.legacy.DURATION_S=frozen['motion_duration_s']
    module.legacy.RAMP_S=frozen['ramp_s']
    module.legacy.AMPLITUDE_SCALE=(1.,)*6
    for name,entry in frozen['trajectories'].items():
        module.legacy.DESIGNS[name]=(entry['center_rad'],entry['components_joint_amplitude_deg_cycles_phase_rad'])
    cfg=read_json(source/'config.json')
    cfg.update({'experiment':'h1_independent_fourier_v1','trajectory_profile':frozen['profile'],
                'trajectories':list(frozen['trajectories']),'duration_s':frozen['motion_duration_s']+2.})
    identity=sha256(design_path)
    output=Path(output)
    return module,cfg,identity


def preflight(config,design_path,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    source=Path(config['source']);shutil.copytree(source/'models',output/'models')
    module,cfg,identity=collector(config,design_path,output)
    write_json(output/'config.json',cfg)
    write_json(output/'design.json',read_json(design_path))
    records=[]
    for trajectory in cfg['trajectories']:
        ref=module.reference(output,trajectory,cfg,identity)
        low,high=np.asarray(module.POSITION_LIMITS).T
        for offset in config['offsets_mm']:
            model=module.mj.MjModel.from_xml_path(str(module.model_path(output,offset)))
            data=module.mj.MjData(model);peak=np.zeros(6);contacts=0
            for q,v,a in zip(ref['q'],ref['dq'],ref['ddq']):
                torque=module.inverse(model,data,q,v,a);peak=np.maximum(peak,np.abs(torque));contacts+=data.ncon
            if contacts or np.any(peak>.95*module.legacy.TORQUE_LIMITS):
                raise RuntimeError('independent design failed contact/torque envelope gate')
            records.append({'trajectory':trajectory,'offset_mm':offset,'planned_peak_nm':peak.tolist(),
                            'position_min_rad':ref['q'].min(0).tolist(),'position_max_rad':ref['q'].max(0).tolist(),
                            'velocity_max_rad_s':np.abs(ref['dq']).max(0).tolist(),'contacts':contacts})
    write_json(output/'preflight.json',{'pass':True,'design_sha256':identity,'runs_planned':12,
                                      'rows_planned':12*len(ref['time_s']),'records':records,
                                      'source_collector_sha256':sha256(source/'com_collect.py'),
                                      'wrapper_sha256':sha256(__file__),'stage':'static preflight; no physical integration yet'})
    print(json.dumps({'preflight':'passed','runs':12,'rows_planned':12*len(ref['time_s'])}),flush=True)


def collect(config,design_path,output,training):
    output=Path(output);training=Path(training)
    proof=read_json(output/'preflight.json');seal=read_json(training/'training_seal.json')
    if seal['status']!='training_sealed':raise ValueError('model choices must be frozen before new query collection')
    if proof['design_sha256']!=sha256(design_path):raise ValueError('holdout design changed')
    if seal.get('independent_design_sha256')!=sha256(design_path):raise ValueError('training seal did not freeze this design')
    if proof['wrapper_sha256']!=sha256(__file__):raise ValueError('holdout collector changed after preflight')
    module,cfg,identity=collector(config,design_path,output)
    if proof['source_collector_sha256']!=sha256(Path(config['source'])/'com_collect.py'):raise ValueError('source integrator changed')
    for trajectory in cfg['trajectories']:
        for offset in config['offsets_mm']:
            folder=module.folder_for(output,trajectory,offset)
            previous=module.completed(folder,identity)
            if previous is not None:
                if not previous['quality_pass']:raise RuntimeError('existing query run failed quality')
                continue
            if folder.exists() and any(folder.iterdir()):raise RuntimeError('incomplete run retained; use a new attempt root')
            result=module.run_trial(output,trajectory,offset,cfg,identity)
            if not result['quality_pass']:raise RuntimeError('independent query quality failed')
    summary=module.summarize(output,cfg,identity)
    write_json(output/'collection_proof.json',{'pass':summary['complete'] and summary['all_quality_passed'],
                                             'training_seal_sha256':sha256(training/'training_seal.json'),
                                             'design_sha256':identity,'no_query_labels_for_selection':True})


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('stage',choices=['design','preflight','collect'])
    p.add_argument('--config',type=Path,required=True);p.add_argument('--design',type=Path,required=True)
    p.add_argument('--output',type=Path);p.add_argument('--training',type=Path)
    args=p.parse_args();config=read_json(args.config)
    if args.stage=='design':design(config,args.design)
    elif args.stage=='preflight':preflight(config,args.design,args.output)
    else:collect(config,args.design,args.output,args.training)


if __name__=='__main__':main()
