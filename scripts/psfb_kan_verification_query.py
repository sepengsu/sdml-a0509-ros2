"""Reuse the verified offline query generator with a new sealed configuration."""
from pathlib import Path
import sys,importlib.util
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'experiments/psfb_kan_verification'))
from vcommon import *
def main():
    c=config();provider=ROOT/'sdml-a0509-ros2/scripts/psfb_kan_query.py';spec=importlib.util.spec_from_file_location('psfb_original_query_provider',provider);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);module.config=lambda:c;module.main()
    new=load_npz(out('datasets','PSFB-KAN_INDEPENDENT_QUERY.npz'),['raw_state'])['raw_state'];old=load_npz(Path(c['previous_root'])/'datasets/PSFB-KAN_INDEPENDENT_QUERY.npz',['raw_state'])['raw_state'];key=lambda x:np.ascontiguousarray(x,dtype='float32').view(np.dtype((np.void,72))).ravel();overlap=len(np.intersect1d(key(new),key(old)));assert overlap==0
    dump(out('provenance','PSFB-KAN_QUERY_NOVELTY.json'),{'status':'PASS','old_T29_T32_exact_overlap':overlap,'provider':str(provider),'provider_sha256':sha(provider),'wrapper_sha256':sha(__file__),'new_trajectories':c['query']['trajectories'],'new_closed_loop_runs':0})
    settings=read(ROOT/'pkan-robot-modeling/src/model/friction_collection_config.json');v=np.tile(np.linspace(-.2,.2,401)[:,None],(1,6));fc=np.array(settings['friction_base_nm'])*1.5;b=np.array(settings['viscous_base_nm_s_rad'])*1.5
    save_npz(out('datasets','PSFB-KAN_STATIC_PROBE.npz'),velocity_rad_s=v,history_velocity_rad_s=np.repeat(v[:,:,None],21,axis=-1),stribeck_nm=module._smooth_friction(v,fc,b,settings),asymmetric_nm=module._asymmetric_friction(v,fc,b,settings))
if __name__=='__main__':main()
