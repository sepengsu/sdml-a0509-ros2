"""T65-T68 sealed confirmation; no new control or closed-loop collection."""
from pathlib import Path
import importlib.util
ROOT=Path(__file__).resolve().parents[2]
def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def main():
    C=module('pi_fresh_query_common',ROOT/'experiments/20261126_physical_interpretability_identifiability/common.py');c=C.config();seal=C.read(C.out('provenance','PSFB-KAN_ALL_CHOICES_SEALED.json'));assert seal['status']=='sealed';assert all(C.sha(r['path'])==r['sha256'] for r in seal['files']);provider=module('pi_original_query_provider',ROOT/'sdml-a0509-ros2/scripts/psfb_kan_query.py');provider.config=lambda:c;provider.main();np=C.np;q=C.load_npz(C.out('datasets','PSFB-KAN_INDEPENDENT_QUERY.npz'));rng=np.random.default_rng(c['query']['seed']);parts={};takes=[];offset=0
    for tid in c['query']['trajectories']:
        de=c['query'];omega=2*np.pi*rng.uniform(*de['frequency_hz'],size=(6,2));phase=rng.uniform(-np.pi,np.pi,(6,2));points=np.arange(de['trim_phase_s'],de['duration_phase_s']+1e-6,de['phase_step_s'])
        for speed in de['speeds']:
            t=np.arange(0,de['duration_phase_s']/speed+.10001,.1);qq,v,a=provider.curve(t*speed,omega,phase,np.array(de['center_rad']),np.array(de['amplitude_rad']));v*=speed;a*=speed**2;take=np.rint(points/speed/.1).astype(int);takes.extend(offset+take);offset+=len(t)
            for key,value in {'q':qq,'v':v,'a':a,'time_s':t,'trajectory':np.full(len(t),tid),'speed':np.full(len(t),speed)}.items():parts.setdefault(key,[]).append(value)
    arrays={k:np.concatenate(v) for k,v in parts.items()};takes=np.array(takes);gap=float(abs(np.c_[arrays['q'][takes],arrays['v'][takes],arrays['a'][takes]]-q['raw_state']).max());assert gap<1e-12;C.save_npz(C.out('datasets','DENSE_CAUSAL_QUERY.npz'),**arrays,take=takes);key=lambda a:np.ascontiguousarray(a,dtype='float32').view(np.dtype((np.void,72))).ravel();old=C.load_npz(C.parent('datasets','PSFB-KAN_INDEPENDENT_QUERY.npz'),['raw_state'])['raw_state'];overlap=len(np.intersect1d(key(q['raw_state']),key(old)));assert overlap==0;C.dump(C.out('provenance','FRESH_QUERY_NOVELTY.json'),{'status':'PASS','old_T61_T64_exact_overlap':overlap,'new_ids':de['trajectories'],'dense_selected_identity_max':gap,'query_states':len(q['raw_state']),'query_generated_after_seal':True,'real_robot':False,'closed_loop':False});print('FRESH_CONFIRMATION_READY',len(q['raw_state']),flush=True)
if __name__=='__main__':main()
