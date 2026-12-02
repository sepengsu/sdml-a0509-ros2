"""Fresh sealed T61--T64 paired analytic query with causal dense state history."""
from pathlib import Path
import importlib.util
ROOT=Path(__file__).resolve().parents[2]
def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def main():
    C=module('reuse_query_context',ROOT/'experiments/20261126_function_reuse_refinement/common.py');c=C.config();seal=C.read(C.out('provenance','PSFB-KAN_ALL_CHOICES_SEALED.json'));assert all(C.sha(r['path'])==r['sha256'] for r in seal['files']);provider=module('reuse_original_query',ROOT/'sdml-a0509-ros2/scripts/psfb_kan_query.py');provider.config=lambda:c;provider.main();np=C.np;q=C.load_npz(C.out('datasets','PSFB-KAN_INDEPENDENT_QUERY.npz'));rng=np.random.default_rng(c['query']['seed']);parts={};takes=[];offset=0
    for tid in c['query']['trajectories']:
        de=c['query'];omega=2*np.pi*rng.uniform(*de['frequency_hz'],size=(6,2));phase=rng.uniform(-np.pi,np.pi,(6,2));points=np.arange(de['trim_phase_s'],de['duration_phase_s']+1e-6,de['phase_step_s'])
        for speed in de['speeds']:
            t=np.arange(0,de['duration_phase_s']/speed+.10001,.1);qq,v,a=provider.curve(t*speed,omega,phase,np.array(de['center_rad']),np.array(de['amplitude_rad']));v*=speed;a*=speed**2;take=np.rint(points/speed/.1).astype(int);takes.extend(offset+take);offset+=len(t)
            for k,value in {'q':qq,'v':v,'a':a,'time_s':t,'trajectory':np.full(len(t),tid),'speed':np.full(len(t),speed)}.items():parts.setdefault(k,[]).append(value)
    arrays={k:np.concatenate(v) for k,v in parts.items()};takes=np.array(takes);gap=float(abs(np.c_[arrays['q'][takes],arrays['v'][takes],arrays['a'][takes]]-q['raw_state']).max());assert gap<1e-12;C.save_npz(C.out('datasets','DENSE_CAUSAL_QUERY.npz'),**arrays,take=takes)
    key=lambda a:np.ascontiguousarray(a,dtype='float32').view(np.dtype((np.void,72))).ravel();old=C.load_npz(C.la('datasets','PSFB-KAN_INDEPENDENT_QUERY.npz'),['raw_state'])['raw_state'];overlap=len(np.intersect1d(key(q['raw_state']),key(old)));assert overlap==0
    C.dump(C.out('provenance','QUERY_NOVELTY.json'),{'status':'PASS','old_T57_T60_exact_overlap':overlap,'new_trajectories':de['trajectories'],'query_states':len(q['raw_state']),'dense_states':offset,'dense_selected_identity_max':gap,'state_law_initialization':'z0=0 at physical t=0 per trajectory/speed','closed_loop':False,'real_robot':False})
if __name__=='__main__':main()
