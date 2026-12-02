"""Fresh T53-T56 analytic offline inverse dynamics after 1126 choice seal."""
from pathlib import Path
import importlib.util
ROOT=Path(__file__).resolve().parents[2]
def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def main():
    C=module('la_query_context',ROOT/'experiments/20261126_load_aware_psfb_kan/common.py');c=C.config();seal=C.read(C.out('provenance','PSFB-KAN_ALL_CHOICES_SEALED.json'))
    for r in seal['files']:assert C.sha(r['path'])==r['sha256'],r['path']
    provider=module('la_original_query_provider',ROOT/'sdml-a0509-ros2/scripts/psfb_kan_query.py');provider.config=lambda:c;provider.main();np=C.np;q=C.load_npz(C.out('datasets','PSFB-KAN_INDEPENDENT_QUERY.npz'),['raw_state'])['raw_state'];prev=C.load_npz(Path(c['root']).parent/'SOLVER_IDENTIFIABILITY_AUDIT_20261125_v01/datasets/PSFB-KAN_INDEPENDENT_QUERY.npz',['raw_state'])['raw_state'];key=lambda a:np.ascontiguousarray(a,dtype='float32').view(np.dtype((np.void,72))).ravel();overlap=len(np.intersect1d(key(q),key(prev)));assert overlap==0;pilot=C.load_npz(Path(c['pilot_root'])/'datasets/PSFB-KAN_INDEPENDENT_QUERY.npz',['raw_state'])['raw_state'] if c.get('pilot_root') else prev;pilot_overlap=len(np.intersect1d(key(q),key(pilot)));assert pilot_overlap==0;C.dump(C.out('provenance','QUERY_NOVELTY.json'),{'status':'PASS','old_T49_T52_overlap':overlap,'pilot_T53_T56_overlap':pilot_overlap,'new_states':len(q),'trajectory_ids':c['query']['trajectories'],'closed_loop':False,'real_robot':False})
if __name__=='__main__':main()
