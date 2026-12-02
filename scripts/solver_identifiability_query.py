"""Small fresh analytic inverse-dynamics query, after solver/support seal."""
from pathlib import Path
import importlib.util
ROOT=Path(__file__).resolve().parents[2]
def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
def main():
    C=module('solver_query_context',ROOT/'experiments/solver_identifiability/common.py');c=C.config();lock=C.read(C.out('provenance','PSFB-KAN_ALL_CHOICES_SEALED.json'))
    for r in lock['code']+lock['files']+lock['models']:assert C.sha(r['path'])==r['sha256'],r['path']
    provider=module('solver_query_original_provider',ROOT/'sdml-a0509-ros2/scripts/psfb_kan_query.py');provider.config=lambda:c;provider.main();q=C.load_npz(C.out('datasets','PSFB-KAN_INDEPENDENT_QUERY.npz'),['raw_state'])['raw_state'];prev=C.load_npz(C.old('datasets','PSFB-KAN_INDEPENDENT_QUERY.npz'),['raw_state'])['raw_state'];np=C.np;key=lambda a:np.ascontiguousarray(a,dtype='float32').view(np.dtype((np.void,72))).ravel();n=len(np.intersect1d(key(q),key(prev)));assert n==0;C.dump(C.out('provenance','QUERY_NOVELTY.json'),{'status':'PASS','T45_T48_exact_overlap':n,'new_T49_T52_states':len(q),'source_generator_hash':C.sha(ROOT/'sdml-a0509-ros2/scripts/psfb_kan_query.py'),'closed_loop':False,'real_robot':False})
if __name__=='__main__':main()
