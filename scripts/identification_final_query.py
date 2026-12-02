"""Generate a small fresh offline query after final identification lock."""
from pathlib import Path
import sys,importlib.util
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'experiments/identification_final'))
from idcommon import *
def main():
    c=config();lock=read(out('provenance','PSFB-KAN_ALL_CHOICES_SEALED.json'));assert lock['status']=='sealed' and lock['fits_sha256']==sha(out('identification','FITS.json'))
    for r in lock['models']+lock['code']:assert sha(r['path'])==r['sha256']
    provider=ROOT/'sdml-a0509-ros2/scripts/psfb_kan_query.py';spec=importlib.util.spec_from_file_location('id_fresh_query_provider',provider);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);m.config=lambda:c;m.main()
    q=load_npz(out('datasets','PSFB-KAN_INDEPENDENT_QUERY.npz'),['raw_state'])['raw_state'];old=load_npz(previous('datasets','PSFB-KAN_INDEPENDENT_QUERY.npz'),['raw_state'])['raw_state'];key=lambda a:np.ascontiguousarray(a,dtype='float32').view(np.dtype((np.void,72))).ravel();overlap=len(np.intersect1d(key(q),key(old)));assert overlap==0
    dump(out('provenance','QUERY_NOVELTY.json'),{'status':'PASS','T41_T44_exact_overlap':overlap,'T45_T48_states':len(q),'provider_sha256':sha(provider),'wrapper_sha256':sha(__file__),'new_closed_loop_runs':0})
if __name__=='__main__':main()
