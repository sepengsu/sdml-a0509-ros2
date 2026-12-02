from pathlib import Path
import csv, hashlib, json, os, sys, time
import numpy as np
HERE=Path(__file__).resolve().parent
REPO=HERE.parents[1]
GRAD=REPO.parent
sys.path[:0]=[str(GRAD/'pkan-robot-modeling'),str(GRAD/'data_analysis')]
OLD=['bare_p0','ag145_p0','ag145_p05','ag145_p10','mdpg_p0','mdpg_p05','mdpg_p10']
NEW=['tcc1_master_p0','tcc1_ag145_p0','tcc1_ag145_p05','tcc1_ag145_p10','tcc1_mdpg_p0','tcc1_mdpg_p05','tcc1_mdpg_p10']
def config(): return json.loads((HERE/'config.json').read_text(encoding='utf-8'))
def out(*p):
    root=Path(config()['output']).resolve(); path=root.joinpath(*p).resolve()
    assert root.is_relative_to(Path('H:/a0509-data/graduate').resolve()) and path.is_relative_to(root)
    path.parent.mkdir(parents=True,exist_ok=True)
    return path
def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(4*1024**2),b''):h.update(b)
    return h.hexdigest()
def convert(v):
    if isinstance(v,np.ndarray):return v.tolist()
    if isinstance(v,np.generic):return v.item()
    if isinstance(v,Path):return str(v)
    raise TypeError(type(v).__name__)
def dump(path,value):
    with Path(path).open('x',encoding='utf-8') as f:json.dump(value,f,indent=2,ensure_ascii=False,allow_nan=False,default=convert)
def read(path):return json.loads(Path(path).read_text(encoding='utf-8-sig'))
def save(path,**data):
    with Path(path).open('xb') as f:np.savez_compressed(f,**data)
def load(path):
    with np.load(path,allow_pickle=False) as z:return {k:z[k] for k in z.files}
def table(path,rows):
    keys=list(dict.fromkeys(k for r in rows for k in r))
    with Path(path).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
def history(v,dt):
    # Each caller supplies exactly one trajectory. All samples precede prediction time.
    t=np.arange(len(v))*dt
    return np.stack([np.column_stack([np.interp(t-lag*.1,t,v[:,j]) for lag in range(21)]) for j in range(6)],1).astype('float32')
def check_budget():
    p=out('provenance','START.json')
    if p.exists() and time.time()-read(p)['unix_start']>config()['execution_cap_seconds']:raise TimeoutError('Declared four-hour run cap reached')
