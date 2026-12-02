from pathlib import Path
import json,csv,hashlib,sys,os,time
import numpy as np
HERE=Path(__file__).resolve().parent
REPO=HERE.parents[1]
GRAD=REPO.parent
CONFIG=json.loads((HERE/'config.json').read_text(encoding='utf-8'))
ROOT=Path(CONFIG['output']).resolve()
assert ROOT.is_relative_to(Path('H:/a0509-data/graduate/reports').resolve())
KEYS=['psfb_kan_20261125','psfb_kan_final_verification_20261125','physical_identification_final_20261125','solver_identifiability_audit_20261125','load_aware_psfb_kan_20261126','function_reuse_refinement_20261126','physical_interpretability_identifiability_20261126','experiment04_tcc1_adaptation_20261126']
LABELS=['기초 PSFB-KAN','성능 개선·확증','물리 식별','Solver·가진 감사','Load-aware 확장','함수 재사용·경량화','물리 해석·식별 가능성','TCC1 미학습 구성']
def read(p):return json.loads(Path(p).read_text(encoding='utf-8-sig'))
def out(*parts):
    p=ROOT.joinpath(*parts).resolve();assert p.is_relative_to(ROOT);p.parent.mkdir(parents=True,exist_ok=True);return p
def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(4*1024**2),b''):h.update(b)
    return h.hexdigest()
def dump(p,value):
    payload=json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)
    with Path(p).open('x',encoding='utf-8') as f:f.write(payload)
def table(p,rows):
    keys=list(dict.fromkeys(k for r in rows for k in r))
    with Path(p).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
def fmt(x):return f'{float(x):.6g}'
def mean(rows,key):
    assert rows,('Empty aggregation',key)
    values=[float(r[key]) for r in rows];assert np.isfinite(values).all(),key
    return float(np.mean(values))
