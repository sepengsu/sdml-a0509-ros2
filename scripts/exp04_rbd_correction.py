"""Preserve float32 archive roundoff separately from the shared computed RBD."""
import argparse,sys,time
from pathlib import Path
import numpy as np,mujoco
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'data_analysis'));sys.path.insert(0,str(ROOT/'pkan-robot-modeling'))
from h1_metrics import read_json,write_json,sha256
from src.model.collect_friction import _inverse,_model_ids
p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);p.add_argument('--label',choices=['prepared','independent'],required=True)
a=p.parse_args();c=read_json(a.config);folder=Path(c['output']);dest=folder/'rbd_correction'/a.label
if dest.exists():raise FileExistsError(dest)
dest.mkdir(parents=True);source=folder/a.label/'data.npz';meta=read_json(source.with_name('manifest.json'))
assert sha256(source)==meta['data_sha256']
with np.load(source) as z:x=z['raw_features'];reference=z['reference']
model=mujoco.MjModel.from_xml_path(str(Path(c['model_root'])/'ag145_p10.xml'));data=mujoco.MjData(model);qpos,dofs,_=_model_ids(model)
start=time.perf_counter();rbd=np.array([_inverse(model,data,r[:6],r[6:12],r[12:18],qpos,dofs) for r in x])
correction=rbd-reference
assert np.max(np.abs(correction))<c['original_scene_tolerance_nm']
np.savez_compressed(dest/'correction.npz',rbd_nm=rbd,correction_nm=correction)
write_json(dest/'manifest.json',{'source_sha256':sha256(source),'output_sha256':sha256(dest/'correction.npz'),
 'max_abs_roundoff_nm':float(np.abs(correction).max()),'rows':len(x),'elapsed_s':time.perf_counter()-start,
 'definition':'computed RBD from saved float32 states minus archived float32 reference; total prediction error = correction + predicted friction - archived delta',
 'training_note':'all residual families fit the same original delta-friction target; quantization correction is used consistently in total torque evaluation'})
print('RBD CORRECTION',a.label,len(x),float(np.abs(correction).max()),flush=True)
