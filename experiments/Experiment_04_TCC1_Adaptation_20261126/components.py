"""Same-state TCC1 physical change decomposition, evaluated separately from learners."""
from common import *
import pinocchio as pin
def main():
    c=config();truth={r['condition']:np.array(r['theta_pin']) for r in read(out('provenance','PIN_ORACLE_TRUTH_ONLY.json'))};m=pin.buildModelFromUrdf(str(Path(c['rbd_models'])/'bare_p0.urdf'));md=m.createData();j=m.getJointId('joint_6');rows=[];properties_rows=[]
    for old,name in zip(OLD,NEW):
        d=load(out('prepared',name+'.npz'));p=load(out('physics',name+'.npz'));delta=truth[name]-truth[old];pieces={k:[] for k in ['gravity','coriolis','inertial']}
        for raw,Y in zip(d['raw'],p['Y']):
            q,v,a=np.split(raw,3);G=pin.computeJointTorqueRegressor(m,md,q,np.zeros(6),np.zeros(6))[:,10*(j-1):10*j].copy();B=pin.computeJointTorqueRegressor(m,md,q,v,np.zeros(6))[:,10*(j-1):10*j].copy();pieces['gravity'].append(G@delta);pieces['coriolis'].append((B-G)@delta);pieces['inertial'].append((Y-B)@delta)
        pieces={k:np.array(v) for k,v in pieces.items()};total=p['Y']@delta;gap=float(abs(sum(pieces.values())-total).max());assert gap<1e-10
        oldd=load(out('prepared',old+'.npz'));observed=d['y']-oldd['y'];save(out('analysis','components_'+name+'.npz'),**pieces,total=total,observed=observed,before=oldd['y'],after=d['y'],time=d['time'],trajectory=d['trajectory'])
        for part,val in {**pieces,'total':total,'recorded_difference':observed}.items():rows.append({'condition':name,'component':part,'rms_nm':float(np.sqrt(np.mean(val**2))),'max_nm':float(abs(val).max()),'sum_identity_max_nm':gap})
        before=pin.Inertia.FromDynamicParameters(truth[old]) if truth[old][0]>1e-12 else pin.Inertia.Zero();after=pin.Inertia.FromDynamicParameters(truth[name]);properties_rows.append({'condition':name,'old_mass_kg':before.mass,'new_mass_kg':after.mass,'added_mass_kg':after.mass-before.mass,'old_com_m':before.lever.tolist(),'new_com_m':after.lever.tolist(),'central_inertia_change_kg_m2':float(np.linalg.norm(after.inertia-before.inertia))})
        print('COMPONENTS',name,flush=True)
    table(out('tables','PHYSICAL_COMPONENT_CHANGE.csv'),rows);dump(out('analysis','TOOL_PROPERTY_CHANGE.json'),properties_rows)
if __name__=='__main__':main()
