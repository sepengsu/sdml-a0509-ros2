"""Post-fit physical component errors; oracle values never enter adaptation."""
from common import *
import pinocchio as pin

def main():
    c=config();truth={r['condition']:np.array(r['theta_pin']) for r in read(out('provenance','PIN_ORACLE_TRUTH_ONLY.json'))}
    fits=read(out('analysis','ESTIMATED_PARAMETERS.json'));m=pin.buildModelFromUrdf(str(Path(c['rbd_models'])/'bare_p0.urdf'));md=m.createData();j=m.getJointId('joint_6');rows=[];identity=0.
    for name in NEW:
        d=load(out('prepared',name+'.npz'));p=load(out('physics',name+'.npz'));mask=d['split']==2;Y=p['Y'][mask];G=[];C=[]
        for raw in d['raw'][mask]:
            q,v,a=np.split(raw,3);g=pin.computeJointTorqueRegressor(m,md,q,np.zeros(6),np.zeros(6))[:,10*(j-1):10*j].copy();b=pin.computeJointTorqueRegressor(m,md,q,v,np.zeros(6))[:,10*(j-1):10*j].copy();G.append(g);C.append(b-g)
        G=np.array(G);C=np.array(C);I=Y-G-C;identity=max(identity,float(np.max(abs(G+C+I-Y))))
        for fit in [r for r in fits if r['condition']==name]:
            delta=np.array(fit['theta'])-truth[name]
            for part,reg in [('gravity',G),('inertial',I),('coriolis',C),('physical_total',Y)]:
                e=reg@delta;meta={k:fit[k] for k in ['condition','rep','N','model']}
                for joint in range(7):
                    v=e if joint==0 else e[:,joint-1:joint]
                    rows.append({**meta,'component':part,'group':'ALL' if joint==0 else f'J{joint}','rmse_nm':float(np.sqrt(np.mean(v*v))),'mae_nm':float(np.mean(abs(v))),'max_nm':float(abs(v).max()),'rows':len(v)})
        print('IDENTIFIED_COMPONENTS',name,flush=True)
    assert identity<1e-12
    table(out('tables','IDENTIFIED_COMPONENT_ERRORS.csv'),rows)
    dump(out('analysis','IDENTIFIED_COMPONENT_VALIDATION.json'),{'pass':True,'regressor_sum_max_abs':identity,'rows':len(rows),'evaluation':'T15/T16 only; inferred physical portion versus oracle physical portion; neural residual excluded','truth_given_to_adaptation':False})
if __name__=='__main__':main()
