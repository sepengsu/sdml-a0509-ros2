from common import *
import pinocchio as pin
def main():
    c=config();m=pin.buildModelFromUrdf(str(Path(c['rbd_models'])/'bare_p0.urdf'));j=m.getJointId('joint_6');old=m.inertias[j].toDynamicParameters();d=load(out('prepared','tcc1_ag145_p05.npz'));raw=d['raw'][d['split']==2][:1000];D=np.array([800,800,800,600,600,600]);rows=[]
    for case in read(out('analysis','LATENCY_CASES.json')):
        z=pin.Model(m);z.inertias[j]=pin.Inertia.FromDynamicParameters(old+np.array(case['theta']));zd=z.createData();loadm=pin.Model(m);loadm.inertias[j]=pin.Inertia.FromDynamicParameters(old+np.array(case['load_theta']));ld=loadm.createData();times=[]
        for rep in range(3):
            tick=time.perf_counter()
            for r in raw:pin.rnea(z,zd,r[:6],r[6:12],r[12:18])+D*r[6:12]
            times.append((time.perf_counter()-tick)/len(raw)*1e6)
        extra=0.
        if case['model'].startswith('M4'):
            tick=time.perf_counter()
            for r in raw:
                pin.rnea(loadm,ld,r[:6],np.zeros(6),np.zeros(6));w=np.array([ld.f[k].vector for k in range(1,7)]);np.sqrt(np.sum(w[:,3:]**2,1)+.05**2*np.sum(w[:,:3]**2,1))
            extra=(time.perf_counter()-tick)/len(raw)*1e6
        rows.append({'model':case['model'],'rbd_single_state_us':float(np.mean(times)),'rbd_std_us':float(np.std(times,ddof=1)),'static_load_single_state_us':extra,'states':len(raw),'repeats':3})
    table(out('tables','RBD_INFERENCE_COST.csv'),rows)
if __name__=='__main__':main()
