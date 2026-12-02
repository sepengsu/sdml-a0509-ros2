"""Exact existing Pinocchio RBD, torque regressor and affine static load features."""
from common import *
import pinocchio as pin

def main():
    if out('provenance','PHYSICS_PASS.json').exists():print('PHYSICS already complete',flush=True);return
    c=config();truth={r['condition']:r for r in read(out('provenance','ORACLE_TRUTH_ONLY.json'))};source=Path(c['rbd_models'])/'bare_p0.urdf'
    model=pin.buildModelFromUrdf(str(source));j=model.getJointId('joint_6');data=model.createData();pin.forwardKinematics(model,data,np.zeros(6));pose=data.oMi[j]
    # Explicitly reconcile the MuJoCo flange frame with the Pinocchio joint frame.
    for name,r in truth.items():
        rot=pose.rotation.T@np.array(r['flange_rotation']);trans=pose.rotation.T@(np.array(r['flange_position'])-pose.translation)
        inert=pin.Inertia.FromDynamicParameters(np.array(r['theta'])) if r['mass']>1e-12 else pin.Inertia.Zero();placed=pin.SE3(rot,trans).act(inert);r['theta_pin']=placed.toDynamicParameters().copy()
    if not out('provenance','PIN_ORACLE_TRUTH_ONLY.json').exists():dump(out('provenance','PIN_ORACLE_TRUTH_ONLY.json'),list(truth.values()))
    mods=[model]
    for k in range(4):
        m=pin.Model(model);t=m.inertias[j].toDynamicParameters().copy();t[k]+=1;m.inertias[j]=pin.Inertia.FromDynamicParameters(t);mods.append(m)
    datas=[m.createData() for m in mods];records=[]
    for name in OLD+NEW:
        for suffix in (['','_train100'] if name in NEW else ['']):
            path=out('physics',name+suffix+'.npz')
            if path.exists():
                with np.load(path) as z:oracle=z['oracle']
                with np.load(out('prepared',name+suffix+'.npz')) as z:y=z['y']
                records.append({'condition':name,'suffix':suffix,'rows':len(y),'oracle_max_error_nm':float(abs(oracle-y).max()),'urdf_sha256':sha(source)})
                continue
            d=load(out('prepared',name+suffix+'.npz'));raw=d['raw'];n=len(raw);nom=np.empty((n,6));Y=np.empty((n,6,10));w0=np.empty((n,6,6),dtype='float32');W=np.empty((n,6,6,4),dtype='float32');grav=np.empty((n,6));inertia=np.empty((n,6));coriolis=np.empty((n,6))
            theta=np.array(truth[name]['theta_pin']);D=np.array(truth[name]['damping']);maximum=0.
            m=pin.Model(model);m.inertias[j]=pin.Inertia.FromDynamicParameters(model.inertias[j].toDynamicParameters()+theta);md=m.createData()
            for k,(q,v,a) in enumerate(raw.reshape(-1,3,6)):
                nom[k]=pin.rnea(model,data,q,v,a).copy()+D*v;Y[k]=pin.computeJointTorqueRegressor(model,data,q,v,a)[:,10*(j-1):10*j]
                pin.rnea(model,datas[0],q,np.zeros(6),np.zeros(6));wb=np.array([datas[0].f[z].vector for z in range(1,7)]);w0[k]=wb
                for b in range(4):
                    pin.rnea(mods[b+1],datas[b+1],q,np.zeros(6),np.zeros(6));W[k,:,:,b]=np.array([datas[b+1].f[z].vector for z in range(1,7)])-wb
                if not suffix:
                    grav[k]=pin.rnea(m,md,q,np.zeros(6),np.zeros(6));bias=pin.rnea(m,md,q,v,np.zeros(6)).copy();coriolis[k]=bias-grav[k];inertia[k]=nom[k]+Y[k]@theta-D*v-bias
                if k%10000==0:print('PHYSICS',name+suffix,k,n,flush=True);check_budget()
            oracle=nom+Y@theta;maximum=float(abs(oracle-d['y']).max());assert maximum<.002,(name,maximum)
            values={'nominal':nom,'Y':Y,'wrench_base':w0,'wrench_reg':W,'oracle':oracle}
            if not suffix:values.update(gravity=grav,inertial=inertia,coriolis=coriolis,passive_compensation=raw[:,6:12]*D)
            save(path,**values);records.append({'condition':name,'suffix':suffix,'rows':n,'oracle_max_error_nm':maximum,'urdf_sha256':sha(source)})
    table(out('tables','PHYSICS_VALIDATION.csv'),records)
    dump(out('provenance','PHYSICS_PASS.json'),{'pass':True,'engine':pin.__version__,'records':records,'oracle_truth_given_to_learners':False,'parameter_order':['m','hx','hy','hz','Ixx','Ixy','Iyy','Ixz','Iyz','Izz']})
if __name__=='__main__':main()
