"""Stream audit raw files; preserve every 100 Hz adaptation row, never source writes."""
from common import *
import io, math, shutil, xml.etree.ElementTree as ET
import mujoco as mj
sys.path[:0]=[str(REPO/'src/a0509_dynamics_experiment')]
from a0509_dynamics_experiment.wide16_trajectory import generate_wide
from a0509_dynamics_experiment.dataset_exporter import DYNAMICS_COLUMNS

def main():
    c=config();root=Path(c['output']);root.mkdir(parents=True,exist_ok=True)
    start=out('provenance','START.json')
    if not start.exists():dump(start,{'unix_start':time.time(),'run_id':c['run_id'],'cap_seconds':c['execution_cap_seconds'],'free_bytes':shutil.disk_usage(root).free})
    if out('provenance','DATA_AUDIT.json').exists():print('DATA_AUDIT already complete');return
    ref=Path(c['reference']);target=Path(c['target']);rm=read(ref/'manifest.json');tm=read(target/'manifest.json')
    assert tm['complete'] and tm['completed_trials']==112 and tm['rows']==5062512
    assert rm['profile']=='wide16_v3' and rm['stride']==25 and len(rm['trials'])==112
    assert sha(ref/'dataset.npz')==rm['dataset_sha256']
    inputs=[{'path':str(p),'sha256':sha(p)} for p in [ref/'manifest.json',ref/'dataset.npz',target/'experiment.json',target/'manifest.json',target/'preflight_report.json']]
    dump(out('provenance','INPUTS.json'),inputs)
    plans={}
    for n in range(1,17):
        p=generate_wide(f'T{n}');plans[n]=np.array([v.q_rad for v in p.points])
    a=load(ref/'dataset.npz');records=[];seen_hash={}
    def verify(path,digest):
        if path not in seen_hash:seen_hash[path]=sha(path)
        assert seen_hash[path]==digest,('hash',path)
    for code,name in enumerate(OLD):
        path=out('prepared',name+'.npz')
        if path.exists():continue
        parts={}
        for n in range(1,17):
            m=(a['condition']==code)&(a['trajectory']==n);x=a['features'][m].astype('float64');y=a['tau_reference'][m].astype('float64')
            assert len(x)==1809 and np.isfinite(x).all() and np.isfinite(y).all()
            t=np.arange(len(x))*.25;keep=t>=c['warmup_seconds'];target_gap=float(abs(x[:,:6]-plans[n][::25]).max());assert target_gap<.05
            vals={'raw':x[:,:18],'features':x,'y':y,'history':history(x[:,6:12],.25),'time':t,
                  'trajectory':np.full(len(t),n,dtype='uint8'),'split':a['split'][m]}
            for k,v in vals.items():parts.setdefault(k,[]).append(v[keep])
        save(path,**{k:np.concatenate(v) for k,v in parts.items()})
        print('REFERENCE',name,flush=True)
    for code,name in enumerate(NEW):
        path=out('prepared',name+'.npz');fullpath=out('prepared',name+'_train100.npz')
        if path.exists() and fullpath.exists():continue
        parts={};full={}
        for n in range(1,17):
            folder=target/'simulation'/f'T{n}'/name/'trial_001';meta=read(folder/'metadata.json');proof=read(folder/'completion.json')
            assert proof['identity']==tm['identity'] and meta['quality']['rows_written']==45201
            assert meta['trajectory_config']['profile']=='wide16_v3' and meta['trajectory_config']['sample_hz']==100
            assert meta['report']['torque_limit_samples']==0 and meta['report']['cross_robot_contacts']==0
            assert meta['torque_audit']['pass'] and meta['joint_order']==[f'joint_{j}' for j in range(1,7)]
            assert meta['dataset_split']==('train' if n<=12 else 'validation' if n<=14 else 'test')
            raw=np.empty((45201,18));tau=np.empty((45201,6));times=np.empty(45201)
            h=hashlib.sha256();closure=0.;qgap=0.
            with (folder/'dynamics.csv').open('rb') as f:
                def lines():
                    for line in f:h.update(line);yield line.decode('utf-8')
                reader=csv.reader(lines());header=next(reader);assert header==DYNAMICS_COLUMNS
                ix={k:header.index(k) for k in header};cols=[ix[f'{s}{j}'] for s in ['q','dq','ddq'] for j in range(1,7)]
                targetcols=[ix[f'target_q{j}'] for j in range(1,7)]
                for count,row in enumerate(reader,1):
                    i=count-1;assert i<45201
                    raw[i]=[float(row[k]) for k in cols];tau[i]=json.loads(row[ix['qfrc_inverse']]);times[i]=float(row[ix['ros_time_s']])
                    qgap=max(qgap,float(np.max(np.abs(np.array([float(row[k]) for k in targetcols])-plans[n][i]))))
                    if i%100==0:closure=max(closure,float(abs(tau[i]-np.array(json.loads(row[ix['qfrc_actuator']]))-np.array(json.loads(row[ix['qfrc_applied']]))).max()))
            assert count==45201 and np.isfinite(raw).all() and np.isfinite(tau).all()
            assert np.max(abs(times-np.arange(45201)/100))<1e-9 and qgap<1e-12 and closure<1e-6
            seen_hash[folder/'dynamics.csv']=h.hexdigest()
            for rel,digest in proof['artifacts_sha256'].items():
                p=(target/rel).resolve();assert p.is_relative_to(target.resolve());verify(p,digest)
            feat=np.zeros((len(raw),22));feat[:,:18]=raw;feat[:,18+(0 if code==0 else 1 if code<4 else 2)]=1.;feat[:,21]=[0,0,.5,1,0,.5,1][code]
            H=history(raw[:,6:12],.01);keep=(times>=c['warmup_seconds']);thin=(np.arange(len(raw))%25==0)&keep
            vals={'raw':raw,'features':feat,'y':tau,'history':H,'time':times,'trajectory':np.full(len(raw),n,dtype='uint8'),
                  'split':np.full(len(raw),0 if n<=12 else 1 if n<=14 else 2,dtype='uint8')}
            for k,v in vals.items():
                parts.setdefault(k,[]).append(v[thin])
                if n<=12:full.setdefault(k,[]).append(v[keep])
            records.append({'condition':name,'trajectory':n,'rows':count,'dt':.01,'target_q_max_gap':qgap,'sampled_torque_closure_max':closure,'dynamics_sha256':h.hexdigest()})
            print('AUDIT',name,f'T{n}',count,flush=True);check_budget()
        if not path.exists():save(path,**{k:np.concatenate(v) for k,v in parts.items()})
        if not fullpath.exists():save(fullpath,**{k:np.concatenate(v) for k,v in full.items()})
    # Evaluation-only physical truth is aggregated from the actual fixed assemblies.
    props=[]
    for name in OLD+NEW:
        original=target/'models/conditions'/f'{name}.xml';tree=ET.parse(original)
        for el in tree.iter():
            p=el.get('file')
            if p and p.startswith('/workspace/'):el.set('file',str(REPO/p[len('/workspace/'):]).replace('\\','/'))
            if p and p.startswith('/experiment/'):el.set('file',str(target/p[len('/experiment/'):]).replace('\\','/'))
        path=out('provenance','models',name+'.xml');tree.write(path,encoding='utf-8',xml_declaration=True)
        model=mj.MjModel.from_xml_path(str(path));d=mj.MjData(model);mj.mj_forward(model,d);flange=model.body('link_6').id
        descendants={flange}
        for j in range(1,model.nbody):
            if int(model.body_parentid[j]) in descendants:descendants.add(j)
        mass=0.;h=np.zeros(3);I=np.zeros((3,3));R=d.xmat[flange].reshape(3,3)
        for j in descendants-{flange}:
            m=model.body_mass[j];r=R.T@(d.xipos[j]-d.xpos[flange]);axes=R.T@d.ximat[j].reshape(3,3)
            mass+=m;h+=m*r;I+=axes@np.diag(model.body_inertia[j])@axes.T+m*((r@r)*np.eye(3)-np.outer(r,r))
        theta=np.r_[mass,h,I[0,0],I[0,1],I[1,1],I[0,2],I[1,2],I[2,2]]
        props.append({'condition':name,'theta':theta,'mass':mass,'damping':model.dof_damping,'gravity':model.opt.gravity,
                      'flange_position':d.xpos[flange],'flange_rotation':R,'source_sha256':sha(original),'physical_truth_evaluation_only':True})
    dump(out('provenance','ORACLE_TRUTH_ONLY.json'),props)
    table(out('tables','DATA_AUDIT.csv'),records)
    dump(out('provenance','DATA_AUDIT.json'),{'pass':True,'new_trials':len(records),'new_rows':sum(r['rows'] for r in records),
         'original_raw_100hz_available':False,'reference_groups':112,'reference_rows':202608,'analysis_hz':4,'target_adaptation_hz':100,
         'warmup_exclusion_s':c['warmup_seconds'],'all_artifact_hashes_verified':len(seen_hash),'source_initialization_difference_disclosed':True,
         'history':'old: causal linear interpolation of 4Hz measured velocities to lag grid0.1s; new: exact100Hz measured lags; no future observations',
         'inputs':inputs,'seconds':time.time()-read(start)['unix_start']})
    print('DATA_AUDIT_PASS',flush=True)
if __name__=='__main__':main()
