"""Leakage repair: retain legacy weights, train clean source functions and repeat M3/M4."""
from common import *
from learn import *
from src.model.psfb_kan_refinement import train_refined,pod_coordinates
from src.model.function_reuse_model import p7

def clean_source():
    c=config();torch.set_num_threads(c['cpu_threads']);torch.backends.cuda.matmul.allow_tf32=False
    oldroot=Path(c['pretrained']).parent/'PSFB-KAN_VERIFICATION_20261125_v01';full=load(Path(c['pretrained']).parent.parent/'EXP04/20261124_exp04_actual_v01/prepared/data.npz');obs=load(oldroot/'datasets/PSFB-KAN_SOURCE_OBSERVATIONS.npz');kin=load(Path(c['pretrained']).parent/'PSFB-KAN_20261125_v01/datasets/PSFB-KAN_COMMON_BARE.npz')
    ti=obs['train_indices'];vi=obs['validation_indices'];keep=full['trajectory'][ti]<=12;assert np.all(full['trajectory'][vi]<=12)
    H=np.stack([full['history'][:,[12+j]+[24+6*k+j for k in range(20)]] for j in range(6)],1).astype('float32')*.2
    trH=H[ti[keep]];vaH=H[vi];y=obs['train_residual_nm'][keep];vy=obs['validation_residual_nm'];mean=trH.mean(0);scale=np.maximum(trH.std(0),.01);tt,tv,mask,_=pod_coordinates(y,vy,5)
    lmdata=load(Path(c['pretrained']).parent/'LA_PSFB_KAN_20261126_v02/datasets/SOURCE_OBSERVATIONS.npz');tr=lmdata['train'];tr=tr[lmdata['trajectory'][tr]<=12];va=lmdata['validation'];assert np.all(lmdata['trajectory'][va]<=12)
    if not out('provenance','SOURCE_LINEAGE_AUDIT.json').exists():dump(out('provenance','SOURCE_LINEAGE_AUDIT.json'),{'legacy_source_campaign':'grid_16_wide_v3','legacy_source_training_trajectories':np.unique(full['trajectory'][ti]),'current_test':[15,16],'legacy_weights_have_T15_source_exposure':True,'clean_source_train_trajectories':np.unique(full['trajectory'][ti[keep]]),'clean_internal_validation_trajectories':np.unique(full['trajectory'][vi]),'clean_LM_source_train_trajectories':np.unique(lmdata['trajectory'][tr]),'clean_source_has_T15_T16':False,'trigger':'lineage audit, not target scores','legacy_source_manifest':str(Path(c['reference']).parent/'friction_diverse_v1/manifest.json'),'source_observations_sha256':sha(oldroot/'datasets/PSFB-KAN_SOURCE_OBSERVATIONS.npz')})
    previous=read(GRAD/'experiments/psfb_kan_verification/PSFB-KAN_CONFIG.json');previous.update(total_updates=6000,pod_updates=3000,patience=10**9)
    models=read(Path(c['pretrained'])/'source_training/MODELS.json');old=[data(n) for n in OLD]
    for seed in c['seeds']:
        basepath=out('source_clean',f'base_KAN_seed{seed}.pt')
        if not basepath.exists():
            record=next(r for r in models if r['name']=='KAN_S0' and r['seed']==seed);legacy=torch.load(record['base_path'],weights_only=False,map_location='cpu')
            bc=train_refined('KAN',5,seed,trH,y,vaH,vy,mean,scale,previous,pod=(tt,tv,mask),reg=kin['regressor'][ti[keep]],vreg=kin['regressor'][vi],diagnostic_reg=kin['regressor'][ti[keep]],width=8,alpha_o=legacy.get('alpha_o',.01),alpha_i=legacy.get('alpha_i',.01),use_batched_id=True)
            bc.update(clean_source=True,train_trajectory_ids=np.unique(full['trajectory'][ti[keep]]),validation_trajectory_ids=np.unique(full['trajectory'][vi]));torch_save(bc,basepath);print('CLEAN_BASE',seed,bc['fit_seconds'],flush=True)
        bc=torch.load(basepath,weights_only=False,map_location='cpu')
        lmpath=out('source_clean',f'LM_seed{seed}.pt')
        if not lmpath.exists():
            base=Functions(bc).to(DEVICE);phi=base.values(lmdata['history']);P=p7(lmdata['history'],lmdata['full_history']);C=lmdata['source_y'].shape[-1];loads=[];res=[]
            for k in range(C):
                th,_,_=physical(lmdata['Y'][tr],P[tr],lmdata['source_y'][tr,:,k]);w=lmdata['wrench_base']+lmdata['wrench_regressor']@th;loads.append(np.sqrt(np.sum(w[:,:,3:]**2,2)+.05**2*np.sum(w[:,:,:3]**2,2)));th,aa,_=physical(lmdata['Y'][tr],phi[tr],lmdata['source_y'][tr,:,k]);res.append(lmdata['source_y'][:,:,k]-lmdata['Y']@th-np.einsum('njk,jk->nj',phi,aa))
            L=np.stack(loads,1);L0=np.median(L[tr].reshape(-1,6),0);Ls=np.maximum(L[tr].reshape(-1,6).std(0),1.);res=np.stack(res,-1);teacher,_,_,_=pod_coordinates(res[tr],res[va],2);target=np.concatenate([phi[tr],teacher],-1)
            torch.manual_seed(seed);mod=Adapter('KAN','modulation',bc,False).to(DEVICE);opt=torch.optim.Adam(mod.parameters(),lr=.003);rng=np.random.default_rng(seed);H=lmdata['history'];theta=None;coef=None;best=float('inf');beststate=None;hist=[];tick=time.perf_counter()
            def inputs(indices):
                hh=H[indices];b=phi[indices];ell=(L[indices]-L0)/Ls;xx=np.concatenate([np.broadcast_to(((hh-mean)/scale)[:,None],(len(indices),C,6,21)),ell[:,:,:,None]],-1).reshape(-1,6,22);x0=xx.copy();x0[:,:,-1]=0;bb=np.broadcast_to(b[:,None],(len(indices),C,6,5)).reshape(-1,6,5);return tensor(xx),tensor(x0),tensor(bb)
            x,x0,b=inputs(tr);vx,vx0,vb=inputs(va);teach=tensor(np.broadcast_to(target[:,None],(len(tr),C,6,7)).reshape(-1,6,7).copy());yy=tensor(lmdata['source_y'][tr].transpose(0,2,1).reshape(-1,6));Y=tensor(np.broadcast_to(lmdata['Y'][tr,None],(len(tr),C,6,10)).reshape(-1,6,10).copy());cid=torch.arange(C,device=DEVICE).repeat(len(tr))
            for step in range(1,1201):
                ii=torch.tensor(rng.integers(0,len(x),512),device=DEVICE);opt.zero_grad(set_to_none=True);z=mod(x[ii],x0[ii],b[ii]);loss=(z-teach[ii]).square().mean() if step<=600 else (torch.einsum('nji,ni->nj',Y[ii],theta[cid[ii]])+(z*coef[cid[ii]]).sum(-1)-yy[ii]).square().mean()/max(float(np.mean(res[tr]**2)),1e-5);loss.backward();torch.nn.utils.clip_grad_norm_(mod.parameters(),10);opt.step()
                if step in [600,900,1200]:
                    with torch.no_grad():ps=mod(x,x0,b).cpu().numpy().astype('float64').reshape(len(tr),C,6,7);pv=mod(vx,vx0,vb).cpu().numpy().astype('float64').reshape(len(va),C,6,7)
                    fits=[physical(lmdata['Y'][tr],ps[:,k],lmdata['source_y'][tr,:,k]) for k in range(C)];ths=np.array([r[0] for r in fits]);aa=np.array([r[1] for r in fits]);pred=np.stack([lmdata['Y'][va]@ths[k]+np.einsum('njk,jk->nj',pv[:,k],aa[k]) for k in range(C)],-1);score=float(np.sqrt(np.mean((pred-lmdata['source_y'][va])**2)));theta=tensor(ths);coef=tensor(aa);hist.append({'step':step,'source_validation_rmse':score})
                    if score<best:best=score;beststate=copy.deepcopy(mod.state_dict())
            mod.load_state_dict(beststate)
            with torch.no_grad():delta=mod(x,x0,b).cpu().numpy()[:,:,5:]
            lc={'state':{k:v.cpu() for k,v in beststate.items()},'L0':L0,'Lscale':Ls,'delta_rms':np.maximum(np.sqrt(np.mean(delta**2,0)),1e-6),'mean':mean,'scale':scale,'clean_source':True,'history':hist,'fit_seconds':time.perf_counter()-tick,'updates':1200};torch_save(lc,lmpath);print('CLEAN_LM',seed,lc['fit_seconds'],flush=True)
        lc=torch.load(lmpath,weights_only=False,map_location='cpu')
        for mode in ['M3','M4']:
            path=out('source_clean',f'{mode}_seed{seed}.pt')
            if path.exists():continue
            net=Functions(bc,lc if mode=='M4' else None).to(DEVICE);contexts=[]
            for name,d in zip(OLD,old):
                trd=d['split']==0;r2,_,_=physical(d['Y'][trd],np.empty((int(trd.sum()),6,0)),(d['y']-d['nominal'])[trd]);phi=net.values(d['history'],load_feature(d,r2));th,a,pr=physical(d['Y'][trd],phi[trd],(d['y']-d['nominal'])[trd]);contexts.append({'condition':name,'theta':th,'coef':a,'load_theta':r2,'proof':pr})
            torch_save({'mode':mode,'state':net.cpu().state_dict(),'base_cp':bc,'lm_cp':lc if mode=='M4' else None,'contexts':contexts,'parameters':nparams(net),'clean_source':True},path)
    if not out('provenance','CLEAN_SOURCE_SEAL.json').exists():dump(out('provenance','CLEAN_SOURCE_SEAL.json'),{'files':[{'path':str(p),'sha256':sha(p)} for p in [HERE/'clean_control.py',HERE/'LEAKAGE_CORRECTION_KO.md',*sorted(out('source_clean').glob('*.pt'))]],'current_test_trajectories_excluded_from_pretraining':[15,16],'extra_test_based_tuning':False})

def clean_adapt():
    c=config();torch.set_num_threads(c['cpu_threads']);seal=read(out('provenance','CLEAN_SOURCE_SEAL.json'));assert all(sha(r['path'])==r['sha256'] for r in seal['files'])
    oldtests=[take(data(n),data(n)['split']==2) for n in OLD]
    for rep,seed in enumerate(c['seeds']):
        cps={m:torch.load(out('source_clean',f'{m}_seed{seed}.pt'),weights_only=False,map_location='cpu') for m in ['M3','M4']};initial={}
        for mode,cp in cps.items():
            net=Functions(cp['base_cp'],cp['lm_cp']).to(DEVICE);net.load_state_dict(cp['state']);initial[mode]=[fun_prediction(net,np.array(x['theta']),np.array(x['coef']),np.array(x['load_theta']),od) for x,od in zip(cp['contexts'],oldtests)]
        for ci,name in enumerate(NEW):
            d=data(name,True);ev=data(name);ev=take(ev,ev['split']==2);order=support_order(d,c['support_seeds'][rep])
            for budget in c['budgets']:
                job=out('jobs_clean',f'{name}_seed{seed}_N{budget}.pt');result=job.with_suffix('.json')
                if job.exists() and result.exists():continue
                ix=np.arange(len(d['raw'])) if budget=='all' else order[:int(budget)];legacy=read(out('jobs',job.with_suffix('.json').name));assert hashlib.sha256(ix.tobytes()).hexdigest()==legacy['case']['support_sha256'];rows=[];ret=[];states={};tick=time.perf_counter();base=legacy['case']
                for mode,cp in cps.items():
                    for full in [False,True]:
                        model=mode+('_full' if full else '_fixed');net,th,a,lt,info=fit_functions(cp,d,ix,mode,full,seed);pt=time.perf_counter();pred=fun_prediction(net,th,a,lt,ev);sync();secs=time.perf_counter()-pt;states[model]={'state':{k:v.cpu() for k,v in net.state_dict().items()},'theta':th,'coef':a,'load_theta':lt,'info':info};scores(pred,ev,{**base,'model':model,**{k:v for k,v in info.items() if k not in ['proof','r2_proof']},'prediction_seconds':secs,'converged':info['proof']['converged'],'clean_source':True},rows)
                        for oldname,od,ctx,before in zip(OLD,oldtests,cp['contexts'],initial[mode]):
                            post=before if not full else fun_prediction(net,np.array(ctx['theta']),np.array(ctx['coef']),np.array(ctx['load_theta']),od);br=metric(before-od['y'])['rmse_nm'];ar=metric(post-od['y'])['rmse_nm'];ret.append({**base,'model':model,'old_condition':oldname,'before_rmse_nm':br,'after_rmse_nm':ar,'absolute_forgetting_nm':ar-br,'retention_percent':100*min(1.,(br+1e-5)/(ar+1e-5))})
                torch_save({'models':states,'support_indices':ix,'support_trajectories':d['trajectory'][ix],'case':base,'clean_source':True},job);dump(result,{'case':base,'metrics':rows,'retention':ret,'seconds':time.perf_counter()-tick,'complete':True,'clean_source':True});print('CLEAN_ADAPT_COMPLETE',name,seed,budget,time.perf_counter()-tick,flush=True);check_budget()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('stage',choices=['source','adapt']);a=p.parse_args();clean_source() if a.stage=='source' else clean_adapt()
