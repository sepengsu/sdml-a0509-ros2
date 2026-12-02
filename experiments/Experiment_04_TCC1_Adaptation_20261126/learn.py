"""Source-only initialization, fixed-support adaptation and sealed Test evaluation."""
from common import *
import argparse, copy, math
import torch
from torch import nn
from src.model.networks import KANLayer, ResidualMLP
from src.model.psfb_kan_model import restore
from src.model.function_reuse_model import Adapter
from src.model.psfb_solver_audit import reduce_problem,barrier_reference,certify,T
from src.model.psfb_kan_identification import coefficients,properties

DEVICE='cuda' if torch.cuda.is_available() else 'cpu'
def tensor(x,device=DEVICE):return torch.as_tensor(np.asarray(x),dtype=torch.float32,device=device)
def sync():
    if DEVICE=='cuda':torch.cuda.synchronize()
def branch(kind):return ResidualMLP(22,30) if kind=='MLP' else nn.Sequential(KANLayer(22,8,5),KANLayer(8,6,5))
def nparams(net):return sum(p.numel() for p in net.parameters())
def predict(net,x,batch=8192):
    net.eval();z=[]
    with torch.inference_mode():
        for lo in range(0,len(x),batch):z.append(net(tensor(x[lo:lo+batch])).cpu().numpy().astype('float64'))
    return np.concatenate(z)
def data(name,full=False):
    suffix='_train100' if full else ''
    return {**load(out('prepared',name+suffix+'.npz')),**load(out('physics',name+suffix+'.npz'))}
def load_feature(d,theta):
    w=d['wrench_base'].astype('float64')+np.einsum('njdk,k->njd',d['wrench_reg'],np.asarray(theta)[:4])
    return np.sqrt(np.sum(w[:,:,3:]**2,2)+.05**2*np.sum(w[:,:,:3]**2,2))
def physical(Y,psi,y):
    tick=time.perf_counter();p=reduce_problem(np.asarray(Y,dtype='float64'),np.asarray(psi,dtype='float64'),np.asarray(y,dtype='float64'))
    # QR preserves the least-squares objective, including its constant residual.
    Q,R=np.linalg.qr(p['A'],mode='reduced');v=Q.T@p['v'];remainder=float(np.sum((p['v']-Q@v)**2))
    compressed={**p,'A':np.vstack([R,np.zeros((1,10))]),'v':np.r_[v,np.sqrt(remainder)]}
    compressed['H']=compressed['A'].T@compressed['A']+p['hidden']*np.eye(10);compressed['b']=compressed['A'].T@compressed['v']
    u,cert,_=barrier_reference(compressed,config()['solver']);theta=T@u
    a=coefficients(psi,y-Y@theta) if psi.shape[-1] else np.empty((6,0));original=certify(p,u)
    prop=properties(theta);assert prop['physical'],prop
    error=Y@theta+np.einsum('njk,jk->nj',psi,a)-y
    objective=float(np.sum(error**2)+1e-6*len(y)*np.sum(a*a)+p['hidden']*(u@u))
    equivalence=abs(objective-2*(.5*float(np.sum((compressed['A']@u-compressed['v'])**2)+p['hidden']*(u@u))))/(1+objective)
    assert equivalence<1e-7,equivalence
    return theta,a,{**cert,'original_certificate':original,'physical':True,'qr_objective_relative_gap':equivalence,'seconds':time.perf_counter()-tick}

def torch_save(value,path):
    partial=path.with_suffix('.pt.partial');torch.save(value,partial)
    if path.exists():raise FileExistsError(path)
    partial.rename(path)

class Functions(nn.Module):
    def __init__(self,base_cp,lm_cp=None):
        super().__init__();self.base=restore(base_cp).model
        self.register_buffer('mean',tensor(base_cp['mean'],'cpu'));self.register_buffer('scale',tensor(base_cp['scale'],'cpu'))
        self.mod=None
        if lm_cp is not None:
            self.mod=Adapter('KAN','modulation',base_cp,False);self.mod.load_state_dict(lm_cp['state'])
            for k in ['L0','Lscale','delta_rms']:self.register_buffer(k,tensor(lm_cp[k],'cpu'))
    def forward(self,H,L=None):
        z=(H-self.mean)/self.scale;b=self.base(z)
        if self.mod is None:return b
        ell=(L-self.L0)/self.Lscale;x=torch.cat([z,ell[:,:,None]],-1);x0=x.clone();x0[:,:,-1]=0
        result=self.mod(x,x0,b,z);return torch.cat([result[:,:,:5],result[:,:,5:]/self.delta_rms],-1)
    def values(self,H,L=None,batch=8192):
        z=[]
        with torch.inference_mode():
            for lo in range(0,len(H),batch):z.append(self(tensor(H[lo:lo+batch]),None if L is None else tensor(L[lo:lo+batch])).cpu().numpy().astype('float64'))
        return np.concatenate(z)

def source():
    c=config();torch.set_num_threads(c['cpu_threads']);torch.backends.cuda.matmul.allow_tf32=False
    old=[data(n) for n in OLD];tr=np.concatenate([d['features'][d['split']==0] for d in old]);ty=np.concatenate([(d['y']-d['nominal'])[d['split']==0] for d in old]);vx=np.concatenate([d['features'][d['split']==1] for d in old]);vy=np.concatenate([(d['y']-d['nominal'])[d['split']==1] for d in old])
    mean=tr.mean(0);scale=np.maximum(tr.std(0),.01);ym=ty.mean(0);ys=np.maximum(ty.std(0),.02);x=tensor((tr-mean)/scale);y=tensor((ty-ym)/ys);v=(vx-mean)/scale
    for seed in c['seeds']:
        for kind in ['MLP','KAN']:
            path=out('source',f'{kind}_seed{seed}.pt')
            if path.exists():continue
            torch.manual_seed(seed);rng=np.random.default_rng(seed);net=branch(kind).to(DEVICE);opt=torch.optim.Adam(net.parameters(),lr=c['source_lr']);best=float('inf');beststate=None;history_rows=[];start=time.perf_counter()
            for step in range(1,c['source_updates']+1):
                ix=rng.integers(0,len(x),c['batch_size']);opt.zero_grad(set_to_none=True);loss=(net(x[ix])-y[ix]).square().mean();loss.backward();torch.nn.utils.clip_grad_norm_(net.parameters(),10);opt.step()
                if step%250==0:
                    score=float(np.mean((predict(net,v)*ys+ym-vy)**2));history_rows.append({'step':step,'validation_rmse_nm':np.sqrt(score)})
                    if score<best:best=score;beststate=copy.deepcopy(net.state_dict())
                    print('SOURCE',kind,seed,step,np.sqrt(score),flush=True);check_budget()
            sync();torch_save({'kind':kind,'state':{k:v.cpu() for k,v in beststate.items()},'mean':mean,'scale':scale,'y_mean':ym,'y_scale':ys,'parameters':nparams(net),'source_only':True,'history':history_rows,'seconds':time.perf_counter()-start},path)
    rows=read(Path(c['pretrained'])/'source_training/MODELS.json');provenance=[]
    for seed in c['seeds']:
        rb=next(r for r in rows if r['name']=='KAN_S0' and r['seed']==seed);rl=next(r for r in rows if r['name']=='KAN_LM_spline' and r['seed']==seed)
        for p,h in [(rb['base_path'],rb['base_sha256']),(rl['path'],rl['sha256'])]:assert sha(p)==h;provenance.append({'path':p,'sha256':h,'seed':seed})
        bc=torch.load(rb['base_path'],weights_only=False,map_location='cpu');lc=torch.load(rl['path'],weights_only=False,map_location='cpu')
        for mode in ['M3','M4']:
            path=out('source',f'{mode}_seed{seed}.pt')
            if path.exists():continue
            net=Functions(bc,lc if mode=='M4' else None).to(DEVICE);contexts=[]
            for name,d in zip(OLD,old):
                train=d['split']==0;empty=np.empty((int(train.sum()),6,0));r2,_,proof=physical(d['Y'][train],empty,(d['y']-d['nominal'])[train]);L=load_feature(d,r2);phi=net.values(d['history'],L);theta,a,proof=physical(d['Y'][train],phi[train],(d['y']-d['nominal'])[train]);contexts.append({'condition':name,'theta':theta,'coef':a,'load_theta':r2,'proof':proof})
                print('SOURCE_CONTEXT',mode,seed,name,flush=True)
            torch_save({'mode':mode,'state':net.cpu().state_dict(),'base_cp':bc,'lm_cp':lc if mode=='M4' else None,'contexts':contexts,'reused_paths':[rb['base_path'],rl['path']] if mode=='M4' else [rb['base_path']],'parameters':nparams(net)},path)
    if not out('provenance','MODEL_SELECTION_SEAL.json').exists():
        paths=[HERE/'config.json',HERE/'PROTOCOL_KO.md',HERE/'learn.py',*sorted(out('source').glob('*.pt'))]
        dump(out('provenance','MODEL_SELECTION_SEAL.json'),{'sealed_before_model_Test_evaluation':True,'files':[{'path':str(p),'sha256':sha(p)} for p in paths],'pretrained_weights':provenance,'target_labels_in_pretraining':False,'target_validation_used':False,'test_used_for_hyperparameters':False})

def support_order(d,seed):
    rng=np.random.default_rng(seed);groups=[]
    for tid in range(1,13):
        ix=np.flatnonzero((d['trajectory']==tid)&(np.rint(d['time']*100).astype(int)%100==0));groups.append(rng.permutation(ix))
    return np.array([g[k] for k in range(max(map(len,groups))) for g in groups if k<len(g)])
def fit_nn(cp,d,indices,kind,mode,seed):
    c=config();net=branch(kind).to(DEVICE);net.load_state_dict(cp['state']);x=(d['features'][indices]-cp['mean'])/cp['scale'];y=((d['y']-d['nominal'])[indices]-cp['y_mean'])/cp['y_scale'];start=time.perf_counter()
    if mode=='head':
        xt=tensor(x)
        with torch.no_grad():
            if kind=='MLP':B=net.network[:-1](xt).cpu().numpy().astype('float64');layer=net.network[-1];prior=np.c_[layer.weight.detach().cpu().numpy(),layer.bias.detach().cpu().numpy()]
            else:
                B=net[1].basis(net[0](xt)).flatten(1).cpu().numpy().astype('float64');layer=net[1];prior=np.c_[layer.coefficients.detach().cpu().numpy().reshape(6,-1),layer.bias.detach().cpu().numpy()]
        B=np.c_[B,np.ones(len(B))];lam=c['head_ridge']*len(B);delta=np.linalg.solve(B.T@B+lam*np.eye(B.shape[1]),B.T@(y-B@prior.T));w=prior+delta.T
        with torch.no_grad():
            if kind=='MLP':layer.weight.copy_(tensor(w[:,:-1]));layer.bias.copy_(tensor(w[:,-1]))
            else:layer.coefficients.copy_(tensor(w[:,:-1].reshape(6,8,8)));layer.bias.copy_(tensor(w[:,-1]))
        updates=1;updated=w.size
    else:
        torch.manual_seed(seed);rng=np.random.default_rng(seed);xt=tensor(x);yt=tensor(y);opt=torch.optim.Adam(net.parameters(),lr=c['adapt_lr']);updates=max(c['adapt_updates'],math.ceil(len(x)/c['batch_size']));order=rng.permutation(len(x));cursor=0
        for step in range(updates):
            if cursor>=len(order):order=rng.permutation(len(x));cursor=0
            ii=order[cursor:cursor+c['batch_size']];cursor+=len(ii);opt.zero_grad(set_to_none=True);loss=(net(xt[ii])-yt[ii]).square().mean();loss.backward();torch.nn.utils.clip_grad_norm_(net.parameters(),10);opt.step()
        updated=nparams(net)
    sync();return net,{'fit_seconds':time.perf_counter()-start,'updated_parameters':updated,'total_parameters':nparams(net),'updates':updates}

def fit_functions(cp,d,indices,mode,full,seed):
    c=config();net=Functions(cp['base_cp'],cp['lm_cp']).to(DEVICE);net.load_state_dict(cp['state']);q=d['Y'][indices];y=(d['y']-d['nominal'])[indices];H=d['history'][indices];start=time.perf_counter()
    r2,_,p0=physical(q,np.empty((len(indices),6,0)),y);L=load_feature({k:d[k][indices] for k in ['wrench_base','wrench_reg']},r2);phi=net.values(H,L);theta,a,proof=physical(q,phi,y);steps=0
    if full:
        torch.manual_seed(seed);rng=np.random.default_rng(seed);opt=torch.optim.Adam(net.parameters(),lr=c['adapt_lr']);ht=tensor(H);lt=tensor(L);qt=tensor(q);yt=tensor(y);steps=max(c['adapt_updates'],math.ceil(len(H)/c['batch_size']));order=rng.permutation(len(H));cursor=0
        for step in range(steps):
            if cursor>=len(order):order=rng.permutation(len(H));cursor=0
            ii=order[cursor:cursor+c['batch_size']];cursor+=len(ii);opt.zero_grad(set_to_none=True);pred=torch.einsum('nji,i->nj',qt[ii],tensor(theta))+(net(ht[ii],lt[ii])*tensor(a)).sum(-1);loss=(pred-yt[ii]).square().mean();loss.backward();torch.nn.utils.clip_grad_norm_(net.parameters(),10);opt.step()
            if (step+1)%100==0:theta,a,proof=physical(q,net.values(H,L),y)
        theta,a,proof=physical(q,net.values(H,L),y)
    sync();return net,theta,a,r2,{'fit_seconds':time.perf_counter()-start,'updated_parameters':10+a.size+(nparams(net) if full else 0),'total_parameters':nparams(net)+10+a.size,'updates':steps,'proof':proof,'r2_proof':p0}

def metric(error):
    error=np.asarray(error,dtype='float64');ab=np.abs(error)
    return {'rmse_nm':float(np.sqrt(np.mean(error**2))),'mae_nm':float(ab.mean()),'p95_nm':float(np.quantile(ab,.95)),'max_nm':float(ab.max())}
def scores(pred,d,base,rows):
    e=pred-d['y'];masks=[('ALL',np.ones(len(e),dtype=bool))]+[(f'T{t}',d['trajectory']==t) for t in [15,16]]
    for group,mask in masks:
        if mask.any():rows.append({**base,'group':group,**metric(e[mask])})
    for j in range(6):rows.append({**base,'group':f'J{j+1}',**metric(e[:,j:j+1])})
def take(d,mask):return {k:v[mask] for k,v in d.items()}
def nn_prediction(net,cp,d):return d['nominal']+predict(net,(d['features']-cp['mean'])/cp['scale'])*cp['y_scale']+cp['y_mean']
def fun_prediction(net,theta,a,load_theta,d):return d['nominal']+d['Y']@theta+np.einsum('njk,jk->nj',net.values(d['history'],load_feature(d,load_theta)),a)

def adapt(condition_index=None,repetition=None,budget_only=None,smoke=False):
    c=config();torch.set_num_threads(c['cpu_threads']);seal=read(out('provenance','MODEL_SELECTION_SEAL.json'));assert all(sha(r['path'])==r['sha256'] for r in seal['files'])
    metric_rows=[];retention=[]
    for rep,seed in enumerate(c['seeds']):
        if repetition is not None and rep!=repetition:continue
        torch.manual_seed(seed);base_nn={k:torch.load(out('source',f'{k}_seed{seed}.pt'),weights_only=False,map_location='cpu') for k in ['MLP','KAN']};base_fun={k:torch.load(out('source',f'{k}_seed{seed}.pt'),weights_only=False,map_location='cpu') for k in ['M3','M4']}
        oldtests=[take(data(n),data(n)['split']==2) for n in OLD]
        old_initial={};fn_initial={}
        for kind,cp in base_nn.items():
            net=branch(kind).to(DEVICE);net.load_state_dict(cp['state']);old_initial[kind]=[nn_prediction(net,cp,d) for d in oldtests]
        for mode,cp in base_fun.items():
            net=Functions(cp['base_cp'],cp['lm_cp']).to(DEVICE);net.load_state_dict(cp['state']);fn_initial[mode]=[fun_prediction(net,np.array(ctx['theta']),np.array(ctx['coef']),np.array(ctx['load_theta']),d) for ctx,d in zip(cp['contexts'],oldtests)]
        for ci,name in enumerate(NEW):
            if condition_index is not None and ci!=condition_index:continue
            ev=data(name);test=take(ev,ev['split']==2);d=data(name,True);order=support_order(d,c['support_seeds'][rep]);assert np.all(d['trajectory']<=12)
            models0={};initial_rows=[]
            models0['R0']=test['nominal'];models0['R1']=test['oracle']
            for kind,cp in base_nn.items():
                net=branch(kind).to(DEVICE);net.load_state_dict(cp['state']);models0['M1' if kind=='MLP' else 'M2']=nn_prediction(net,cp,test)
            for mode,cp in base_fun.items():
                net=Functions(cp['base_cp'],cp['lm_cp']).to(DEVICE);net.load_state_dict(cp['state']);ctx=cp['contexts'][ci];models0[mode]=fun_prediction(net,np.array(ctx['theta']),np.array(ctx['coef']),np.array(ctx['load_theta']),test)
            ctx=base_fun['M3']['contexts'][ci];models0['R2']=test['nominal']+test['Y']@np.array(ctx['load_theta'])
            for model,pred in models0.items():scores(pred,test,{'condition':name,'rep':rep,'seed':seed,'N':0,'model':model,'fit_seconds':0.,'updated_parameters':0},initial_rows)
            path=out('evaluation',f'zero_{name}_seed{seed}.json')
            if not path.exists():dump(path,initial_rows)
            for budget in c['budgets']:
                if budget_only is not None and str(budget)!=str(budget_only):continue
                job=out('jobs',f'{name}_seed{seed}_N{budget}.pt');result=job.with_suffix('.json')
                if job.exists() and result.exists():print('SKIP',job.name,flush=True);continue
                ix=np.arange(len(d['raw'])) if budget=='all' else order[:int(budget)];assert len(ix)==(len(d['raw']) if budget=='all' else budget)
                start=time.perf_counter();states={};rows=[];olds=[];base={'condition':name,'rep':rep,'seed':seed,'N':budget,'observations':len(ix),'support_sha256':hashlib.sha256(ix.tobytes()).hexdigest()}
                theta,_,proof=physical(d['Y'][ix],np.empty((len(ix),6,0)),(d['y']-d['nominal'])[ix]);pred=test['nominal']+test['Y']@theta;scores(pred,test,{**base,'model':'R2','fit_seconds':proof['seconds'],'updated_parameters':10,'total_parameters':10,'converged':proof['converged']},rows);states['R2']={'theta':theta,'proof':proof}
                for oldname,od,ctx in zip(OLD,oldtests,base_fun['M3']['contexts']):
                    before=metric(od['nominal']+od['Y']@np.array(ctx['load_theta'])-od['y'])['rmse_nm']
                    olds.append({**base,'model':'R2','old_condition':oldname,'before_rmse_nm':before,'after_rmse_nm':before,'absolute_forgetting_nm':0.,'retention_percent':100.})
                for kind,cp in base_nn.items():
                    for mode in ['head','full']:
                        model=('M1' if kind=='MLP' else 'M2')+'_'+mode;net,info=fit_nn(cp,d,ix,kind,mode,seed);sync();tick=time.perf_counter();pred=nn_prediction(net,cp,test);sync();info['prediction_seconds']=time.perf_counter()-tick;scores(pred,test,{**base,'model':model,**info},rows);states[model]={'state':{k:v.cpu() for k,v in net.state_dict().items()},'info':info}
                        for oldname,od,initial in zip(OLD,oldtests,old_initial[kind]):
                            post=nn_prediction(net,cp,od);before=metric(initial-od['y'])['rmse_nm'];after=metric(post-od['y'])['rmse_nm'];olds.append({**base,'model':model,'old_condition':oldname,'before_rmse_nm':before,'after_rmse_nm':after,'absolute_forgetting_nm':after-before,'retention_percent':100*min(1.,(before+1e-5)/(after+1e-5))})
                for mode,cp in base_fun.items():
                    for full in [False,True]:
                        model=mode+('_full' if full else '_fixed');net,theta,a,lt,info=fit_functions(cp,d,ix,mode,full,seed);tick=time.perf_counter();pred=fun_prediction(net,theta,a,lt,test);sync();psecs=time.perf_counter()-tick;states[model]={'state':{k:v.cpu() for k,v in net.state_dict().items()},'theta':theta,'coef':a,'load_theta':lt,'info':info}
                        scores(pred,test,{**base,'model':model,**{k:v for k,v in info.items() if k not in ['proof','r2_proof']},'prediction_seconds':psecs,'converged':info['proof']['converged']},rows)
                        for oldname,od,ctx,initial in zip(OLD,oldtests,cp['contexts'],fn_initial[mode]):
                            post=initial if not full else fun_prediction(net,np.array(ctx['theta']),np.array(ctx['coef']),np.array(ctx['load_theta']),od);before=metric(initial-od['y'])['rmse_nm'];after=metric(post-od['y'])['rmse_nm'];olds.append({**base,'model':model,'old_condition':oldname,'before_rmse_nm':before,'after_rmse_nm':after,'absolute_forgetting_nm':after-before,'retention_percent':100*min(1.,(before+1e-5)/(after+1e-5))})
                        if budget==100 and rep==0:save(out('predictions',f'{name}_{model}_N100.npz'),predicted=pred,actual=test['y'],time=test['time'],trajectory=test['trajectory'])
                torch_save({'initial_source_seed':seed,'support_indices':ix,'support_trajectories':d['trajectory'][ix],'source_checkpoint_sha256':{k:sha(out('source',f'{k}_seed{seed}.pt')) for k in ['MLP','KAN','M3','M4']},'models':states,'case':base},job)
                dump(result,{'case':base,'metrics':rows,'retention':olds,'seconds':time.perf_counter()-start,'complete':True});print('ADAPT_COMPLETE',name,seed,budget,'seconds',time.perf_counter()-start,flush=True);check_budget()
                if smoke:return
            del d
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('stage',choices=['source','adapt']);p.add_argument('--condition',type=int);p.add_argument('--rep',type=int);p.add_argument('--budget');p.add_argument('--smoke',action='store_true');args=p.parse_args()
    if args.stage=='source':source()
    else:adapt(args.condition,args.rep,args.budget,args.smoke)
