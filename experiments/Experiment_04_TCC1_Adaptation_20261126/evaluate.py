"""Reopen every saved checkpoint and compute exact pooled and joint metrics."""
from common import *
from learn import *

def main():
    c=config();torch.set_num_threads(c['cpu_threads']);expected=7*len(c['seeds'])*len(c['budgets']);jobs=list(out('jobs').glob('*.json'));assert len(jobs)==expected,(len(jobs),expected)
    assert len(list(out('jobs_clean').glob('*.json')))==expected,'Clean PSFB control must complete before primary evaluation'
    clean_seal=read(out('provenance','CLEAN_SOURCE_SEAL.json'));assert all(sha(r['path'])==r['sha256'] for r in clean_seal['files'])
    errors={};costs=[];retention=[];physical_rows=[];reuse=[];case_rows=[];latency=[];latency_cases=[];coefrows=[];sourcecost=[];parameters=[]
    truths={r['condition']:np.array(r['theta_pin']) for r in read(out('provenance','PIN_ORACLE_TRUTH_ONLY.json'))}
    for rep,seed in enumerate(c['seeds']):
        cps={k:torch.load(out('source_clean' if k in ['M3','M4'] else 'source',f'{k}_seed{seed}.pt'),weights_only=False,map_location='cpu') for k in ['MLP','KAN','M3','M4']}
        for kind in ['MLP','KAN']:
            cp=cps[kind];sourcecost.append({'model':kind,'seed':seed,'parameters':cp['parameters'],'new_source_fit_seconds':cp['seconds'],'source_best_validation_rmse_nm':min(r['validation_rmse_nm'] for r in cp['history']),'reused_function_weights':False,'source_updates':c['source_updates']})
        for mode in ['M3','M4']:
            cp=cps[mode];sourcecost.append({'model':mode,'seed':seed,'parameters':cp['parameters'],'new_source_fit_seconds':cp['base_cp'].get('fit_seconds',0.)+(cp['lm_cp'].get('fit_seconds',0.) if cp['lm_cp'] else 0.),'inherited_function_fit_seconds':0.,'reused_function_weights':False,'reused_architecture_and_source_observations':True,'source_updates':cp['base_cp'].get('total_updates',0)+(cp['lm_cp'].get('updates',0) if cp['lm_cp'] else 0),'source_best_validation_rmse_nm':cp['base_cp']['validation_rmse_nm'] if mode=='M3' else min(r['source_validation_rmse'] for r in cp['lm_cp']['history']),'new_context_solver_seconds':sum(x['proof']['seconds'] for x in cp['contexts'])})
        for ci,name in enumerate(NEW):
            d=data(name);d=take(d,d['split']==2)
            zeros={'R0':d['nominal'],'R1':d['oracle'],'R0_configured':d['nominal']+d['Y']@truths[OLD[ci]]}
            for kind in ['MLP','KAN']:
                net=branch(kind).to(DEVICE);net.load_state_dict(cps[kind]['state']);zeros['M1' if kind=='MLP' else 'M2']=nn_prediction(net,cps[kind],d)
            for mode in ['M3','M4']:
                cp=cps[mode];net=Functions(cp['base_cp'],cp['lm_cp']).to(DEVICE);net.load_state_dict(cp['state']);ctx=cp['contexts'][ci]
                zeros[mode]=fun_prediction(net,np.array(ctx['theta']),np.array(ctx['coef']),np.array(ctx['load_theta']),d)
            ctx=cps['M3']['contexts'][ci];zeros['R2']=d['nominal']+d['Y']@np.array(ctx['load_theta'])
            for model,pred in zeros.items():errors.setdefault((model,'0',rep),[]).append(pred-d['y'])
            for budget in c['budgets']:
                job=out('jobs',f'{name}_seed{seed}_N{budget}.pt');result=read(job.with_suffix('.json'));cpj=torch.load(job,weights_only=False,map_location='cpu');assert result['complete']
                clean_job=out('jobs_clean',job.name);clean_result=read(clean_job.with_suffix('.json'));clean_cp=torch.load(clean_job,weights_only=False,map_location='cpu');assert clean_result['complete']
                np.testing.assert_array_equal(cpj['support_indices'],clean_cp['support_indices']);cpj['models'].update(clean_cp['models'])
                result['metrics']=[r for r in result['metrics'] if not r['model'].startswith(('M3','M4'))]+clean_result['metrics'];result['retention']=[r for r in result['retention'] if not r['model'].startswith(('M3','M4'))]+clean_result['retention']
                assert np.all(cpj['support_trajectories']<=12);assert len(cpj['support_indices'])==result['case']['observations']
                retention.extend(result['retention']);case_rows.extend(result['metrics'])
                for model,state in cpj['models'].items():
                    tick=time.perf_counter()
                    if model=='R2':pred=d['nominal']+d['Y']@state['theta']
                    elif model.startswith(('M1','M2')):
                        kind='MLP' if model.startswith('M1') else 'KAN';net=branch(kind).to(DEVICE);net.load_state_dict(state['state']);pred=nn_prediction(net,cps[kind],d)
                    else:
                        mode=model[:2];cp=cps[mode];net=Functions(cp['base_cp'],cp['lm_cp']).to(DEVICE);net.load_state_dict(state['state']);pred=fun_prediction(net,state['theta'],state['coef'],state['load_theta'],d)
                        original=cp['state'];change=float(np.sqrt(sum(float(((state['state'][k]-original[k])**2).sum()) for k in original if k.startswith('base.'))));reuse.append({'condition':name,'rep':rep,'N':budget,'model':model,'shared_base_weight_l2_change':change,'new_coefficient_norm':float(np.linalg.norm(state['coef'])),'old_coefficient_norm':float(np.linalg.norm(cp['contexts'][ci]['coef']))})
                        for joint in range(6):
                            for basis in range(state['coef'].shape[1]):coefrows.append({'condition':name,'rep':rep,'N':budget,'model':model,'joint':joint+1,'basis':basis+1,'before':float(cp['contexts'][ci]['coef'][joint,basis]),'after':float(state['coef'][joint,basis]),'change':float(state['coef'][joint,basis]-cp['contexts'][ci]['coef'][joint,basis])})
                    sync();elapsed=time.perf_counter()-tick;error=pred-d['y'];errors.setdefault((model,str(budget),rep),[]).append(error)
                    previous=next(r for r in result['metrics'] if r['model']==model and r['group']=='ALL');gap=abs(metric(error)['rmse_nm']-previous['rmse_nm']);assert gap<1e-7,(model,gap)
                    costs.append({**result['case'],'model':model,'fit_seconds':previous['fit_seconds'],'cached_prediction_seconds':previous.get('prediction_seconds',0.),'updated_parameters':previous['updated_parameters'],'active_parameters':previous['total_parameters'],'old_context_parameters':0 if model.startswith(('M1','M2')) else 7*(10 if model=='R2' else 40 if model.startswith('M3') else 52),'reopen_metric_gap':gap})
                    if model=='R2' or model.startswith(('M3','M4')):
                        th=np.array(state['theta']);tr=truths[name];pr=properties(th);truth=properties(tr)
                        physical_rows.append({**result['case'],'model':model,'estimated_mass_kg':pr['mass_kg'],'true_mass_kg':truth['mass_kg'],'mass_error_g':1000*abs(pr['mass_kg']-truth['mass_kg']),'com_error_mm':1000*float(np.linalg.norm(pr['com_m']-truth['com_m'])),'central_inertia_error_kg_m2':float(np.linalg.norm(pr['central_inertia']-truth['central_inertia'])),'physical':pr['physical'],'converged':previous.get('converged',True)})
                        parameters.append({**result['case'],'model':model,'theta':th,'coefficients':state.get('coef',np.empty((6,0))),'load_theta':state.get('load_theta'),'physical_properties':pr,'proof':state.get('proof',state.get('info',{}).get('proof'))})
                    if ci==2 and rep==0 and budget==100:
                        save(out('analysis','representative_'+model+'.npz'),predicted=pred,actual=d['y'],time=d['time'],trajectory=d['trajectory'])
                        latency_cases.append({'model':model,'theta':state.get('theta',np.zeros(10)),'load_theta':state.get('load_theta',np.zeros(10))})
                        if model.startswith(('M3','M4')):
                            vel=np.linspace(-.25,.25,201);H=np.broadcast_to(vel[:,None,None],(201,6,21)).copy();source_net=Functions(cp['base_cp'],cp['lm_cp']).to(DEVICE);source_net.load_state_dict(cp['state']);L=np.broadcast_to(cp['lm_cp']['L0']+.5*cp['lm_cp']['Lscale'],(201,6)).copy() if cp['lm_cp'] else None
                            save(out('analysis','probe_'+model+'.npz'),velocity=vel,source=source_net.values(H,L),adapted=net.values(H,L))
                        if model!='R2':
                            net.cpu();sample=take(d,np.arange(len(d['raw']))<1)
                            if model.startswith(('M1','M2')):
                                norm=cps[kind];xx=tensor(sample['features'],'cpu');mn=tensor(norm['mean'],'cpu');sc=tensor(norm['scale'],'cpu');ys=tensor(norm['y_scale'],'cpu');ym=tensor(norm['y_mean'],'cpu');call=lambda:net((xx-mn)/sc)*ys+ym
                            else:
                                hh=tensor(sample['history'],'cpu');ll=tensor(load_feature(sample,state['load_theta']),'cpu');aa=tensor(state['coef'],'cpu');call=lambda:(net(hh,ll)*aa).sum(-1)
                            with torch.inference_mode():
                                for _ in range(20):call()
                                tick=time.perf_counter()
                                for _ in range(300):call()
                            latency.append({'model':model,'neural_single_state_us':(time.perf_counter()-tick)/300*1e6,'cpu_threads':c['cpu_threads'],'history_provided':True});net.to(DEVICE)
                print('REOPEN_VALIDATED',name,seed,budget,flush=True)
    rows=[]
    for (model,budget,rep),es in errors.items():
        error=np.concatenate(es);base={'model':model,'N':budget,'rep':rep,'evaluation_rows':len(error)};rows.append({**base,'group':'ALL',**metric(error)})
        for j in range(6):rows.append({**base,'group':f'J{j+1}',**metric(error[:,j:j+1])})
    table(out('tables','POOLED_METRICS.csv'),rows);table(out('tables','CONDITION_METRICS.csv'),case_rows);table(out('tables','RETENTION.csv'),retention);table(out('tables','COSTS.csv'),costs);table(out('tables','PHYSICAL_IDENTIFICATION.csv'),physical_rows);table(out('tables','FUNCTION_REUSE.csv'),reuse)
    table(out('tables','COEFFICIENT_CHANGES.csv'),coefrows);table(out('tables','NEURAL_INFERENCE_COST.csv'),latency);dump(out('analysis','LATENCY_CASES.json'),latency_cases)
    table(out('tables','SOURCE_COSTS.csv'),sourcecost)
    dump(out('analysis','ESTIMATED_PARAMETERS.json'),parameters)
    save(out('analysis','ERRORS.npz'),**{f'{m}__{n}__{r}':np.concatenate(e) for (m,n,r),e in errors.items()})
    summary=[]
    for model,budget in sorted({(r['model'],r['N']) for r in rows}):
        group=[r for r in rows if r['model']==model and r['N']==budget and r['group']=='ALL'];rec={'model':model,'N':budget,'repetitions':len(group)}
        for key in ['rmse_nm','mae_nm','p95_nm','max_nm']:
            vals=[r[key] for r in group];rec[key+'_mean']=float(np.mean(vals));rec[key+'_std']=float(np.std(vals,ddof=1)) if len(vals)>1 else 0.
        if budget!='0':
            base_model=model.split('_')[0];red=[]
            for r in group:
                zero=next(v for v in rows if v['model']==base_model and v['N']=='0' and v['rep']==r['rep'] and v['group']=='ALL')['rmse_nm'];red.append(100*(1-r['rmse_nm']/max(zero,1e-12)))
            rec['zero_shot_error_reduction_percent']=float(np.mean(red))
        summary.append(rec)
    table(out('tables','SUMMARY.csv'),summary)
    legacy={}
    for path in [*out('jobs').glob('*.json'),*out('evaluation').glob('zero_*.json')]:
        obj=read(path);rr=obj if isinstance(obj,list) else obj['metrics']
        for r in rr:
            if r['group']=='ALL':legacy.setdefault((r['model'],str(r['N']),int(r['rep'])),[]).append(r['rmse_nm']**2)
    table(out('tables','LEGACY_REUSE_RMSE.csv'),[{'model':m,'N':n,'rep':r,'rmse_nm':float(np.sqrt(np.mean(es))),'legacy_T15_source_exposure':m.startswith(('M3','M4'))} for (m,n,r),es in legacy.items()])
    dump(out('analysis','CHECKPOINT_REOPEN_VALIDATION.json'),{'pass':True,'jobs':len(jobs),'clean_PSFB_jobs':expected,'expected':expected,'primary_PSFB_T15_T16_excluded_from_source':True,'legacy_reuse_preserved_as_secondary':True,'all_support_trajectories_train':True,'metric_max_gap':max(r['reopen_metric_gap'] for r in costs),'test_rows_per_rep':25214,'mean_std_unit':'three paired source/support repetitions; temporally adjacent rows are not independent repetitions','latency_scope':'timed prediction with cached RBD regressors and causal history; separate physical engine latency required'})
if __name__=='__main__':main()
