"""Read-only synthesis of eight registered PSFB-KAN runs. No model inference."""
from common import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

def main():
    index=read(CONFIG['index']);audit=[];sources=[];cache={};evidence=[];figures=[]
    def record(path,source,kind,expected=None):
        p=Path(path);digest=sha(p)
        if expected:assert digest==expected,('Source changed',p)
        if not any(r['path']==str(p) for r in audit):audit.append({'source':source,'kind':kind,'path':str(p),'bytes':p.stat().st_size,'sha256':digest,'recorded_hash_matched':bool(expected)})
        return digest
    record(CONFIG['index'],'registry','input_index')
    for i,key in enumerate(KEYS,1):
        sid=f'S{i}';d=index[key];m=read(d['manifest']);root=Path(d['root']);record(d['manifest'],sid,'run_manifest',d['manifest_sha256'])
        pdf=d.get('pdf') or d.get('final_pdf') or d.get('report_pdf') or m.get('report_pdf') or m.get('report')
        expected=d.get('pdf_sha256') or m.get('pdf_sha256') or m.get('report_sha256');record(pdf,sid,'original_publication',expected)
        inventory={str(r.get('relative_path',r.get('path'))).replace('\\','/'):r['sha256'] for r in m.get('files',m.get('artifacts',[]))}
        sources.append({'id':sid,'key':key,'label':LABELS[i-1],'run_id':d['run_id'],'root':str(root),'manifest':d['manifest'],'manifest_sha256':d['manifest_sha256'],'pdf':pdf,'pdf_sha256':expected,'metadata':d,'inventory':inventory})
    def source(sid,relative,json_file=False):
        s=sources[int(sid[1:])-1];path=Path(s['root'])/relative;key=str(path)
        if key not in cache:
            expected=s['inventory'].get(relative.replace('\\','/'));assert expected,('Not in original inventory',sid,relative)
            record(path,sid,'source_json' if json_file else 'source_csv',expected)
            if json_file:cache[key]=read(path)
            else:
                with path.open(encoding='utf-8-sig',newline='') as f:cache[key]=list(csv.DictReader(f))
        return cache[key]
    def value(sid,item,x,unit,scope):evidence.append({'source':sid,'item':item,'value':float(x),'unit':unit,'aggregation':scope});return float(x)
    def row(rows,**filters):
        result=[r for r in rows if all(r[k]==str(v) for k,v in filters.items())];assert len(result)==1,(filters,len(result));return result[0]
    s1=source('S1','evaluation/PSFB-KAN_MODEL_COMPARISON.csv');s1gate=source('S1','evaluation/PSFB-KAN_CONTRIBUTION_EVIDENCE.csv')
    s1same=[r for r in s1 if r['group']=='ALL' and r['phase']=='A' and r['fold']=='strength' and r['rep']=='history' and r['K']=='3' and r['budget']=='500']
    s1kan=value('S1','KAN K3 N500',mean([r for r in s1same if r['model']=='KAN'],'rmse_nm'),'Nm','three conditions and source seeds macro')
    s1pod=value('S1','FunctionPOD K3 N500',mean([r for r in s1same if r['model']=='FunctionPOD'],'rmse_nm'),'Nm','three conditions macro')
    s2=source('S2','evaluation/PSFB-KAN_FINAL_COMPARISON.csv');s2gate=source('S2','evaluation/PSFB-KAN_CONTRIBUTION_EVIDENCE.csv')
    s2kan=[r for r in s2 if r['group']=='ALL' and r['phase']=='A' and r['fold']=='strength' and r['support_mode']=='broad' and r['total_target_states']=='100' and r['K']=='5' and r['model']=='KAN' and r['width']=='8' and r['variant']=='P' and r['protocol']=='A_source_fixed']
    assert len(s2kan)==9
    s2rm=value('S2','KAN primary component-supervised A',mean(s2kan,'rmse_nm'),'Nm','three conditions x three source seeds macro')
    s2ref=[r for r in s2 if r['group']=='ALL' and r['phase']=='A' and r['fold']=='strength' and r['rep']=='history' and r['support_mode']=='broad' and r['total_target_states']=='100' and r['model']=='Generic_Parametric_Refined' and r['protocol']=='A_source_fixed']
    assert len(s2ref)==3,(len(s2ref),set(r['protocol'] for r in s2 if r['model']=='Generic_Parametric_Refined'))
    s2rr=value('S2','Refined parametric primary A',mean(s2ref,'rmse_nm'),'Nm','three conditions macro')
    s3=source('S3','evaluation/PRIMARY_COMPARISON.csv');s3jud=source('S3','evaluation/CONTRIBUTION_JUDGMENTS.csv')
    s4=source('S4','tables/PRIMARY_COMPARISON.csv');s4conv=source('S4','solver_convergence/SOLVER_CONVERGENCE_RESULTS.csv');s4summary=source('S4','provenance/EVALUATION_SUMMARY.json',True)
    dep=source('S5','tables/DEPENDENT_MACRO.csv');ind=source('S5','tables/INDEPENDENT_MACRO.csv')
    s6=source('S6','tables/FINAL_MODEL_COMPARISON_20261126.csv');s6ext=source('S6','tables/FUNCTION_EXTENSION_COST_20261126.csv');s6unseen=source('S6','tables/UNSEEN_DYNAMICS_RESULTS_20261126.csv')
    s7=source('S7','tables/PRIMARY_COMPONENT_MACRO.csv');s7gate=source('S7','tables/FINAL_HYPOTHESIS_VALIDATION.csv');selection=source('S7','tables/EXCITATION_SELECTION_RESULTS.csv');paired=source('S7','tables/SELECTION_PAIRED_GATES.csv');robust=source('S7','tables/ROBUSTNESS_RESULTS.csv')
    summary=source('S8','tables/SUMMARY.csv');cost=source('S8','tables/PARAMETER_ACCOUNTING.csv');phys=source('S8','tables/PHYSICAL_IDENTIFICATION.csv');ret=source('S8','tables/RETENTION.csv');cond=source('S8','tables/CONDITION_METRICS.csv');cp=source('S8','tables/IDENTIFIED_COMPONENT_ERRORS.csv');nl=source('S8','tables/NEURAL_INFERENCE_COST.csv');pl=source('S8','tables/RBD_INFERENCE_COST.csv')
    data_audit=source('S8','provenance/DATA_AUDIT.json',True);reopen=source('S8','analysis/CHECKPOINT_REOPEN_VALIDATION.json',True);lineage=source('S8','provenance/SOURCE_LINEAGE_AUDIT.json',True);account=source('S8','analysis/PARAMETER_ACCOUNTING_VALIDATION.json',True);properties=source('S8','analysis/TOOL_PROPERTY_CHANGE.json',True)
    def rm(m,n):return float(row(summary,model=m,N=n)['rmse_nm_mean'])
    for model in ['R2','M1_full','M2_full','M3_fixed','M4_fixed']:
        for n in [100,'all']:value('S8',f'{model} N{n}',rm(model,n),'Nm','7 conditions pooled per repetition; mean of 3 paired repetitions')
    assert abs(s1kan-.07358089868029152)<1e-12 and abs(s2rm-.028574267243755926)<1e-12
    for sid,table_rows,model,expected in [('S6',s6,'KAN_LM_spline',sources[5]['metadata']['LM_spline_new12_rmse_nm']),('S7',s7,'K3',sources[6]['metadata']['K3_total_rmse_nm'])]:
        actual=float(row(table_rows,model=model)['rmse_nm']);assert abs(actual-expected)<1e-12;value(sid,model,actual,'Nm','new12 uniform condition/source/support macro')
    a=row(s6,model='KAN_S1');b=row(s6,model='KAN_LM_spline');weight_reduction=1-float(b['source_parameters'])/float(a['source_parameters']);pipeline_reduction=1-float(b['pipeline_single_us'])/float(a['pipeline_single_us'])
    assert abs(weight_reduction-sources[5]['metadata']['LM_total_weights_reduction_fraction'])<1e-12
    assert abs(pipeline_reduction-sources[5]['metadata']['LM_actual_pipeline_reduction_fraction'])<1e-12
    k3paired=[r for r in paired if r['model']=='K3' and r['reference']=='same_pool_random'];assert len(k3paired)==5 and all(r['central_inertia_10pct_improvement']=='True' for r in k3paired)
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,'figure.dpi':120})
    def finish(fig,name,title,sids):
        fig.tight_layout();p=out('figures',name+'.png');assert not p.exists();fig.savefig(p,dpi=185,bbox_inches='tight');fig.savefig(p.with_suffix('.svg'),bbox_inches='tight');plt.close(fig);figures.append({'id':f'F{len(figures)+1:02d}','name':name,'title':title,'path':str(p),'sha256':sha(p),'sources':sids});return str(p)
    def reuse(relative,title):
        s=sources[7];p=Path(s['root'])/relative;record(p,'S8','reused_figure',s['inventory'][relative]);figures.append({'id':f'F{len(figures)+1:02d}','name':p.stem,'title':title,'path':str(p),'sha256':sha(p),'sources':['S8']});return str(p)
    fig,ax=plt.subplots(figsize=(12,4.4));ax.axis('off')
    boxes=[(.01,.28,.18,.45,'Observed state\nq, dq, ddq\nCausal history'),(.25,.57,.25,.30,'Known Bare RBD + damping\n+ Y(q,dq,ddq) theta'),(.25,.07,.25,.30,'Shared functions phi(H,L)\nfrozen or fine-tuned'),(.60,.28,.17,.45,'New condition\ncoefficients\nfrom support torque'),(.85,.28,.14,.45,'Predicted\ntorque')]
    for x,y,w,h,label in boxes:ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.012',facecolor='#eaf4f5',edgecolor='#15747b',linewidth=1.5));ax.text(x+w/2,y+h/2,label,ha='center',va='center',fontsize=11)
    for start,end in [((.19,.55),(.25,.72)),((.19,.43),(.25,.22)),((.50,.72),(.60,.58)),((.50,.22),(.60,.42)),((.77,.50),(.85,.50))]:ax.annotate('',xy=end,xytext=start,arrowprops={'arrowstyle':'->','color':'#203846','lw':1.8})
    architecture=finish(fig,'01_architecture','공통 강체 모델·공통 함수·신규 조건 계수의 역할',['S2','S6','S8'])
    fig,axes=plt.subplots(1,2,figsize=(11,4))
    for ax,rr,title in zip(axes,[dep,ind],['Load-dependent residual','Load-independent residual']):
        vals=[float(row(rr,model=m,update='ID0')['rmse_nm']) for m in ['M0','M2','B2','B3']];ax.bar(['Frozen base','Load NN','POD7','Parametric'],vals,color=['#75868f','#157e86','#a770aa','#d99b43']);ax.set_title(title);ax.set_ylabel('Uniform macro RMSE (Nm)');ax.tick_params(axis='x',rotation=15)
    loadfig=finish(fig,'02_load_aware','S5의 하중 의존·독립 조건군 비교: ID0/N100, 각 패널 안에서 비교',['S5'])
    fig,ax=plt.subplots(figsize=(11,4.3));models=['KAN_S0','KAN_S1','KAN_S2','KAN_S3','KAN_LM_linear','KAN_LM_spline','MLP_S1','POD_S1','B3'];vals=[float(row(s6,model=m)['rmse_nm']) for m in models];ax.bar(models,vals,color=['#7a8a94']*4+['#d9a341','#137e86','#8f6a9e','#708b52','#d17e4a']);ax.set_ylabel('New12 macro RMSE (Nm)');ax.tick_params(axis='x',rotation=30)
    reusefig=finish(fig,'03_reuse_comparison','S6의 함수 재사용/전체 FT/재학습/LM 및 강한 기준 모델',['S6'])
    fig,axes=plt.subplots(1,2,figsize=(11,4))
    for ax,key,label in [(axes[0],'source_parameters','Function weights'),(axes[1],'pipeline_single_us','Measured serial pipeline (us)')]:
        vals=[float(row(s6,model=m)[key]) for m in ['KAN_S1','KAN_LM_spline','KAN_LM_linear']];ax.bar(['Load NN','LM spline','LM linear'],vals,color=['#7a8a94','#137e86','#d9a341']);ax.set_ylabel(label)
    costfig=finish(fig,'04_lightweight_cost','S6 같은 실행의 표현 weights와 실제 CPU 직렬 pipeline 측정',['S6'])
    fig,ax=plt.subplots(figsize=(11,4));models=['P1','P3','K1','K2','K3','P5','P6'];x=np.arange(len(models))
    for k,(metric,label,color) in enumerate([('rmse_nm','Total','#157e86'),('physical_component_rmse_nm','Physical','#d99b43'),('nonlinear_component_rmse_nm','Nonlinear','#9066a2')]):ax.bar(x+(k-1)*.25,[float(row(s7,model=m)[metric]) for m in models],.25,label=label,color=color)
    ax.set_xticks(x,models);ax.set_ylabel('Component macro RMSE (Nm)');ax.set_yscale('log');ax.legend();componentfig=finish(fig,'05_component_reconstruction','S7 성분별 오차: RMS는 성분끼리 단순 합산되지 않는다',['S7'])
    selectrows=[r for r in selection if r['model']=='K3' and r['block']=='selection' and r['N']=='100'];modes=['S0_pool_random','S1_contiguous','S2_Y_Dopt','S3_projected_Dopt'];selectmeans=[{'design':mode,'rmse_nm':mean([r for r in selectrows if r['support_mode']==mode],'rmse_nm'),'Ic_error':mean([r for r in selectrows if r['support_mode']==mode],'central_inertia_error_kg_m2')} for mode in modes]
    fig,axes=plt.subplots(1,2,figsize=(12,4))
    for ax,key,label in [(axes[0],'rmse_nm','Torque RMSE (Nm)'),(axes[1],'Ic_error','Central inertia error (kg m2)')]:ax.bar(['Pool random','Contiguous','Y D-opt','Projected'],[r[key] for r in selectmeans],color=['#97829b','#d17e4a','#d9a341','#137e86']);ax.set_yscale('log');ax.set_ylabel(label);ax.tick_params(axis='x',rotation=20)
    excitationfig=finish(fig,'06_excitation','S7 K3 대표 4조건의 관측 선정: 연속 표본 실패도 함께 표시',['S7'])
    zero=[r for r in summary if r['N']=='0'];fig,ax=plt.subplots(figsize=(11,4));ax.bar([r['model'] for r in zero],[max(float(r['rmse_nm_mean']),1e-14) for r in zero],color=['#68838a' if r['model']!='R1' else '#d9a341' for r in zero]);ax.set_yscale('log');ax.set_ylabel('Pooled test RMSE (Nm)');ax.tick_params(axis='x',rotation=20);zerofig=finish(fig,'07_tcc1_zero_shot','S8 완전 무추가학습 Zero-shot; R1은 생성 물성을 아는 Oracle',['S8'])
    learningfig=reuse('figures/publication_v03/03_few_shot_curve.png','S8 Few-shot 곡선: 조건별 ALL=540,012 Train 관측, 3회 paired 평균±표준편차')
    torquefig=reuse('figures/publication_v03/01_recorded_torque_change.png','S8 수집된 시뮬레이터 inverse torque의 장착 전후 변화')
    hardwarefig=reuse('figures/publication_v03/09_physical_components.png','S8 동일 상태에서 계산한 TCC1 중력·관성·코리올리 변화')
    retentionfig=reuse('figures/publication_v03/08_old_new_heatmap.png','S8 N100 기존/신규 조건 오차; old 열은 7개 독립 적응 결과의 평균')
    fig,ax=plt.subplots(figsize=(10,4.7))
    for model in ['R2','M1_head','M1_full','M2_head','M2_full','M3_fixed','M3_full','M4_fixed','M4_full']:
        rr=[r for r in cost if r['model']==model and r['N']=='100'];ax.scatter(mean(rr,'updated_parameters'),rm(model,100),label=model,s=55)
    ax.set_xscale('log');ax.set_yscale('log');ax.set_xlabel('Whole-pipeline estimated / updated parameters');ax.set_ylabel('Test RMSE (Nm)');ax.legend(loc='center left',bbox_to_anchor=(1.01,.5),fontsize=8);parameterfig=finish(fig,'08_tcc1_parameter_accuracy','S8의 전체 파이프라인 업데이트 변수: M3 40개, M4 62개',['S8'])
    functionfig=reuse('figures/publication_v03/12_shared_modulation_reuse.png','S8 M4 공통 함수 단면의 고정/전체 FT 비교; 실제 마찰 법칙 복원은 아님')
    # Publication content is written from the verified tables above, never model fitting.
    sections=[]
    def sec(title,paragraphs,headers=None,rows=None,image=None,refs=None):sections.append({'title':title,'paragraphs':paragraphs,'table':{'headers':headers,'rows':[[str(v) for v in r] for r in rows]} if headers else None,'image':image,'sources':refs or []})
    sec('요약과 최종 판단',[
        'PSFB-KAN의 검증된 성과는 공통 함수와 조건별 계수를 분리해 제한된 관측으로 동역학을 적응시키는 구현, 일부 비선형 조건의 예측 개선, 그리고 함수 재사용을 이용한 경량화다. 모든 조건에서 KAN이 우수하거나 참 관성이 고유하게 복원된다는 결론은 현재 자료가 지지하지 않는다.',
        f"S6의 새12조건에서 LM spline은 기존 load NN {float(a['rmse_nm']):.7g}→{float(b['rmse_nm']):.7g} Nm, 표현 weights {weight_reduction*100:.2f}% 및 측정 pipeline {pipeline_reduction*100:.2f}% 감소를 보였다. 그러나 LM linear와 강한 parametric 기준의 더 낮은 오차도 존재했다.",
        f"최신 TCC1 미학습 하드웨어의 N100 적응에서는 R2={rm('R2',100):.7g}, M3 fixed={rm('M3_fixed',100):.7g}, M4 fixed={rm('M4_fixed',100):.7g} Nm였다. 순수 강체 구성 변화는 강체 식별만으로 거의 완전히 설명됐다. 이 음성 결과는 함수 모델의 필요 조건을 제한하는 근거다.",
        '권장 판정은 PSFB-KAN/LM을 검증된 범위의 후보 방법으로 제한 채택하고, 강체 식별을 반드시 포함한 비교를 유지하는 것이다. 신규성, 실로봇, 적응 폐루프, 순차 지속학습의 입증으로 확대하지 않는다.'
    ],['연구 명제','현재 판정'],[['공통 함수 고정·계수 적응 구현','검증됨'],['특정 비선형 조건의 재사용/경량화','제한적 지지'],['보편적 KAN 우위·전체 관성 유일 복원','미확립'],['TCC1에서 함수 추가의 필요성','확인되지 않음'],['실로봇·적응 폐루프·신규 CL','이번 계열에서 미수행']],refs=['S1','S2','S6','S7','S8'])
    sec('보고서 범위와 용어',[
        '본 보고서는 등록된 PSFB-KAN 연구 7개 실행과 최신 TCC1 adaptation 실행을 통합한 근거 중심 총괄이다. 기존 결과를 읽어 재구성했으며 새로운 학습·Test 추론·시뮬레이션을 수행하지 않았다. 실험을 추가해 불리한 결과를 개선하는 작업은 포함하지 않았다.',
        '여섯 연구 축 EXP01 질량/EXP02 CoM/EXP03 End-effector/EXP04 마찰/EXP05 속도·가속도/EXP06 복합 조건은 전체 연구의 분류다. 사용자가 명명한 TCC1 Experiment 4는 기존 EXP04 마찰과 번호가 같지만 다른 실행이며 원 run ID로 구분한다.',
        '과거 보고서의 C2는 물리·함수 식별을 뜻하기도 하고 최근 문서의 C2는 Physics & Function-aware Continual Learning을 뜻하기도 한다. 본문은 숫자만으로 기여를 부르지 않고 함수 표현/물리 식별/지속학습이라는 기능명을 함께 사용한다.',
        '마찬가지로 S5의 M2는 load-aware PSFB-KAN이고 S8의 M2는 RBD+KAN이다. 서로 다른 실행의 M2를 같은 모델로 읽으면 안 된다.'
    ],['표기','본 보고서에서의 의미'],[['S1-S8','실행별 근거 식별자'],['RMSE macro','조건·seed·support별 RMSE의 동일 가중 평균'],['RMSE pooled','오차 배열을 연결한 뒤 계산한 RMSE'],['Oracle','생성 물성 등 특권 정보를 사용하는 참조 모델'],['Fixed reuse','공통 함수 고정 후 신규 조건 파라미터만 추정']],refs=['S1','S5','S8'])
    sec('검증된 실행의 계보',[
        '각 단계는 서로 다른 연구 질문을 다뤘다. 수치가 낮아졌다는 이유만으로 날짜가 다른 실행을 한 학습 곡선으로 연결하지 않는다. source, target, query, nominal과 집계 정의가 달라 실행 내 비교가 우선이다.',
        'S1의 부정 결과에서 출발해 S2의 초기화·source 선택, S3-S4의 물리 식별과 solver 감사, S5-S6의 하중 함수와 재사용 경량화, S7의 식별 가능성, S8의 미학습 하드웨어 적용으로 이어졌다. 기존 파일과 초안은 유지했다.'
    ],['근거','실행','주요 연구 질문'],[[s['id'],s['run_id'],s['label']] for s in sources],refs=[s['id'] for s in sources])
    sec('문제 정의와 공통 모델',[
        '상태 x=(q,dq,ddq), 알려진 Bare 강체 모델과 수동 감쇠의 합을 τ0(x)로 둔다. 장착물의 추가 강체 기여는 Yatt(x)θ이고, 학습 함수 기여는 관절별 Σk a(j,k)φ(j,k)(H,L)이다. 예측은 τhat=τ0+Yattθ+Σaφ로 정리된다.',
        'θ는 joint6 장착 frame의 질량, 1차 모멘트 3개, origin 관성 6개를 포함하는 10개 동역학 파라미터다. 이 10변수의 식별을 로봇 6개 링크 전체 60변수의 고유 식별로 바꾸어 말하지 않는다.',
        '공통 함수는 작업 조건 사이에 재사용한다. 관절별 네트워크는 별도이므로 관절 사이에 같은 가중치를 공유한다는 뜻이 아니다. 신규 조건의 계수는 관측 토크를 이용해 추정하며, 무적응 일반화와 구분한다.',
        'H는 해당 구현에서 주로 현재와 과거 2초의 21개 속도 입력이다. L은 추정 장착물로 계산한 정적 내부 wrench의 크기에서 얻는 하중 proxy로, 실측 베어링 하중이나 접촉력 센서가 아니다.'
    ],image=architecture,refs=['S2','S6','S8'])
    sec('정보 접근, 적응 및 평가 원칙',[
        '학습 시 사용할 수 있는 관측과 사후 평가용 참값을 구분한다. Oracle은 TCC1 생성 물성을 알고, R2와 일반 적응 모델은 support의 상태·토크로 파라미터를 추정한다. 참 질량·CoM·관성을 일반 learner 입력에 넣지 않는다.',
        '함수가 고정되고 하중 feature가 미리 정해진 조건에서는 물리 regressor와 함수 설계행렬을 이용해 θ와 계수를 함께 적합할 수 있다. PSD/KKT 검증은 이 고정 문제 또는 명시된 subproblem에 관한 것이다. 모든 네트워크·하중 추정까지 포함한 전역 최적성을 뜻하지 않는다.',
        '저예산 support는 서로 다른 궤적/운동 범위를 포괄해야 한다. 시간 인접 행을 무작위 분할하면 정보가 거의 같은 상태가 Train과 Test에 들어갈 수 있어 trajectory/group 분리를 유지했다.',
        'S6의 신규 법칙 평가도 기본적으로 target N100 적응을 포함한다. source 함수의 추가 학습 없이 재사용했다는 뜻과 target 추가 학습이 전혀 없는 S8의 Zero-shot은 서로 다른 개념이다.'
    ],['모델/단계','사용하는 정보','해석'],[['Nominal RBD','기존 공칭 물성·알려진 감쇠','추가 target 관측 없음'],['R2 / 물리 식별','같은 support 상태·토크','10개 총 장착물 파라미터'],['Fixed PSFB/LM','source 함수+support 상태·토크','함수 고정·계수/물성 식별'],['Full FT','동일 초기 source+동일 support','함수 weights까지 업데이트'],['Oracle','생성 물성/모델','일반 적응법의 정보 조건과 다름']],refs=['S2','S4','S6','S8'])
    sec('데이터와 물리 검증 수준',[
        '학습 target의 토크가 inverse dynamics인지 actuator/controller 출력인지 먼저 구분한다. 알려진 수동 damping이 포함된 torque와 순수 RBD를 비교하면 큰 차이가 생길 수 있으므로 τ0 정의를 통일해야 한다. 낮은 residual만으로 비선형 물리를 발견했다고 판단하지 않는다.',
        '기존 마찰 계열은 같은 저장 상태에 강체 기여와 합성 비선형 힘을 구성한 offline 검증을 포함한다. TCC1은 MuJoCo 폐루프에서 수집한 상태를 사용하지만, 적응 모델의 평가는 그 기록 상태에서 수행한 offline 토크 예측이다.',
        'MuJoCo-Pinocchio 일치와 실제 RBD 삽입 검사는 구현의 단위·frame·부호 정합성을 뒷받침한다. 동일 생성 모델의 일치를 실물 물성 정확도, 센서 강건성, 제어 안정성의 증거로 바꾸지 않는다.',
        '이번 총괄에서는 8개 원 manifest·출판 PDF와 본문에 사용한 원 표의 해시를 재검증한다. 이전 전체 raw 데이터/체크포인트를 새로 전수 검사한 것은 아니다. 이전 감사의 검증 범위는 각 run manifest와 함께 보존한다.'
    ],refs=['S1','S4','S7','S8'])
    sec('기초 결과와 성능 개선의 근거',[
        f"S1의 동일 K3/N500/history 비교는 KAN {s1kan:.7g}, Function POD {s1pod:.7g} Nm였다. 저차 함수 표현이 가능하다는 사실이 KAN 구현의 우위를 보장하지 않는다는 초기 부정 결과다.",
        f"S2는 source Validation으로 선택한 KAN K5/P를 고정하고 새 T41-T44를 평가했다. 주 component-supervised A의 3조건 macro는 KAN {s2rm:.7g}, 가장 강한 source-selected 기준인 refined parametric {s2rr:.7g} Nm로, 해당 비교에서 {(1-s2rm/s2rr)*100:.2f}% 개선됐다.",
        '이 S2 정량 gate는 분리된 마찰 label을 사용한 진단 A에 관한 것이다. total residual만으로 학습한 Source B와 구분하며, A의 PASS만으로 미지 tool의 전체 물리·비선형 식별을 확증하지 않는다.',
        'POD 초기화와 동일 teacher 대조는 source 사전학습 정보의 차이를 줄이려는 절차다. source Val 향상 자체가 target 우위는 아니며, 고유 물리 mode 복원이나 신규성의 증거로도 충분하지 않다. S2의 물리 ID 효과 gate는 FAIL이고 Contribution 판정은 PARTIAL로 유지됐다.'
    ],['실행/비교','KAN RMSE','비교군 RMSE','판정'],[['S1 K3/N500/history',fmt(s1kan),fmt(s1pod),'Function POD가 낮음'],['S2 K5/P, A/N100',fmt(s2rm),fmt(s2rr),'해당 정량 gate PASS'],['S2 물리 ID 효과','원 표 참조','강한 기준·ID 대조','확증 gate FAIL']],refs=['S1','S2'])
    sec('물리 식별: 강체와 비선형 오차의 분리',[
        '마찰이 포함된 토크를 강체 파라미터만으로 적합하면 비선형 오차 일부가 질량·CoM·관성으로 흡수될 수 있다. PSD는 물리적으로 가능한 관성을 제한하지만 누락된 마찰 모델의 오차까지 제거하지는 않는다.',
        'S3는 Direct LS/PSD, Huber, Function POD, MLP, KAN, refined parametric을 비교했다. 강한 parametric이 Stribeck에서 유리하고 KAN이 LuGre 계열에서 유리한 양상이 있어, 한 조건의 승패를 전체 구조 우위로 확장할 수 없다.',
        'S3에서 solver cap 788개와 unconstrained PSD 실패 216개를 보존했다. 이 결과를 최적해라고 단정하지 않고 S4의 동일 문제 solver 감사로 이어갔다. 아래 수치는 당시 결과의 이력이며 S4와 같은 표로 합산하지 않는다.'
    ],['S3 모델','LuGre RMSE','Stribeck RMSE','설명'],[[m,fmt(row(s3,model=m,target='lugre')['rmse_nm']),fmt(row(s3,model=m,target='stribeck')['rmse_nm']),t] for m,t in [('Direct_PSD','강체만으로 마찰 설명 불충분'),('FunctionPOD','고정 함수 기준'),('MLP','공통 함수 MLP'),('KAN','공통 함수 KAN'),('PSD_Parametric_Refined','강한 형상 보정 기준')]],refs=['S3','S4'])
    sec('Solver 감사와 식별 가능성',[
        'S4는 기존 종료 상태를 감사하고 같은 관측 문제에서 S0/S1/S2를 비교했다. S2의 물리 feasibility·dual feasibility·stationarity·complementarity가 정해진 허용오차에 들었는지를 따로 확인했다. 낮은 목적함수와 최적성 certificate는 다른 검사다.',
        '수렴한 비교에서도 KAN은 Direct PSD/MLP보다 유리한 결과를 보였지만, POD/parametric을 포함한 물리 정확도 공동 기준을 모두 만족하지는 못했다. 관성 tensor 정확성은 특히 약한 민감도와 함수 공간의 혼동 영향을 받는다.',
        'finite-sample regressor가 full rank여도 작은 특이값 방향은 관측 오차에 민감할 수 있다. 정규화와 ridge가 유일한 optimizer를 만들었다는 것만으로 참 관성의 실용적·고유 복원을 보장하지 않는다.'
    ],['S4 / solver S2','Torque RMSE','Mass error(g)','CoM error(mm)','Ic error(kg m²)'],[[r['model'],fmt(r['rmse_nm']),fmt(1000*float(r['mass_error_kg'])),fmt(r['com_error_mm']),fmt(r['inertia_error_kg_m2'])] for r in s4 if r['solver']=='S2' and r['model'] in ['Direct_PSD','FunctionPOD','MLP','KAN','PSD_Parametric_Refined']],refs=['S4'])
    sec('하중 의존 함수 확장의 효과',[
        f"S5의 하중 의존 조건군에서 M0→M2의 macro RMSE는 {row(dep,model='M0',update='ID0')['rmse_nm']}→{row(dep,model='M2',update='ID0')['rmse_nm']} Nm였다. 이는 같은 target support에서 하중 입력과 추가 표현을 도입한 효과를 보여 준다.",
        f"반면 하중 독립 조건군에서는 {float(row(ind,model='M0',update='ID0')['rmse_nm']):.7g}→{float(row(ind,model='M2',update='ID0')['rmse_nm']):.7g} Nm로 개선이 없었다. 하중 항을 추가하면 언제나 성능이 오른다는 주장은 지지되지 않는다.",
        'L은 target support로 추정한 물성에서 계산한다. 실제 TCC1 참 물성을 넣는 Oracle과 정보 조건이 다르다. 강한 POD7/parametric 기준이 더 낮은 경우도 있어 KAN 고유의 우위를 입증한 결과로 해석하지 않는다.'
    ],image=loadfig,refs=['S5'])
    sec('공통 함수 재사용과 전체 재학습',[
        'S6는 같은 source 관측8조건·8192 Train/2048 Val·history21·POD teacher와 학습 기회를 맞춘 KAN/MLP/POD를 사용했다. KAN과 MLP의 base weights는10062/10074개다. 이전 대규모 source 정보 차이와 재사용 효과를 구분하려는 대조다.',
        'S0는 기존 base, S1은 base 고정+추가 head, S2는 전체 FT, S3는 같은 구조를 처음부터 학습한 대조다. 모든 방식이 같거나 동일 총비용인 것은 아니며 source 관측·추가 함수 학습과 target fitting을 분리해야 한다.',
        'KAN S1은 S3보다 낮았고 matched MLP/POD S1보다도 낮았다. 그러나 KAN S2가 S1보다 낮은 오차를 보였고, POD의 재사용은 scratch 대비 일관된 이득이 아니었다. 고정 재사용은 작은 target update와 예측 정확도의 절충이다.'
    ],image=reusefig,refs=['S6'])
    sec('경량 Load Modulation의 성과와 범위',[
        f"S6의 LM spline은 기존 추가 NN4644개 대신156개 modulation coefficient를 학습한다. 전체 함수 weights는14706→10218개로 {weight_reduction*100:.2f}% 감소했다. 이는 새 조건의 target 계수 수가 아니라 source 함수 표현의 크기다.",
        f"같은 실행에서 실제 RBD+정적 하중+함수의 CPU 직렬 pipeline은 {float(a['pipeline_single_us']):.5g}→{float(b['pipeline_single_us']):.5g} μs로 {pipeline_reduction*100:.2f}% 감소했다. 센서/통신/제어기 전체 latency로 확장하지 않는다.",
        'LM spline의 새12조건 오차0.0603714Nm는 원 load NN0.0645083Nm보다 낮았지만 LM linear0.0547477Nm와 강한 parametric0.0550992Nm는 더 낮았다. spline 비선형성의 필수성이나 모든 기준 대비 우위는 확립되지 않았다.',
        'S6의 target52는 당시 core 변수 정의다. S8은 별도로 추정해 실제 추론에 쓰는 하중 θ10을 추가한 전체 파이프라인62개를 보고한다. 서로 다른 count 정의를 그대로 효율 순위로 비교하지 않는다.'
    ],image=costfig,refs=['S6','S8'])
    sec('미학습 동역학과 유한 이력의 한계',[
        'S6는 기존42 source에 새 load-dependent state-law 전체를 넣지 않은 평가를 포함했다. frozen 함수만으로 해당 동역학을 충분히 표현하지 못했고, 추가 함수를 학습하면 일부 개선됐다. 이는 학습하지 않은 모든 법칙의 보편적 적응을 뜻하지 않는다.',
        '추가 함수 학습에는 기존 N100과 겹치지 않는 source5120 torque vectors 및2개 함수가 더 사용됐다. 추가 관측/표현을 포함한 개선이므로 zero-shot 우위나 같은 정보 예산의 개선으로 부르면 안 된다. MLP/POD의 악화도 보존됐다.',
        '같은 current state와 마지막2초 velocity/load history를 가져도 더 이전 운동에 따른 내부 상태가 다르면 출력이 달라지는 pair가 구성됐다. 보고된 torque RMS 차이는0.682694Nm, 그 pair의 결정론적 동일 입력 예측기 최소 RMSE는0.341347Nm다. 이것은 데이터셋 전체 하한이 아니다.',
        '가능한 개선 방향은 단순한 width 증가만이 아니다. 입력이 정보를 잃는 경우 더 긴 이력, 물리 내부 상태 추정기 또는 인과적 load history를 고려해야 한다. 그 경험적 개선 검증은 이 계열에서 완료되지 않았다.'
    ],refs=['S6'])
    sec('물리 해석: 낮은 총 오차와 성분 정확도',[
        'S7는 τ 오차를 강체/장착물/Bare/nonlinear 성분으로 분해했다. 성분 RMSE는 서로 더해서 total RMSE가 되지 않는다. 반대 부호의 성분 오차가 일부 상쇄될 수 있으므로 total 하나만으로 물리 복원을 판단하지 않는다.',
        'K3의 total/physical/nonlinear macro RMSE는0.0650382/0.00656838/0.0658023Nm였다. P3 joint parametric은 total0.0586563Nm로 더 낮았고, K2 LM linear도0.0595275Nm였다. 기존 사전 고정 primary K3는 결과를 본 뒤 교체하지 않았다.',
        'K3의 중심 관성 오차0.0392448kgm²는 낮은 torque 오차와 함께 존재한다. mass/CoM의 일부 정확도와 tensor 전체의 정확·유일 복원을 구분해야 한다. KAN edge나 함수 단면을 물리 법칙과 일대일 대응시키는 근거는 부족하다.'
    ],image=componentfig,refs=['S7'])
    sec('가진과 관측 선정이 만드는 차이',[
        'S7의 N100 연속 관측은 대표4조건 K3 macro RMSE2.79788Nm로 실패했다. 같은 표본 수라도 운동 범위와 regressor 방향을 충분히 포함하지 않으면 많은 정보가 추가되지 않는다.',
        '같은 후보 pool random 대비 projected D-opt의 중심 관성 오차는 평균54.96% 감소했고 paired5/5에서10% 개선 기준을 통과했다. 하지만 physical torque10% 개선은2/5에 그쳤고 Y-only D-opt의 중심 관성 오차가 더 낮았다.',
        '따라서 관측 선정은 중요한 개선 축이지만 projected 방식이 모든 지표에서 최적이라고 주장할 수 없다. 후보2048상태의 설계는 target 참 토크·참 θ·query를 사용하지 않았고, 선택된 support를 모든 비교 모델에 동일하게 적용했다.'
    ],image=excitationfig,refs=['S7'])
    sec('모델 불일치와 물리 해석의 경계',[
        'S7의 Bare+5% 불일치 조건 R3에서 K3 평균 질량 오차는416.923g였다. 잘못된 공통 팔 모델의 오차가 장착물이나 함수에 흡수될 수 있으므로, 신규 장착물 추정치가 정확하다고 보기 어렵다.',
        '대표 source11에서 독립 Bare500 관측을 추가한 보정은 total RMSE0.0818096Nm/질량오차6.98793g였다. Paired Bare100은 증분 오차를 줄였지만 total0.423207Nm로 잘못된 Bare 모델의 영향이 남았다. 이는 추가 관측을 쓴 별도 보정이다.',
        '가정된 관측 noise 실험은 실제 토크 센서의 시간상관 오차·온도·모터 마찰·백래시를 대신하지 않는다. PSD/KKT와 낮은 실험 오차를 물성 신뢰성의 단독 기준으로 사용하지 않는다.'
    ],['사례','관측한 결과','해석'],[['R3 Bare 불일치','K3 mass error416.923g','장착물 추정에 공통 모델 오차 혼입'],['추가 Bare500','대표 mass6.98793g','추가 정보 비용을 포함한 개선'],['Paired Bare100','증분0.0847827 / total0.423207Nm','bias 상쇄와 전체 모델 정확도 구분'],['PSD/KKT 통과','허용 집합·고정 문제 최적성','참 관성 정확성의 대체 증거 아님']],refs=['S7'])
    sec('TCC1: 실험 구성과 원본 무결성',[
        f"S8은 기존 Wide16 v3 7조건×16궤적의 보관본과 신규 TCC1 7조건×16궤적을 비교했다. 신규112 trial/{data_audit['new_rows']:,}행 및462 artifact 해시를 감사했다. 기존 데이터·기존 모델은 수정하지 않았다.",
        '기존100Hz CSV/metadata/bag가 현재 없어4Hz float32 NPZ112그룹/202608행을 기준으로 사용했다. 비교 Test는 공통4Hz, 신규 ALL 적응은100Hz Train전체540012행/조건이다. 같은 원본100Hz 데이터가 양쪽 모두 존재한다는 주장은 할 수 없다.',
        '신규 초기화의 sample0 균형 보정 및 history warm-up 영향을 피하려고 양쪽 모두 첫2초를 제외했다. old velocity history는4Hz 관측의 인과 보간, new history는100Hz 관측의 실제 lag다. 관측 해상도 차이도 한계다.',
        'TCC1 추가는 Master-only0.448kg, Tool Plate가 포함되는 조건0.593kg이며 기존 그리퍼 위치가42mm 이동한다. 단순 질량 증가만이 아니라 총 장착물의 CoM/관성도 바뀐다. 물성은 공칭 질량·CAD 추정이며 실측이 아니다.'
    ],['신규 조건','Old mass(kg)','New mass(kg)','추가 질량(kg)'],[[r['condition'].replace('tcc1_',''),fmt(r['old_mass_kg']),fmt(r['new_mass_kg']),fmt(r['added_mass_kg'])] for r in properties],refs=['S8'])
    sec('TCC1: 분할·가중치 계보와 교정',[
        '분할은 T1-T12 Train, T13-T14 Validation, T15-T16 Test를 유지했다. 10/50/100/500/1000/ALL의6예산과 source seed11/29/47·support seed401/409/419의3회 paired 반복이다. 같은 케이스에서 모든 모델이 정확히 같은 support를 받는다.',
        '원 최신 PSFB source가 Wide16 v3 T1-T11,T15로 학습되고 T12로 검증됐다는 충돌을 실제 train_indices 대조로 확인했다. TCC1 label은 미노출이지만 현재 Test T15의 운동 궤적이 source에 노출돼 strict trajectory holdout이라 부를 수 없다.',
        '원 가중치 재사용126케이스는 legacy 보조 결과로 보존하고, source 관측·정규화·POD teacher에서 T15/T16을 제외한 clean PSFB source로4변형126케이스를 추가했다. 주 평가는 R2/MLP/KAN 결과와 clean PSFB 결과를 결합한다.',
        'MLP/KAN은 호환22입력 이전 가중치를 찾지 못해 원 구조를 재사용하고 기존 Wide16 Train으로만 사전 학습했다. clean PSFB는 다른 synthetic source와 다른 학습 비용을 사용한다. architecture만의 인과 비교가 아니다.',
        f"주 평가126케이스×9변형=1134 model records, 별도 legacy PSFB504 records를 보존했다. 저장 모델 재개봉 지표 차이는 {reopen['metric_max_gap']}Nm였다. 이미 조회한 Test 이력을 새 blind 검증이라고 부르지 않는다."
    ],refs=['S8'])
    sec('TCC1: Zero-shot과 Oracle의 역할',[
        '여기서 Zero-shot은 신규 TCC1 토크로 추가 적응하지 않은 source 모델의 결과다. R0는 공통 Bare+알려진 damping, R0_configured는 기존 그리퍼만 알고 TCC1을 모르는 진단 기준이다. R1은 정확한 TCC1 생성 물성을 아는 Oracle이다.',
        f"R0_configured와 source PSFB의 오차가 약1.50Nm인 반면 Oracle은 {rm('R1',0):.5g}Nm다. 이 차이는 생성 모델의 물성 변화가 토크에 남는다는 뜻이다. Oracle의 수치0에 가까운 오차는 실제 하드웨어 정확도나 일반화 우위를 뜻하지 않는다.",
        'Zero-shot RMSE가 낮은 모델을 결과를 본 뒤 primary로 재선택하지 않았다. 같은 source 모델에서 신규 조건과 각 예산을 독립적으로 시작해 적응 효과를 평가했다.'
    ],image=zerofig,refs=['S8'])
    sec('TCC1: Few-shot 학습 곡선',[
        'MLP/KAN은 source 함수를 고정한 출력층 ridge 적응과 전체 FT를 비교했다. PSFB는 공통 함수를 고정하고 θ/계수를 식별하는 fixed와 함수 weights까지 갱신하는 full을 비교했다. R2는10개 총 장착물 파라미터만 식별했다.',
        'target full FT는300 update, ALL은 최소 전체 Train1pass를 보장하는528 update다. target Validation/Test early stopping이나 하이퍼파라미터 선정은 없다. 이 cap에서의 결과를 무제한 학습 후 architecture의 최적 성능으로 해석하지 않는다.',
        'R2/PSFB의 오차가 예산 증가에 따라 수치 정밀도 수준으로 내려갔다. 추가 함수가 필요한 비선형 residual이 거의 없는 데이터에서 큰 함수 모델이 더 좋은 결과를 낼 필연성은 없다. 여러 예산의 수치 차이를 실물 장치의 허용오차로 판단하지 않는다.'
    ],image=learningfig,refs=['S8'])
    mainmodels=['R2','M1_head','M1_full','M2_head','M2_full','M3_fixed','M3_full','M4_fixed','M4_full']
    sec('TCC1: 전체 비교의 수치 결과',[
        '각 값은 신규7조건의 Test를 pooled한 RMSE를3회 paired 반복에서 평균한 값이다. ±는 optimizer/support 반복의 표본 표준편차이며 실로봇 반복 측정 불확실성이 아니다. Test 상태는 반복당25214개다.',
        '아래 표는 N100/ALL을 함께 제시하며 모든6예산의 수치는 동봉 근거 CSV와 원 SUMMARY.csv에 있다. R2가6예산 모두에서 M4 fixed보다 낮았다. 고정/전체 FT의 PSFB 오차가 유사한 것도 추가 함수 학습의 필요성을 뒷받침하지 않는다.'
    ],['모델','N100 RMSE±std (Nm)','ALL RMSE±std (Nm)','N100 오차 감소(%)'],[[m,f"{rm(m,100):.6g} ± {float(row(summary,model=m,N=100)['rmse_nm_std']):.3g}",f"{rm(m,'all'):.6g} ± {float(row(summary,model=m,N='all')['rmse_nm_std']):.3g}",fmt(row(summary,model=m,N=100)['zero_shot_error_reduction_percent'])] for m in mainmodels],refs=['S8'])
    sec('TCC1: 기록된 토크 변화',[
        'AG145+0.5kg/T15에서 장착 전후 실제 수집된 inverse-dynamics torque를 표시했다. 실제 motor torque 센서 데이터가 아니다. 조건별 폐루프 추종 상태가 조금 달라 기록 토크 차이는 순수 물성 효과와 동일하지 않다.',
        '다음 장의 counterfactual 분석은 같은 q/dq/ddq에서 모델만 바꿔 하드웨어 효과를 분리한다. 두 정의를 섞어 “추가 tool의 실제 토크 영향”이라는 하나의 수치로 합산하지 않는다.'
    ],image=torquefig,refs=['S8'])
    sec('TCC1: 물리 성분과 식별 오차',[
        '같은 상태에서 Δgravity, Δinertial, Δcoriolis/centrifugal를 계산했다. damping은 전후 동일해 변화량에서 상쇄된다. 추정 θ가 만드는 각 성분과 Oracle 성분의 오차도 별도 표에 저장했다.',
        '작은 torque RMSE만으로 참 mass/CoM/관성을 정확히 복원했다고 볼 수 없으므로 다음 표는 물성 자체의 오차를 제시한다. noiseless 같은 생성 모델의 역문제에서 얻은 작은 오차이며 질량계/센서의 실측 정밀도가 아니다.'
    ],image=hardwarefig,refs=['S8'])
    idrows=[]
    for m in ['R2','M3_fixed','M4_fixed']:
        for n in ['10','100','all']:
            rr=[r for r in phys if r['model']==m and r['N']==n];idrows.append([m,n,fmt(mean(rr,'mass_error_g')),fmt(mean(rr,'com_error_mm')),fmt(mean(rr,'central_inertia_error_kg_m2'))])
    sec('TCC1: 질량·CoM·관성의 정량 복원',[
        '표는7조건×3반복의 평균 오차다. 10개 관측에서 관성 오차가 남아도 Test torque 오차가 작을 수 있다. 물리 성분과 함수 residual의 상쇄 여부는 원 IDENTIFIED_COMPONENT_ERRORS.csv와 ESTIMATED_PARAMETERS.json으로 확인할 수 있다.',
        'R2/PSFB의 최종630 물리 fit은 수렴·물리 feasibility 검사를 통과했다. 이 noiseless 결과의 정확도는 관측 torque와 nominal 모델이 맞는 조건에 의존한다. S7의 Bare 불일치 사례와 함께 읽어야 한다.'
    ],['모델','N','Mass error(g)','CoM error(mm)','Ic error(kg m²)'],idrows,refs=['S7','S8'])
    sec('TCC1: 효율과 파라미터 수',[
        '전체 파이프라인 기준 fixed M3는θ10+계수30=40개, fixed M4는core52개+별도 하중 추정θ10=62개다. 함수 weights10062/10218개는 고정하더라도 저장과 추론 비용에 남는다.',
        '처음 COSTS.csv와 봉인 checkpoint의 count는 core 수를 기록했다. PARAMETER_ACCOUNTING.csv에서 M4의 실제 추론에 사용하는 별도 load estimator10개를 추가했다. 진단용 저장 scalar와 active parameter, 기존 context 저장 비용도 분리했다.',
        '이 그림은 원 관측 기준의 count 수정이며 학습/예측 값은 바뀌지 않았다. source 정규화 buffer와 모든 모델이 공유하는 고정 Bare 상수는 count에서 제외했다. 실물 통신·센서 latency는 별도다.'
    ],image=parameterfig,refs=['S8'])
    timerows=[]
    for m in mainmodels:
        rr=[r for r in cost if r['model']==m and r['N']=='100'];rrall=[r for r in cost if r['model']==m and r['N']=='all'];nn=next((float(r['neural_single_state_us']) for r in nl if r['model']==m),0.);pp=row(pl,model=m);serial=nn+float(pp['rbd_single_state_us'])+float(pp['static_load_single_state_us']);timerows.append([m,str(int(mean(rr,'updated_parameters'))),str(int(mean(rr,'active_parameters'))),fmt(mean(rr,'fit_seconds')),fmt(mean(rrall,'fit_seconds')),fmt(serial)])
    sec('TCC1: 학습·추론 비용의 실제 범위',[
        'fit 시간은 support feature/solver 또는 최적화를 포함하는 원 계측값의 평균이다. CPU serial estimate는 두 Python 환경에서 측정한 RBD/정적 하중/NN 성분 시간을 더한 값이며 실제 통합 프로그램 end-to-end latency 측정이 아니다.',
        'S6의 같은 프로세스 실제 pipeline과 S8의 성분별 합산 시간을 날짜를 넘어 직접 속도 순위로 합치지 않는다. source 함수 사전학습 비용과 target 비용도 분리해야 한다. MLP/KAN과 PSFB는 source 데이터·총 사전학습 예산이 다르다.'
    ],['모델','Update','Active','N100 fit(s)','ALL fit(s)','CPU serial(μs)'],timerows,refs=['S6','S8'])
    sec('기존 조건 보존과 지속학습의 구분',[
        'S6 Strict A는 old 함수/정규화/계수/물성을 고정하고 추가 함수 계수를0으로 두면 출력 변화가0인 것을 확인했다. KAN·MLP·POD 모두 성립하는 구조적 보존이다. 이 사실만으로 KAN 고유 망각 억제나 신규 continual-learning 성과가 되지 않는다.',
        'S8의 R2/PSFB는 알려진 기존 condition context를 선택해 평가하고, 직접 NN은 바뀐 공통 weights를 기존 annotation에 적용한다. 따라서 retention에는 저장/context 선택 정책 차이가 포함된다. 같은 메모리의 조건별 네트워크 복사를 허용한 대조는 수행하지 않았다.',
        'old RMSE가0에 가까우면 유지율 분모가 불안정하다. S8은100×min(1,(before+1e-5)/(after+1e-5))를 사용하고 절대 before/after RMSE와 forgetting을 함께 저장했다. 단일 유지율만으로 완전한 지속학습 검증으로 보지 않는다.'
    ],image=retentionfig,refs=['S6','S8'])
    sec('공통 함수가 재사용됐다는 증거의 의미',[
        'S8 fixed 변형의 source 대비 shared weights 변화0을 저장 checkpoint에서 확인했다. 아래 함수 단면은 그 구현 검증이다. 모든 history lag를 같은 속도로 둔 수학적 단면이므로 실제 궤적이나 물리 마찰 법칙의 복원이 아니다.',
        '함수 고정이 성공했다는 명제와 그 함수가 신규 데이터의 예측에 필요했다는 명제는 다르다. TCC1에서는 R2만으로 수치0에 가까운 오차가 가능해, 함수 재사용 자체의 추가 정확도 이점을 입증하지 못했다.',
        '반면 S6의 비선형 문제에서는 같은 support와 사전학습 정보에서 재사용/추가 head/재학습을 비교해 일부 조건의 효과를 관찰했다. 이 두 결과는 모순이라기보다 데이터에 남은 미지 동역학 종류가 다른 결과다.'
    ],image=functionfig,refs=['S6','S8'])
    sec('통합 가설 판정과 논문에서 쓸 수 있는 주장',[
        '총괄 판정은 실행마다 유리한 모델을 골라 하나의 합성 성과로 만들지 않고, 동일 비교 조건에서 성립한 범위에만 한정했다. 긍정·부정 결과를 함께 설명하는 것이 이 연구의 검증 가능한 결론이다.'
    ],['명제','근거','판정과 허용 범위'],[['공통 함수+계수 분리 적응','S1-S8 구현·체크포인트','구현과 offline 실행 검증'],['KAN이 모든 기준보다 우수','S1/S6/S7/S8 반례','지지되지 않음'],['특정 비선형 조건의 재사용 효과','S6 matched S1/S3','제한적 지지, source 비용 포함'],['LM 경량화','S6 weights/실제 CPU','해당 실행에서 지지'],['관성 전체의 정확·고유 복원','S4/S7 민감도·대안 해','미확립'],['TCC1에 추가 함수가 필요','S8 R2 우세','확인되지 않음'],['고정 보존이 신규 지속학습 성과','S6/S8 구조·context 정책','이 근거만으로 성립하지 않음'],['실로봇·적응 폐루프 검증','이번8실행에 수행 근거 없음','미수행']],refs=['S1','S2','S4','S6','S7','S8'])
    sec('왜 결과가 달라졌는가',[
        '첫째, 참 변화가 강체 모델 클래스 안에 있으면 적은 물리 변수로 직접 설명할 수 있다. TCC1의 mass/CoM/inertia 변화와 알려진 damping이 이에 해당한다. residual 함수가 복잡할수록 유리하다는 전제가 성립하지 않는다.',
        '둘째, 알려진 강체 모델을 보정하고도 비선형·이력 의존 성분이 남는 문제에서는 공통 함수의 표현 범위와 source 관측이 중요하다. S5-S6의 일부 이점은 이 조건에 관한 것이며, 하중 독립·미학습 state-law에서는 이점이 줄거나 실패했다.',
        '셋째, 정보와 계산 예산이 다르다. component-supervised 진단, total torque source, synthetic source teacher, 원 가중치 재사용, clean 재학습을 구분해야 한다. 비교 정보가 다른 숫자를 architecture만의 인과 효과로 읽을 수 없다.',
        '넷째, 추정 토크 정확도와 물성 정확도는 다르다. 회귀행렬의 약한 방향, 함수와 강체 오차의 상쇄, 잘못된 Bare 모델, 제한된 관측 범위가 참 물성의 의미를 바꾼다. 제약과 solver 수렴은 이 문제를 전부 해결하지 않는다.'
    ],refs=['S2','S4','S5','S6','S7','S8'])
    sec('아직 남은 한계와 후속 검증의 우선순위',[
        '다음 과제는 확인된 Test를 반복해 구조를 고르는 것이 아니다. 별도의 source/내부 Validation에서 설정을 고정하고, 새로운 독립 운동·하드웨어·관측 조건에 대해 한 번 평가하는 설계가 필요하다. 이미 조회한 T15/T16과 T41 이후 query를 새 blind 자료로 취급하지 않는다.',
        '우선 신규 토크 센서 잡음·Bare 모델 불일치·마찰/잠금·탄성/백래시가 실제로 존재하는 조건에서 R2의 잔여 오차를 먼저 확인한다. 이후 함수 추가의 이득을 같은 support·같은 source 정보·같은 충분한 수렴 기준에서 비교한다.',
        '관성 정확도가 목표라면 운동 가진/관측 선정과 약한 방향의 민감도를 함께 설계해야 한다. 물리 feasibility와 target 토크 오차 외에 mass/CoM/중심 tensor 오차, 신뢰 구간 또는 반복 변동을 각각 보고한다.',
        '실로봇·온라인 폐루프·지속학습은 별도의 실행과 승인된 프로토콜이 필요한 연구 단계다. 현재 offline 결과만으로 제어 성능·안전성·Sim-to-Real 성과를 예고하지 않는다.'
    ],['우선순위','다음 검증','판정 기준의 핵심'],[['1','R2 잔여 오차가 있는 조건 정의','강체만으로 부족한 원인 검증'],['2','같은 정보·source·수렴 자원의 비교','추가 정보/용량 효과 분리'],['3','noise/Bare bias/새 동역학·새 query','Test 재사용 튜닝 방지'],['4','관성 가진과 물리 성분 정확도','torque와 tensor를 독립 지표로 평가'],['5','동등 저장 예산의 순차 적응','retention/context 정책 대조'],['6','실측 및 적응 폐루프','offline 주장과 분리']],refs=['S4','S6','S7','S8'])
    sec('논문 서술 초안과 최종 연구 위치',[
        '본 연구는 협동로봇의 작업 조건 변화에 대해 공통 강체 모델과 관절별 공통 비선형 함수의 결합을 이용한 동역학 적응을 검토했다. 기존 함수의 고정 재사용, 신규 조건의 물성·함수 계수 식별, 하중 기반 함수 확장과 경량 modulation을 구현하고 강한 물리·POD·MLP·KAN 기준과 비교했다.',
        '비선형 하중 조건의 일부 비교에서 함수 재사용과 경량화의 효용을 확인했으나, KAN의 보편적 우위나 관성 tensor의 고유 복원은 확인하지 못했다. 관측 가진, 공통 Bare 모델 오차 및 유한 이력에 따른 정보 한계가 예측·식별 결과에 중요한 영향을 보였다.',
        '별도의 TCC1 미학습 엔드이펙터 구성에서는 데이터·물리 정합성과 source 계보를 검증하고 동일 support의 Zero-shot/Few-shot 비교를 수행했다. 순수 강체 변화에서는 물리 파라미터 식별만으로 거의 완전한 토크 재구성이 가능해 추가 함수 모델의 필요성은 확인되지 않았다.',
        '따라서 연구의 위치는 특정 네트워크의 보편적 우월성 제안보다, 물리 모델과 재사용 함수가 필요한 조건·정보·비용·식별 한계를 명확히 한 제한적 검증 프레임워크에 가깝다. 이 문장은 기존 증거의 해석이며 학술적 최초성이나 논문 게재 가능성의 확정 판정은 아니다.'
    ],refs=['S1','S2','S4','S6','S7','S8'])
    sec('재현·산출물 및 검증 범위',[
        '본 총괄 생성은 실험 재실행과 분리된다. source snapshot의 config와 prepare_report.py가 원 CSV/JSON을 읽고 수치를 추출하며, render_report.py가 PDF를 만든다. source SHA 목록은 INPUT_AUDIT.json, 계산한 수치는 EVIDENCE_VALUES.csv와 SYNTHESIS_DATA.json에 저장한다.',
        '실행: 현재 저장소에서 .\\scripts\\run_psfb_total_report.ps1. 완료된 Prepare/Render/QA 단계는 건너뛰며, 새로 작성하려면 소스 폴더 복사본의 output/run_id를 고유 H: 경로로 바꾼다. 기존 출판본을 덮어쓰지 않는다.',
        '원 TCC1 실험 재현은 별도 run_experiment4_adaptation.ps1 및 그 REPRODUCE_KO.md를 따른다. 총괄 보고서 작성과 원 학습 재실행을 같은 비용/성과로 합산하지 않는다. 원본 데이터·가중치 수정·삭제 및 GitHub Push는 수행하지 않았다.',
        '검수는 모든 PDF 페이지 렌더와 구조 검사 후 시각 검토를 기록한다. 최종 RUN_MANIFEST는 입력의 작성 전후 해시, 보고서/그래프/소스의 출력 해시와 범위를 제공한다.'
    ],refs=[s['id'] for s in sources])
    for group in [sources[:4],sources[4:]]:
        sec('근거 자료 목록 '+('S1-S4' if group[0]['id']=='S1' else 'S5-S8'),sum(([f"[{s['id']}] {s['label']} / {s['run_id']}",f"원 manifest: {s['manifest']}",f"원 출판본: {s['pdf']}"] for s in group),[]),refs=[s['id'] for s in group])
    # Full numeric appendix without pooling fundamentally different benchmarks.
    table(out('tables','EVIDENCE_VALUES.csv'),evidence);table(out('tables','TCC1_ALL_BUDGETS.csv'),summary);table(out('tables','FUNCTION_REUSE_COMPARISON.csv'),s6);table(out('tables','PHYSICAL_COMPONENT_COMPARISON.csv'),s7);table(out('tables','TCC1_PHYSICAL_ID_AGGREGATE.csv'),[dict(zip(['model','N','mass_error_g','com_error_mm','Ic_error_kg_m2'],r)) for r in idrows]);table(out('tables','SOURCE_CATALOG.csv'),[{k:s[k] for k in ['id','label','run_id','manifest','manifest_sha256','pdf','pdf_sha256']} for s in sources])
    dump(out('analysis','SYNTHESIS_DATA.json'),{'S1_KAN':s1kan,'S1_POD':s1pod,'S2_KAN_component_supervised_A':s2rm,'S2_reference_A':s2rr,'S6_weight_reduction_fraction':weight_reduction,'S6_actual_pipeline_reduction_fraction':pipeline_reduction,'S7_selection':selectmeans,'TCC1_N100':{m:rm(m,100) for m in mainmodels},'TCC1_all':{m:rm(m,'all') for m in mainmodels},'cross_benchmark_pooling':False,'new_training':False,'new_test_inference':False})
    dump(out('provenance','INPUT_AUDIT.json'),{'pass':True,'sources':[{k:v for k,v in s.items() if k!='inventory'} for s in sources],'files':audit,'scope':'all eight original manifests/PDFs and used CSV/JSON/figures; not every old raw/checkpoint artifact','new_training':False,'new_test_inference':False})
    dump(out('figures','FIGURE_INDEX.json'),figures)
    content={'title':'PSFB-KAN 연구 총괄 보고서','subtitle':'공통 함수 재사용 · 동역학 식별 · 물리적 해석 · TCC1 미학습 하드웨어 적응','date':'2026-11-26','run_id':CONFIG['run_id'],'sections':sections,'figures':figures,'source_count':8,'new_training':False,'new_test_inference':False}
    dump(out('reports','REPORT_CONTENT.json'),content)
    md=['# '+content['title'],'',content['subtitle'],'','작성일: '+content['date'],'','기존8개 실행의 근거 통합. 신규 학습·Test 추론 없음.','']
    for n,s in enumerate(sections,1):
        md+=['## '+str(n)+'. '+s['title'],'',*sum(([p,''] for p in s['paragraphs']),[])];tb=s['table']
        if tb:md+=['| '+' | '.join(tb['headers'])+' |','| '+' | '.join(['---']*len(tb['headers']))+' |',*['| '+' | '.join(r)+' |' for r in tb['rows']],'']
        if s['image']:md+=['!['+s['title']+']('+s['image']+')','']
        md+=['근거: '+', '.join('['+r+']' for r in s['sources']),'']
    with out('reports','PSFB_KAN_Total_Report_KO_20261126.md').open('x',encoding='utf-8') as f:f.write('\n'.join(md))
    print('SYNTHESIS_PREPARED',len(sections),'sections',len(figures),'figures',len(audit),'verified source artifacts',flush=True)
if __name__=='__main__':main()
