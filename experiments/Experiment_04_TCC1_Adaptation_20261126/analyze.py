"""CSV/JSON analysis, standalone figures and evidence-driven Korean report text."""
from common import *
import subprocess, collections
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

PRIMARY=['R2','M1_full','M2_full','M3_fixed','M4_fixed']
COLORS=['#444444','#d47a27','#4467aa','#209785','#a35491','#a2a23a','#737d86','#b85d64','#487747']
PUBLICATION='publication_v03'
def csvrows(name):
    with out('tables',name).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def f(r,k):return float(r[k])
def main():
    c=config();summary=csvrows('SUMMARY.csv');conditions=csvrows('CONDITION_METRICS.csv');cost=csvrows('PARAMETER_ACCOUNTING.csv');ret=csvrows('RETENTION.csv');physical=csvrows('PHYSICAL_IDENTIFICATION.csv');reuse=csvrows('FUNCTION_REUSE.csv');components=csvrows('PHYSICAL_COMPONENT_CHANGE.csv');coeff=csvrows('COEFFICIENT_CHANGES.csv')
    audit=read(out('provenance','DATA_AUDIT.json'));rv=read(out('analysis','CHECKPOINT_REOPEN_VALIDATION.json'));phys=read(out('provenance','PHYSICS_PASS.json'));props=read(out('analysis','TOOL_PROPERTY_CHANGE.json'))
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,'figure.dpi':120})
    figures=[]
    def finish(fig,name,title):
        fig.tight_layout();p=out('figures',PUBLICATION,name+'.png');assert not p.exists();fig.savefig(p,dpi=180,bbox_inches='tight');fig.savefig(p.with_suffix('.svg'),bbox_inches='tight');plt.close(fig);figures.append({'name':name,'title':title,'path':str(p),'sha256':sha(p)})
    def row(model,N):return next(r for r in summary if r['model']==model and r['N']==str(N))
    def rm(model,N):return f(row(model,N),'rmse_nm_mean')
    # Recorded simulator torque, not a real-robot sensor measurement.
    d=load(out('analysis','components_tcc1_ag145_p05.npz'));mask=d['trajectory']==15
    fig,axes=plt.subplots(3,2,figsize=(12,8),sharex=True)
    for j,ax in enumerate(axes.flat):ax.plot(d['time'][mask],d['before'][mask,j],label='Before TCC1',lw=1.2);ax.plot(d['time'][mask],d['after'][mask,j],label='With TCC1',lw=1.1);ax.set_title(f'J{j+1}');ax.set_ylabel('Torque (Nm)')
    axes[0,0].legend(fontsize=8);axes[-1,0].set_xlabel('Time (s)');axes[-1,1].set_xlabel('Time (s)');finish(fig,'01_recorded_torque_change','기록된 시뮬레이터 토크: 장착 전후 AG145+0.5kg / T15')
    zero=[r for r in summary if r['N']=='0'];fig,ax=plt.subplots(figsize=(11,4));ax.bar([r['model'] for r in zero],[max(f(r,'rmse_nm_mean'),1e-12) for r in zero],color=COLORS[:len(zero)]);ax.set_yscale('log');ax.set_ylabel('Torque RMSE (Nm, log)');ax.tick_params(axis='x',rotation=25);finish(fig,'02_zero_shot','Zero-shot 오차: R1은 TCC1 생성 물성을 아는 Oracle')
    fig,axes=plt.subplots(1,2,figsize=(13,4.5));budgets=c['budgets'];xs=[int(n) if n!='all' else 540012 for n in budgets]
    for model in ['M1_head','M1_full','M2_head','M2_full','R2','M3_fixed','M3_full','M4_fixed','M4_full']:
        ax=axes[0] if model.startswith(('M1','M2')) else axes[1];ys=[rm(model,n) for n in budgets];sd=[f(row(model,n),'rmse_nm_std') for n in budgets];ax.plot(xs,ys,'o-',label=model,ms=4);ax.fill_between(xs,np.maximum(np.array(ys)-sd,1e-12),np.array(ys)+sd,alpha=.08)
    for ax in axes:ax.set_xscale('log');ax.set_yscale('log');ax.set_xlabel('Adaptation torque vectors (ALL=540,012)');ax.set_ylabel('Torque RMSE (Nm)');ax.legend(fontsize=8)
    finish(fig,'03_few_shot_curve','Few-shot 학습 곡선: 3 paired 반복 평균 및 표준편차')
    fig,axes=plt.subplots(3,2,figsize=(12,8),sharex=True)
    for model in PRIMARY:
        p=load(out('analysis','representative_'+model+'.npz'));m=p['trajectory']==15
        for j,ax in enumerate(axes.flat):ax.plot(p['time'][m],(p['predicted']-p['actual'])[m,j],label=model,lw=.9);ax.set_title(f'J{j+1}');ax.set_ylabel('Error (Nm)')
    axes[0,0].legend(fontsize=7);axes[-1,0].set_xlabel('Time (s)');axes[-1,1].set_xlabel('Time (s)');finish(fig,'04_joint_errors','관절별 오차: AG145+0.5kg, T15, N100, seed11')
    fig,axes=plt.subplots(3,2,figsize=(11,8),sharex=True)
    pf=load(out('analysis','probe_M3_fixed.npz'));pu=load(out('analysis','probe_M3_full.npz'))
    for j,ax in enumerate(axes.flat):
        ax.plot(pf['velocity'],pf['source'][:,j,0],label='Source function 1');ax.plot(pf['velocity'],pf['adapted'][:,j,0],'--',label='Fixed reuse');ax.plot(pu['velocity'],pu['adapted'][:,j,0],':',label='Full FT');ax.set_title(f'J{j+1}');ax.set_ylabel('Normalized basis value')
    axes[0,0].legend(fontsize=7);axes[-1,0].set_xlabel('Constant history velocity (rad/s)');axes[-1,1].set_xlabel('Constant history velocity (rad/s)');finish(fig,'05_function_reuse','고정 공통 함수와 전체 FT의 함수 단면; 실제 마찰법칙 복원 주장은 아님')
    fig,axes=plt.subplots(1,2,figsize=(13,4))
    for mi,model in enumerate(['M3_fixed','M4_fixed']):
        vals=[r for r in coeff if r['model']==model and r['N']=='100' and r['condition']=='tcc1_ag145_p05' and r['rep']=='0'];axes[mi].bar(np.arange(len(vals)),[f(r,'change') for r in vals]);axes[mi].set_title(model);axes[mi].set_xlabel('Joint/basis coefficient index');axes[mi].set_ylabel('Coefficient change (Nm / normalized basis)')
    finish(fig,'06_coefficient_changes','N100의 신규 조건 계수 변화: AG145+0.5kg, seed11')
    fig,ax=plt.subplots(figsize=(11,5))
    for model in ['R2','M1_head','M1_full','M2_head','M2_full','M3_fixed','M3_full','M4_fixed','M4_full']:
        cc=[r for r in cost if r['model']==model and r['N']=='100'];x=np.mean([f(r,'updated_parameters') for r in cc]);y=rm(model,100);ax.scatter(x,y,s=55,label=model)
    ax.set_xscale('log');ax.set_yscale('log');ax.set_xlabel('Free adaptation parameters');ax.set_ylabel('Test torque RMSE (Nm)');ax.legend(title='Model',loc='center left',bbox_to_anchor=(1.01,.5),fontsize=9);finish(fig,'07_parameter_accuracy','업데이트 변수 수 대비 정확도: N100, 전체 공통 함수의 저장 비용은 별도')
    heat=np.zeros((len(PRIMARY),14))
    for mi,model in enumerate(PRIMARY):
        for ci,name in enumerate(OLD):
            rr=[r for r in ret if r['model']==model and r['N']=='100' and r['old_condition']==name];heat[mi,ci]=np.sqrt(np.mean([f(r,'after_rmse_nm')**2 for r in rr]))
        for ci,name in enumerate(NEW):
            rr=[r for r in conditions if r['model']==model and r['N']=='100' and r['group']=='ALL' and r['condition']==name];heat[mi,ci+7]=np.sqrt(np.mean([f(r,'rmse_nm')**2 for r in rr]))
    fig,ax=plt.subplots(figsize=(14,4));im=ax.imshow(np.log10(np.maximum(heat,1e-12)),aspect='auto',cmap='viridis');ax.set_yticks(range(len(PRIMARY)),PRIMARY);ax.set_xticks(range(14),[n.replace('tcc1_','TC_') for n in OLD+NEW],rotation=40,ha='right');fig.colorbar(im,ax=ax,label='log10 Torque RMSE (Nm)');ax.axvline(6.5,color='white',lw=2);finish(fig,'08_old_new_heatmap','N100 기존/신규 조건 오차; 기존 열은 7개 독립 target 적응 모델의 평균')
    fig,ax=plt.subplots(figsize=(11,4));width=.22
    for k,part in enumerate(['gravity','inertial','coriolis']):
        vals=[f(next(r for r in components if r['condition']==name and r['component']==part),'rms_nm') for name in NEW];ax.bar(np.arange(7)+(k-1)*width,vals,width,label=part)
    ax.set_xticks(range(7),[n.replace('tcc1_','') for n in NEW],rotation=20);ax.set_ylabel('Same-state TCC1 torque change RMS (Nm)');ax.legend();finish(fig,'09_physical_components','추가 하드웨어의 동일 상태 중력/관성/코리올리 성분 변화')
    fig,ax=plt.subplots(figsize=(10,4));models=['R2','M1_head','M1_full','M2_head','M2_full','M3_fixed','M3_full','M4_fixed','M4_full']
    before=[];after=[]
    for model in models:
        rr=[r for r in ret if r['model']==model and r['N']=='100'];before.append(np.sqrt(np.mean([f(r,'before_rmse_nm')**2 for r in rr])));after.append(np.sqrt(np.mean([f(r,'after_rmse_nm')**2 for r in rr])))
    ax.bar(np.arange(len(models))-.18,before,.36,label='Before adaptation');ax.bar(np.arange(len(models))+.18,after,.36,label='After adaptation');ax.set_yscale('log');ax.set_xticks(range(len(models)),models,rotation=30,ha='right');ax.set_ylabel('Old conditions test RMSE (Nm)');ax.legend();finish(fig,'10_retention','기존 조건 성능 보존: 고정 함수의 context 분리는 구조적 보존')
    fig,axes=plt.subplots(3,2,figsize=(12,8),sharex=True)
    actual=load(out('analysis','representative_R2.npz'));mask=actual['trajectory']==15
    for j,ax in enumerate(axes.flat):ax.plot(actual['time'][mask],actual['actual'][mask,j],color='black',lw=1.6,label='Recorded torque');ax.set_title(f'J{j+1}');ax.set_ylabel('Torque (Nm)')
    for model in PRIMARY:
        p=load(out('analysis','representative_'+model+'.npz'))
        for j,ax in enumerate(axes.flat):ax.plot(p['time'][mask],p['predicted'][mask,j],lw=.8,label=model,alpha=.75)
    axes[0,0].legend(fontsize=6,ncol=2);axes[-1,0].set_xlabel('Time (s)');axes[-1,1].set_xlabel('Time (s)');finish(fig,'11_joint_predictions','관절별 토크 예측: AG145+0.5kg / T15 / N100 / seed11')
    pfix=load(out('analysis','probe_M4_fixed.npz'));pfull=load(out('analysis','probe_M4_full.npz'));fig,axes=plt.subplots(3,2,figsize=(11,8),sharex=True)
    for j,ax in enumerate(axes.flat):
        for k in [5,6]:
            ax.plot(pfix['velocity'],pfix['source'][:,j,k],label=f'Source mode{k-4}');ax.plot(pfix['velocity'],pfix['adapted'][:,j,k],'--',label=f'Fixed mode{k-4}');ax.plot(pfull['velocity'],pfull['adapted'][:,j,k],':',label=f'Full mode{k-4}')
        ax.set_title(f'J{j+1}');ax.set_ylabel('Normalized modulation basis')
    axes[0,0].legend(fontsize=6,ncol=2);axes[-1,0].set_xlabel('Constant history velocity (rad/s)');axes[-1,1].set_xlabel('Constant history velocity (rad/s)');finish(fig,'12_shared_modulation_reuse','M4의 두 load-modulated 함수 단면; L=L0+0.5 Lscale 고정')
    dump(out('figures',PUBLICATION,'FIGURE_INDEX.json'),figures)
    full={m:rm(m,'all') for m in PRIMARY};best=min(full,key=full.get);fixed=float(max(f(r,'shared_base_weight_l2_change') for r in reuse if r['model'].endswith('fixed')));converged=sum(r['converged']=='True' for r in physical);r2=rm('R2',100);m4=rm('M4_fixed',100);oracle=rm('R1',0)
    # The report describes this measured comparison; no post-Test architecture changes.
    wins_r2=sum(rm('M4_fixed',n)<rm('R2',n) for n in budgets);wins_m3=sum(rm('M4_fixed',n)<rm('M3_fixed',n) for n in budgets)
    verdict=(f"M4 fixed의 평균 RMSE가 더 낮은 예산은 R2 대비 {wins_r2}/6, M3 fixed 대비 {wins_m3}/6이었다. "
             f"R2의 ALL 오차는 {rm('R2','all'):.8g} Nm이며, 이번 데이터에서 강체 식별만의 설명력을 먼저 확인해야 한다. "
             '공통 함수의 고정 재사용은 구현상 확인됐지만 이 순수 강체 구성 변화만으로 KAN 고유 또는 미학습 하드웨어 전반의 우위를 확립하지는 못한다.')
    summary_rows=[[r['model'],r['N'],f"{f(r,'rmse_nm_mean'):.6g}",f"{f(r,'rmse_nm_std'):.3g}",f"{f(r,'mae_nm_mean'):.6g}",f"{f(r,'p95_nm_mean'):.6g}",f"{f(r,'max_nm_mean'):.6g}"] for r in summary if r['N'] in ['0','100','all']]
    def sec(title,p,tab=None,image=None):return {'title':title,'paragraphs':p,'table':tab,'image':image}
    figure=lambda n:figures[n-1]['path']
    sections=[
      sec('연구 질문과 실제 판정',[verdict,f"N100 pooled Test RMSE: R2={r2:.8g} Nm, M4 fixed={m4:.8g} Nm. Oracle R1={oracle:.8g} Nm. ALL 예산에서 primary 중 최저 모델은 {best} ({full[best]:.8g} Nm)였다.",'신규 하드웨어는 source 학습에 포함하지 않았다. 각 신규 조건과 예산은 같은 source checkpoint에서 독립적으로 시작했다. 데이터 수집은 MuJoCo 폐루프 기록이고, 본 검증은 저장된 상태의 오프라인 토크 예측/적응이다. 실로봇 적응이나 적응 모델의 폐루프 제어 성과가 아니다.']),
      sec('데이터 무결성과 비교 가능한 범위',[f"신규 112 trials / {audit['new_rows']:,}행 전체 CSV 감사와 {audit['all_artifact_hashes_verified']}개 artifact 해시 검증 PASS. 기존 112개 그룹/202,608행 보관 NPZ와 manifest를 검증했다.",'원본 Wide16 100Hz CSV/metadata/bag는 현재 없다. 기존 보관본은 4Hz float32이므로 원본 100Hz 파일의 바이트 동일성/모든 sample 물리를 검증했다고 주장하지 않는다. 비교 Test는 공통 4Hz, 첫 2초를 제외한다. 신규 적응 ALL은 100Hz Train 전체 540,012행이다.',f"Pinocchio 4.1.0과 생성 MuJoCo 모델/labels의 최대 차이는 {max(r['oracle_max_error_nm'] for r in phys['records']):.8g} Nm였다. float64 신규 데이터와 float32 보관본의 정밀도 차이가 있다.",'old history는 4Hz 관측 속도를 과거 0.1초 lag 격자로 인과 보간하며 new history는 100Hz 관측의 실제 lag를 사용했다. 같은 trajectory의 첫 2초를 제외해 history warm-up을 보장했다. 이 관측 해상도 차이는 한계다.']),
      sec('분할, 예산 및 재현 계약',['T1-T12 Train, T13-T14 Validation, T15-T16 Test. source checkpoint 선택은 기존 조건 Validation만 사용했다. target Validation/Test early stopping 또는 하이퍼파라미터 선정은 없다.','예산은 10/50/100/500/1000/ALL이다. 소량 표본은 trajectory-balanced 1초 block 격자에서 중첩 추출했고 모든 모델이 정확히 같은 support를 받았다. ALL은 100Hz 유효 Train 전체이며 Test는 1회당 25,214개 상태이다.','paired 반복 3회: source seed11/29/47, support seed401/409/419. 평균/표준편차는 이 세 반복에서 계산하며 시간 인접 행을 독립 반복으로 세지 않는다. 126개 케이스/각9변형을 실행하고 저장 checkpoint를 다시 열어 지표를 재계산했다.',f"저장 checkpoint 재계산 최대 RMSE 차이 {rv['metric_max_gap']:.6g} Nm. 기존 checkpoint와 원본 데이터는 수정하지 않았다. GitHub push 없음. Each condition starts from the same source model; no sequential weight accumulation."]),
      sec('비교 모델과 알려진 정보',['공통 R0는 최신 PSFB-KAN과 같은 Bare RBD + 알려진 damping이다. 기존 그리퍼만 반영한 R0_configured도 zero-shot 진단에 별도 제시했다. R1은 생성에 사용된 TCC1 공칭 물성까지 아는 Oracle이다.','R2는 generic flange 총 장착물 10개 inertial parameter를 torque 관측만으로 식별한다. M1/M2는 같은 22입력과1806weights의 MLP/KAN이다. 22입력은 q/dq/ddq, 기존 tool one-hot, 기존 payload이며 TCC1 참 질량/CoM/관성 또는 changer ID를 주지 않았다.','MLP/KAN은 확인한 경로에서 호환되는 이전22입력 가중치가 확인되지 않아 원본 구조를 재사용하고 기존 Wide16 Train으로 학습했다. M3/M4는 최신 구조/원 source 관측/원 trainer를 재사용하지만 T15 source 노출을 제거한 clean 가중치를 주 비교에 사용한다. 원 가중치 그대로의 legacy-reuse 결과도 별도 보존했다.','M3=기존 KAN21-8-5/10062weights, θ10+coeff30. M4=기존 LM-spline 추가156weights, θ10+coeff42. M4의 하중 feature는 같은 support의 R2 추정 θ로 계산한다. 참 TCC1 물성은 Oracle/물리 평가 전용이다.']),
      sec('Zero-shot 성능',['추가 target 학습이 없는 source 모델의 결과다. R1의 작은 오차는 알려진 생성 물성과 동일 강체 모델의 일치를 뜻하며 실제 센서 정확도나 일반화 우위가 아니다. source 계수만 적용한 M3/M4와 입력 조건 annotation을 유지한 M1/M2를 비교한다. 그림 표시 하한은1e-12 Nm이고 실제 수치는 표에 제시한다.'],image=figure(2)),
      sec('Few-shot 적응과 전체 재학습',['head는 source 함수를 고정한 최종층 ridge, full은 모든 neural weights의 Adam 적응이다. source 정규화는 고정했다. PSFB fixed는 함수 전체 고정 후 물리 θ와 신규 조건 계수만 식별한다. full은 같은 초기 함수에서 모든 함수 weights도 갱신한다.','각 target full FT는300updates이며 ALL에서는 최소 전체 데이터1pass(528updates)를 보장했다. 목표 Validation/Test로 update 수를 바꾸지 않았다. source pretraining은3000updates, source Validation으로 checkpoint를 선택했다. 모든 budget의 결과를 보존했고 유리한 budget만 선택하지 않았다.'],image=figure(3)),
      sec('정량 결과 표',['전체 값은 7개 신규 조건의 Test 오차를 연결해 계산한 pooled metric이다. P95는 조건별 P95의 평균이 아니라 각 반복의 전체 절대 오차에서 구했다. std는3회 반복 표준편차다. 각 관절/조건/T15/T16 상세 결과는 CSV에 있다.'],tab={'headers':['Model','N','RMSE','std','MAE','P95','Max'],'rows':summary_rows}),
      sec('관절별 예측과 오차',['대표 AG145+0.5kg/T15/N100/seed11을 고정해 표시했다. plot은 결과를 보고 좋은 조건을 골라 바꾼 것이 아니며 코드는 ci=2를 고정했다. 모든 관절과 모든 조건의 지표는 CSV에 보존했다.'],image=figure(4)),
      sec('장착 전후 기록 토크와 물리 변화',['아래는 실제 수집된 시뮬레이터 inverse-dynamics 토크 기록이다. real motor torque 센서 데이터가 아니다. 기록 전후의 작은 tracking 상태 차이와 순수 하드웨어 효과를 구분해 동일 상태 분석도 제공했다.'],image=figure(1)),
      sec('질량, CoM, 관성 및 성분 분석',['Master-only 질량 증가는0.448kg, Tool Plate가 포함되는 나머지 조건은0.593kg이다. 기존 그리퍼 위치가42mm 이동하므로 전체 장착물 CoM/관성 변화는 단순히0.593kg을 같은 위치에 더하는 것과 다르다.','동일 q/dq/ddq에서 Δgravity, Δinertial, Δcoriolis/centrifugal를 계산했다. 알려진 damping은 전후 동일하므로 변화량에서 상쇄된다. 실제 토크 변화량과 같은 상태의 counterfactual 변화를 별도 저장했다.','R2/PSFB의 mass/CoM/inertia 추정 오차와 PSD/KKT 상태는 PHYSICAL_IDENTIFICATION.csv에 있다. 낮은 토크 오차/PSD/KKT는 전체 관성의 정확하거나 유일한 복원을 보장하지 않는다.'],image=figure(9)),
      sec('공통 함수 재사용 검증',[f"fixed 변형의 source 대비 shared base weight L2 변화는 {fixed:.8g}였다. 이것은 구현의 함수 고정이 성립했다는 검증이며 그 함수가 이번 강체 변화에 필요했다는 증거는 아니다.",'아래 함수는 모든21개 과거 속도를 같은 값으로 둔 단면이다. history-dependent 다변수 함수의 일부 단면이며 실제 동적 마찰법칙의 1D 복원이나 KAN edge와 물리법칙의 일대일 대응으로 해석하지 않는다.'],image=figure(5)),
      sec('신규 계수 변화',['신규 계수와 기존 같은 그리퍼 조건의 계수 차이를 joint/basis별로 저장했다. 이번 labels는 강체 역동역학과 알려진 damping으로 설명되는 clean simulation이다. 추가 nonlinear torque의 규모가 작다면 coefficient≈0은 함수 재사용의 실패라기보다 그 함수가 필요하지 않은 데이터일 수 있다.','상대 coefficient 값은 source basis의 정규화/좌표에 의존하므로 질량/CoM/관성의 물리값으로 직접 해석하지 않는다.'],image=figure(6)),
      sec('효율과 파라미터 수',['그림은 최적화의 자유변수 수와 정확도의 관계다. M3/M4 fixed의 update 변수는40/52개지만 저장된 shared function weights는10062/10218개다. total active parameter와 old context 저장 비용을 CSV에 분리했다.','R2는10변수, MLP head186, KAN head390, full MLP/KAN은1806개다. count는 최적화 가능한 변수 수이며 실제로 값이 바뀐 비영 원소의 수가 아니다.'],image=figure(7)),
      sec('기존 조건의 성능 유지',['기존 조건은 각 독립 target-adapted 모델과 source old context를 사용해 동일 Test에서 측정했다. Heatmap의 old 열은7개 독립 신규조건 적응 결과의 평균이며 하나의 joint-trained 모델을 뜻하지 않는다.','frozen function+새 context는 기존 함수/계수를 건드리지 않아 구조적으로100% 보존될 수 있다. 이를 신규 continual-learning 또는 KAN만의 망각 억제 성과로 주장하지 않는다. old RMSE가0에 가까울 때 비율은 불안정하므로 absolute forgetting과 원래/이후 RMSE를 함께 제공했다.'],image=figure(8)),
      sec('기존 조건의 오차 변화',['retention 비율은100×min(1,(before+1e-5)/(after+1e-5))이고 raw RMSE/absolute forgetting이 우선 지표다. frozen context 모델과 shared weights를 바꾸는 full FT의 차이를 함께 해석해야 한다.'],image=figure(10)),
      sec('시간, solver 및 한계',[f"최종 물리 fit의 수렴 표기 {converged}/{len(physical)}. 실패/비수렴 record도 삭제하지 않고 전체 표에 포함했다. PSD의 물리 feasibility와 정확한 참 관성 복원을 구분한다.",'COSTS.csv의 fit_seconds는 support feature와 solver/optimization을 포함한다. cached_prediction_seconds는 미리 계산된 RBD 회귀행렬/history를 이용한 실제 호출 시간이며 실제 제어 시스템 end-to-end latency가 아니다.','NEURAL_INFERENCE_COST/RBD_INFERENCE_COST는 CPU single-state 성분별 측정이다. 두 Python 환경에서 분리 계측한 합은 직렬 성분 추정치이고 IPC/history 획득/센서/제어 통신 비용을 포함하지 않는다.','3 paired 반복과 두 Test 궤적만으로 미학습 모든 하드웨어/실제 센서/접촉·잠금/탄성·백래시·마찰 변화에 대한 일반성을 주장하지 않는다. TCC1 CAD 공칭 질량과 균일밀도 CoM/관성은 실측 물성이 아니다.']),
      sec('원인 분석과 다음 검증',[verdict,'이 데이터는 추가 강체 장착물의 영향과 알려진 수동 damping을 포함한다. 이 경우 정확한 강체 모델 클래스가 원인을 직접 표현하므로 일반 신경망이나 추가 load 함수가 우위를 가질 필요가 없다. 강체 단독 설명력은 이 시뮬레이터의 토크 재구성 범위에 관한 것이고 실제 기계의 허용오차 판정은 아니다.','MLP/KAN의 저예산 적응은 source에서 보지 못한 하드웨어 변화를 소수 관측으로 학습하며 상태 범위/조건별 표본 배치의 영향을 받는다. source Validation에서도 두 구조의 성능 차이가 존재하므로 이를 target adaptation만의 효과로 분리하지 않는다.','개선 방향은 결과를 보고 Test에 맞춰 architecture를 재선택하는 것이 아니다. 다음 사전 등록된 실험에서 실제 미지 마찰/탄성/백래시/잠금 상태, 센서 noise, 미지 link 오차 및 더 다양한 독립 Test 궤적을 추가하고 R2/parametric/POD와 함께 평가한다. 이번 원본/결과/Test 조회 이력을 그대로 보존한다.'])
    ]
    neural=csvrows('NEURAL_INFERENCE_COST.csv');rbd=csvrows('RBD_INFERENCE_COST.csv');src=csvrows('SOURCE_COSTS.csv');timerows=[]
    for model in ['R2','M1_head','M1_full','M2_head','M2_full','M3_fixed','M3_full','M4_fixed','M4_full']:
        n100=[f(r,'fit_seconds') for r in cost if r['model']==model and r['N']=='100'];alln=[f(r,'fit_seconds') for r in cost if r['model']==model and r['N']=='all'];nn=next((f(r,'neural_single_state_us') for r in neural if r['model']==model),0.);pr=next(r for r in rbd if r['model']==model);serial=nn+f(pr,'rbd_single_state_us')+f(pr,'static_load_single_state_us');timerows.append([model,f'{np.mean(n100):.5g}',f'{np.mean(alln):.5g}',f'{nn:.5g}',f'{serial:.5g}'])
    next(s for s in sections if s['title']=='시간, solver 및 한계')['table']={'headers':['Model','N100 fit(s)','ALL fit(s)','NN CPU(us)','Serial est(us)'],'rows':timerows}
    source_rows=[]
    for model in ['MLP','KAN','M3','M4']:
        ss=[r for r in src if r['model']==model];source_rows.append([model,ss[0]['parameters'],f"{np.mean([f(r,'new_source_fit_seconds') for r in ss]):.6g}",f"{np.mean([f(r,'source_best_validation_rmse_nm') for r in ss]):.6g}"])
    sections.insert(4,sec('Source 학습 비용 및 해석상의 공정성',['두 직접 NN은 같은1806weights/3000update와 같은 old Train/Val을 사용했다. Clean M3는 기존 source 관측에서T15를 제외하고6000updates, M4 modulation은1200updates로 재학습했다. 내부 source Val T12는 현재 outer Train 안에 있다. 모든 primary learner의 T15/T16은 사전 학습에서 제외됐다.','PSFB의 synthetic friction source 관측과 직접 NN의 old7조건 clean torque 관측은 다른 source다. 이 결과를 architecture만의 인과 효과나 동일 총 사전 학습 비용 비교로 주장하지 않는다. 새 source context 비용은 SOURCE_COSTS.csv에 별도 기록한다. Source Val 데이터도 서로 달라 이 표의 Val 오차를 같은 문제의 순위로 직접 비교하면 안 된다.'],tab={'headers':['Model','Function params','New source fit(s)','Source Val RMSE'],'rows':source_rows}))
    lineage=read(out('provenance','SOURCE_LINEAGE_AUDIT.json'));legacy=csvrows('LEGACY_REUSE_RMSE.csv');legacy_table=[]
    for model in ['M3_fixed','M3_full','M4_fixed','M4_full']:
        vals=[f(r,'rmse_nm') for r in legacy if r['model']==model and r['N']=='100'];legacy_table.append([model,f'{np.mean(vals):.8g}',f'{rm(model,100):.8g}','legacy exposed / primary clean'])
    sections.insert(1,sec('가중치 계보의 분할 충돌과 교정',['과거 PSFB source는 Wide16 v3의 T1-T11,T15를 Train, T12를 Validation으로 사용했다. 현재 분할의 Test T15와 충돌한다. 원 checkpoint의 실제 train_indices를 원 prepared trajectory에 대조해 확인했다. TCC1 label 노출은 없지만 strict trajectory-holdout으로 볼 수 없다.','따라서 원 가중치 그대로의126케이스를 legacy 보조 결과로 보존하고, T15/T16을 제외한 clean source 함수로 PSFB4변형만126케이스를 추가했다. 주 비교는 직접NN/R2의 동일 결과와 clean PSFB 결과를 결합한다. 같은 support 해시를 확인했고 Test 분할/적응 설정은 바꾸지 않았다.','이 교정은 source 계보 감사 때문에 수행했으며 target 점수에 따른 architecture 탐색이 아니다. 이미 조회한 Test 이력은 보존하고 새 blind query라고 부르지 않는다. 아래는N100 legacy/clean 평균RMSE의 구분이다.'],tab={'headers':['Model','Legacy RMSE','Clean RMSE','Source exposure'],'rows':legacy_table}))
    where=next(i for i,s in enumerate(sections) if s['title']=='관절별 예측과 오차')
    sections.insert(where,sec('관절별 토크 예측',['대표 조건의 실제 기록과 예측을 함께 제시한다. 거의 겹치는 곡선도 구분할 수 있도록 다음 페이지에 오차를 별도로 표시했다.'],image=figure(11)))
    property_table=[[r['condition'].replace('tcc1_',''),f"{r['old_mass_kg']:.6g}",f"{r['new_mass_kg']:.6g}",', '.join(f'{x*1000:.4g}' for x in r['new_com_m']),f"{r['central_inertia_change_kg_m2']:.6g}"] for r in props]
    where=next(i for i,s in enumerate(sections) if s['title']=='질량, CoM, 관성 및 성분 분석')
    sections.insert(where,sec('생성 모델의 공칭 물성 변화',['CoM은 flange/joint6 장착 frame에서의 전체 장착물 중심이며 관성은 전체 장착물의 중심 기준 tensor이다. 제조사 공칭 질량+CAD 추정값이고 실측이 아니다. Bare에는 원래 장착물이 없으므로 Master-only의 CoM을 빈 장착물과의 이동량으로 해석하지 않는다.'],tab={'headers':['Condition','Old mass(kg)','New mass(kg)','New CoM(mm)','Delta Ic norm'],'rows':property_table}))
    id_rows=[]
    for model in ['R2','M3_fixed','M4_fixed']:
        for budget in ['10','100','all']:
            rr=[r for r in physical if r['model']==model and r['N']==budget];id_rows.append([model,budget,f"{np.mean([f(r,'mass_error_g') for r in rr]):.6g}",f"{np.mean([f(r,'com_error_mm') for r in rr]):.6g}",f"{np.mean([f(r,'central_inertia_error_kg_m2') for r in rr]):.6g}"])
    sections.insert(where+2,sec('식별 물성의 실제 오차',['표는7조건×3반복의 평균 절대/벡터 오차다. coefficient가 물리적으로 feasible하다는 것과 생성 물성의 정확도는 다르다. 전체 θ10, 중심 tensor, 계수와 solver certificate는 ESTIMATED_PARAMETERS.json에 제공했다.'],tab={'headers':['Model','N','Mass error(g)','CoM error(mm)','Ic error(kg m2)'],'rows':id_rows}))
    next(s for s in sections if s['title']=='데이터 무결성과 비교 가능한 범위')['paragraphs'].append('신규 수집은 기존 sample0의 무중력보상 초기화를 고쳤다. 이후 제어기는 동일하다. 초기화 차이와 causal history warm-up의 영향을 피하도록 양쪽 모두 첫2초를 제외했다.')
    next(s for s in sections if s['title']=='효율과 파라미터 수')['paragraphs'].append('모든 모델이 공유하는 Bare RBD의 고정 상수는 별도이며, 표의 parameter 수는 학습 표현과 신규 물성 식별 변수이다. 실제 저장 byte 수는 최종 manifest에 기록한다.')
    s=next(s for s in sections if s['title']=='효율과 파라미터 수');s['paragraphs'][0]='그림은 전체 적응 파이프라인의 추정 변수 수와 정확도의 관계다. M3 fixed는40개이고, M4 fixed는 core52개에 별도 하중 추정 θ10을 더한62개다. 저장된 shared function weights는10062/10218개다. active parameter와 old context 비용은 PARAMETER_ACCOUNTING.csv에 분리했다.'
    s['paragraphs'].append('원 COSTS.csv와 봉인 checkpoint의 core count는 보존했다. M4의 load_theta는 관측으로 따로 추정되고 실제 추론에 사용되므로 최종 비용 집계에10개를 추가했다. M3의 사용하지 않는 진단용 load_theta10은 active count에서 제외하고 serialized context scalar 수에는 포함했다. 고정 정규화 buffer는 weight/식별 변수 수에서 제외한다.')
    next(s for s in sections if s['title']=='원인 분석과 다음 검증')['paragraphs'].append('NN은 고정된300/528update cap에서의 결과이고 최적화 수렴을 입증한 결과는 아니다. 수렴한 무제한 신경망의 한계나 architecture의 본질적 순위로 해석하지 않는다. 다음 비교는 Test를 재사용해 튜닝하지 않고 source/내부 validation으로 예산·학습률을 정해야 한다.')
    next(s for s in sections if s['title']=='기존 조건의 성능 유지')['paragraphs'].append('R2/PSFB는 알려진 기존 condition context를 선택해 보존하고 직접 NN은 바뀐 공통 weights를 기존 annotation에 적용한다. 이 저장/context 선택 정책 차이는 retention 비교의 일부다. 모든 모델에 조건별 별도 전체 네트워크 복사를 허용한 matched-storage 대조는 실행하지 않았다.')
    next(s for s in sections if s['title']=='시간, solver 및 한계')['paragraphs'].append('작은 질량/CoM 오차는 noiseless 동일 생성 모델의 역문제 결과이며 실물 질량계/센서의 정밀도를 뜻하지 않는다. source fit timer는 각 trainer 내부 timer로 teacher/일부 전처리 비용을 제외하며 전체 경과는 최종 manifest에 별도 기록한다.')
    where=next(i for i,s in enumerate(sections) if s['title']=='신규 계수 변화')
    sections.insert(where,sec('Shared Function Reuse의 load 함수',['M4의 추가 두 함수도 source와 fixed/full 적응 후를 비교했다. 모든 history lag를 같은 속도로 둔 수학적 단면이며 하중은 source anchor+0.5scale에 고정했다. 실제 hardware trajectory나 실측 마찰법칙이 아니다.'],image=figure(12)))
    ic=csvrows('IDENTIFIED_COMPONENT_ERRORS.csv');icrows=[]
    for model in ['R2','M3_fixed','M3_full','M4_fixed','M4_full']:
        values=[]
        for part in ['gravity','inertial','coriolis','physical_total']:
            rr=[r for r in ic if r['model']==model and r['N']=='100' and r['group']=='ALL' and r['component']==part];values.append(f"{np.sqrt(np.mean([f(r,'rmse_nm')**2 for r in rr])):.6g}")
        icrows.append([model,*values])
    where=next(i for i,s in enumerate(sections) if s['title']=='식별 물성의 실제 오차')
    sections.insert(where+1,sec('식별된 물리 모델의 성분별 오차',['N100에서 추정 θ의 중력/관성/코리올리 기여를 참 물성의 같은 성분과 비교했다. 숫자는7조건×3반복의 RMS이며 단위는Nm이다. neural residual을 제외했으므로 최종 전체 토크 오차와 다를 수 있다. 모든 예산/관절 결과는 IDENTIFIED_COMPONENT_ERRORS.csv에 보존했다.','물리 성분 오차가 최종 오차보다 크면 물리 오차와 residual 보상이 상쇄될 수 있다. 낮은 최종 RMSE만으로 각 물리 성분이 정확히 복원됐다고 판단하지 않는다.'],tab={'headers':['Model','Gravity RMSE','Inertial RMSE','Coriolis RMSE','Physical RMSE'],'rows':icrows}))
    dump(out('reports',PUBLICATION,'REPORT_CONTENT.json'),{'title':'Experiment 4. Unseen End-effector Configuration Adaptation','subtitle':'Wide16 v3 + TCC1 | PSFB-KAN 동역학 적응 검증 | 2026-11-26','verdict':verdict,'sections':sections,'figures':figures})
    md=['# Experiment 4. Unseen End-effector Configuration Adaptation','',verdict,'']
    for s in sections:
        md+=['## '+s['title'],'',*sum(([p,''] for p in s['paragraphs']),[])]
        if s['table']:
            tb=s['table'];md+=['| '+' | '.join(tb['headers'])+' |','| '+' | '.join(['---']*len(tb['headers']))+' |',*['| '+' | '.join(r)+' |' for r in tb['rows']],'']
        if s['image']:md +=['!['+s['title']+']('+s['image']+')','']
    with out('reports',PUBLICATION,'종합보고서_KO.md').open('x',encoding='utf-8') as file:file.write('\n'.join(md))
    decision={'verdict':verdict,'N100_R2_rmse_nm':r2,'N100_M4_fixed_rmse_nm':m4,'oracle_rmse_nm':oracle,'all_primary':full,'best_all_primary':best,'new_continual_learning':False,'real_robot':False,'no_test_selection':True}
    if out('analysis','VERDICT.json').exists():assert read(out('analysis','VERDICT.json'))==decision
    else:dump(out('analysis','VERDICT.json'),decision)
if __name__=='__main__':main()
