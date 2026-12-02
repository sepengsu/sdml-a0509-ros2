"""Register only finalized, verified results in the parent research index."""
from common import *
import copy

def main():
    c=config();root=Path(c['output']);manifest=root/'RUN_MANIFEST.json';run=read(manifest)
    assert run['status']=='COMPLETED_OFFLINE_ADAPTATION' and run['pdf_qa']['status']=='passed'
    research=GRAD/'research';index=research/'H_RESULTS_INDEX.json';prior=read(index);key='experiment04_tcc1_adaptation_20261126'
    record={'run_id':c['run_id'],'root':str(root),'manifest':str(manifest),'manifest_sha256':sha(manifest),'pdf':run['report'],'pdf_sha256':run['report_sha256'],'reproduction':str(HERE/'REPRODUCE_KO.md'),'powershell':str(REPO/'scripts/run_experiment4_adaptation.ps1'),'scope':'user Experiment 4 TCC1 adaptation; distinct from historical EXP04 friction','primary_cases':126,'primary_model_records':1134,'additional_legacy_PSFB_model_records':504,'repetitions':3,'budgets':run['budgets'],'verdict':run['verdict'],'old_raw_100hz_available':False,'primary_PSFB_excludes_T15_T16_from_source':True,'real_robot':False,'closed_loop_adapted_control':False,'github_push':False}
    if key in prior:
        assert prior[key]==record
        print('ALREADY_REGISTERED',key);return
    verdict=run['verdict'];r2=verdict['N100_R2_rmse_nm'];m4=verdict['N100_M4_fixed_rmse_nm']
    title='## 2026-11-26 Experiment 4 TCC1 Unseen End-effector Adaptation'
    body=f'''\n\n{title}\n\n실행 `{c['run_id']}`. 기존 EXP04(마찰)와 별개인 사용자 요청 번호다. 기존 Wide16 v3 112그룹/202608행 보관본과 신규 TCC1 112trial/5062512행을 검증했다. 신규462 artifact 및 기존 입력/기존 모델 해시를 전후 확인했다. 원본 old100Hz CSV/metadata/bag는 없어 공통4Hz에서 비교하며, oldhistory는 인과 보간/newhistory는100Hz actual lag다. 양쪽 첫2초를 제외했다.\n\nT1-T12 Train/T13-T14 Val/T15-T16 Test, target Val/Test로 튜닝하지 않았다. 7조건×6예산(10/50/100/500/1000/ALL)×3 paired 반복=126 primary cases/1134 adapted model records다. ALL은540012개100Hz Train 상태/조건, Test25214상태/반복이다. R0/R1 Oracle/R2와 MLP·KAN head/full 및 PSFB fixed/full을 비교했다. 참 TCC1 물성은 일반 learner에 제공하지 않았다.\n\n원 최신 PSFB source train에T15가 포함된 계보 충돌을 발견했다. 원 가중치 재사용126케이스를 보조 결과로 보존하고, T15/T16 제외 source 함수/정규화/PODteacher로 PSFB4변형126케이스(504 records)를 추가했다. 주 비교는 clean PSFB다. 원 Test 조회 이력은 보존하며 새 blind query로 부르지 않는다.\n\nN100 pooled Test RMSE R2={r2:.9g}Nm, M4 fixed={m4:.9g}Nm. {verdict['verdict']} 고정 함수 weight 변화0은 구현 검증이며 KAN 고유 우월성/새 CL 성과가 아니다. NN 고정300/528update 결과는 수렴한 architecture 순위가 아니다. source 데이터/총 사전학습 비용과 retention context 정책의 차이가 있다.\n\nPDF 전 페이지 render/시각 검수 PASS. PDF=`{run['report']}`. manifest=`{manifest}`. CSV/JSON/신규 가중치/PNG·SVG/source snapshot을 별도 H폴더에 보존했다. 재현=`{HERE/'REPRODUCE_KO.md'}`; PowerShell=`{REPO/'scripts/run_experiment4_adaptation.ps1'}`. indexkey=`{key}`. 기존 데이터/모델 수정·삭제 및 Git commit/push 없음. 실로봇/적응 폐루프/C2 continual learning은 NOT RUN이다.\n'''
    for name in ['WORKLOG.md','DATA_REGISTRY.md']:
        p=research/name;assert title not in p.read_text(encoding='utf-8-sig'),'Unexpected partial registration; preserve and reconcile explicitly'
    new=copy.deepcopy(prior);new[key]=record;assert all(new[k]==v for k,v in prior.items())
    temporary=index.with_name('H_RESULTS_INDEX.experiment04_tcc1.tmp.json');assert not temporary.exists()
    dump(temporary,new);assert read(index)==prior,'Concurrent index update; no overwrite performed'
    os.replace(temporary,index)
    for name in ['WORKLOG.md','DATA_REGISTRY.md']:
        with (research/name).open('a',encoding='utf-8') as f:f.write(body)
    print('REGISTERED',key,'prior entries preserved',len(prior),flush=True)
if __name__=='__main__':main()
