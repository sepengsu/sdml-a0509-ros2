"""Register publication only; never count it as an additional experiment."""
from common import *
import copy

def main():
    manifest=out('RUN_MANIFEST.json');m=read(manifest);assert m['status']=='COMPLETED_RESEARCH_SYNTHESIS' and m['visual_qa_pass']
    index=Path(CONFIG['index']);prior=read(index);key='psfb_kan_total_report_20261126'
    record={'run_id':CONFIG['run_id'],'type':'research_synthesis_no_new_experiment','root':str(ROOT),'manifest':str(manifest),'manifest_sha256':sha(manifest),'pdf':m['pdf'],'pdf_sha256':m['pdf_sha256'],'markdown':m['markdown'],'pages':38,'sections':35,'figures':13,'source_runs':8,'verified_source_artifacts':m['verified_source_artifacts'],'new_training':False,'new_test_inference':False,'new_simulation':False,'source_inputs_preserved':True,'no_github_push':True,'reproduction':str(HERE/'REPRODUCE_KO.md'),'powershell':str(REPO/'scripts/run_psfb_total_report.ps1')}
    if key in prior:assert prior[key]==record;print('ALREADY_REGISTERED');return
    title='## 2026-11-26 PSFB-KAN 전체 + TCC1 총괄 보고서'
    research=index.parent
    for name in ['WORKLOG.md','DATA_REGISTRY.md']:assert title not in (research/name).read_text(encoding='utf-8-sig')
    new=copy.deepcopy(prior);new[key]=record;assert all(new[k]==v for k,v in prior.items())
    tmp=index.with_name('H_RESULTS_INDEX.psfb_total_report.tmp.json');dump(tmp,new);assert read(index)==prior;os.replace(tmp,index)
    entry=f'''\n\n{title}\n\n사용자 확인 범위는 기존 PSFB-KAN 전체 연구와 최신 TCC1 Experiment4 통합이다. S1 최초PSFB/S2성능확증/S3물리ID/S4solver감사/S5load-aware/S6functionreuse/S7물리해석/S8TCC1의8실행을 총괄했다. 신규 학습·Test 추론·시뮬레이션0이며 신규 실험 성과로 합산하지 않는다.\n\n38쪽/35절/13그림(신규8, 검증된S8그림참조5) PDF/Markdown과 근거 CSV/JSON·소스·PS1을 별도 H: 폴더에 출판했다. 원8manifest/PDF와 사용 표 등54근거 artifact 해시를 전후 확인했고 모든 원 실험 수치는 유지했다. Macro/pooled와 C2/M2 등 실행별 별칭, component-supervised 진단과 일반 적응, core52/전체62개 count, T15계보 교정 및 원본4Hz 한계를 구분했다.\n\n판정은 비선형 조건의 함수 재사용·경량화 제한적 지지, KAN 보편 우위/관성 고유복원 미확립, TCC1 순수강체에서R2충분이다. 실로봇·적응 폐루프·신규 지속학습은 미수행이다. 새 성과/가설 검증으로 이전 판정을 승격하지 않는다. 실패v01집계/초안PDF와 출판수정을 보존했다. 전38쪽 render·시각 검수, 목차/outline35개 검증PASS.\n\nPDF=`{m['pdf']}`. Markdown=`{m['markdown']}`. manifest=`{manifest}`. inputaudit=`{ROOT/'provenance/INPUT_AUDIT.json'}`. 재현=`{HERE/'REPRODUCE_KO.md'}`. indexkey=`{key}`. 기존 데이터/모델 변경·삭제 및 Git commit/push 없음.\n'''
    for name in ['WORKLOG.md','DATA_REGISTRY.md']:
        with (research/name).open('a',encoding='utf-8') as f:f.write(entry)
    dump(HERE/'RESULT_LINK.json',record)
    print('PUBLICATION_REGISTERED',key,'previous entries preserved',len(prior),flush=True)
if __name__=='__main__':main()
