"""Rehash only the synthesis inputs, snapshot authoring code, inventory outputs."""
from common import *
import shutil

def main():
    qa=read(out('logs','pdf_qa_publication_v02','verification.json'));assert qa['status']=='passed' and qa['pages']==38
    pdf=out('reports','publication_v02','PSFB_KAN_Total_Report_KO_20261126.pdf');assert sha(pdf)==qa['pdf_sha256']
    inputs=read(out('provenance','INPUT_AUDIT.json'));current_index=read(CONFIG['index']);checks=[]
    for s in inputs['sources']:assert current_index[s['key']]==s['metadata'],'Registered source changed during synthesis'
    for r in inputs['files']:
        digest=sha(r['path'])
        if r['kind']!='input_index':assert digest==r['sha256'],r['path']
        checks.append({**r,'sha256_after':digest,'unchanged':digest==r['sha256']})
    original=read(out('reports','REPORT_CONTENT.json'));published=read(out('reports','publication_v02','REPORT_CONTENT.json'));assert len(original['sections'])==len(published['sections'])==35
    assert original['figures']==published['figures'] and len(published['figures'])==13
    for a,b in zip(original['sections'],published['sections']):assert all(a[k]==b[k] for k in ['title','table','image','sources'])
    dump(out('provenance','SOURCE_AUDIT_FINAL.json'),{'pass':True,'source_runs':8,'checked_artifacts':len(checks),'checks':checks,'selected_registry_entries_unchanged':True,'original_manifests_and_PDFs_unchanged':True,'scientific_tables_unchanged_in_publication_revision':True,'no_new_training':True,'no_new_test_inference':True,'no_github_push':True})
    for path in HERE.iterdir():
        if path.is_file() and path.suffix in ['.py','.json','.md']:shutil.copy2(path,out('source_snapshot',path.name))
    shutil.copy2(REPO/'scripts/run_psfb_total_report.ps1',out('source_snapshot','run_psfb_total_report.ps1'))
    shutil.copy2(GRAD/'scripts/qa_actual_h1_pdf.py',out('source_snapshot','upstream','qa_actual_h1_pdf.py'));shutil.copy2(GRAD/'data_analysis/h1_metrics.py',out('source_snapshot','upstream','h1_metrics.py'))
    artifacts=[]
    for path in sorted(ROOT.rglob('*')):
        if path.is_file() and path.name!='RUN_MANIFEST.json':artifacts.append({'relative_path':path.relative_to(ROOT).as_posix(),'bytes':path.stat().st_size,'sha256':sha(path)})
    size=sum(r['bytes'] for r in artifacts);assert size<CONFIG['storage_cap_bytes']
    manifest={'run_id':CONFIG['run_id'],'status':'COMPLETED_RESEARCH_SYNTHESIS','root':str(ROOT),'pdf':str(pdf),'pdf_sha256':sha(pdf),'markdown':str(out('reports','publication_v02','PSFB_KAN_Total_Report_KO_20261126.md')),'pages':38,'sections':35,'figures':13,'new_figures':8,'referenced_verified_S8_figures':5,'source_runs':8,'verified_source_artifacts':len(checks),'source_manifest_paths':[s['manifest'] for s in inputs['sources']],'source_inputs_preserved':True,'new_training':False,'new_test_inference':False,'new_simulation':False,'cross_benchmark_error_pooling':False,'no_github_push':True,'pdf_qa':str(out('logs','pdf_qa_publication_v02','verification.json')),'visual_qa_pass':True,'preserved_failed_draft':'H:/a0509-data/graduate/reports/PSFB_KAN_Total_Report_20261126_v01','storage_bytes':size,'storage_cap_bytes':CONFIG['storage_cap_bytes'],'artifacts':artifacts}
    dump(out('RUN_MANIFEST.json'),manifest);print('TOTAL_REPORT_FINALIZED',len(artifacts),size,'bytes',flush=True)
if __name__=='__main__':main()
