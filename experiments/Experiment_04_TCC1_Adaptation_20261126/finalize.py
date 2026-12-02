"""Immutable output inventory, source preservation and reproducibility registration."""
from common import *
import shutil
def main():
    c=config();root=Path(c['output']);qa=read(out('logs','pdf_qa_publication_v03','verification.json'));assert qa['status']=='passed'
    assert read(out('analysis','CHECKPOINT_REOPEN_VALIDATION.json'))['pass']
    assert len(list(out('jobs').glob('*.json')))==126 and len(list(out('jobs_clean').glob('*.json')))==126
    for seal in ['MODEL_SELECTION_SEAL.json','CLEAN_SOURCE_SEAL.json']:
        assert all(sha(r['path'])==r['sha256'] for r in read(out('provenance',seal))['files'])
    source_checks=[]
    for r in read(out('provenance','INPUTS.json')):
        now=sha(r['path']);assert now==r['sha256'];source_checks.append({**r,'unchanged_after_training':True})
    for r in read(out('provenance','MODEL_SELECTION_SEAL.json'))['pretrained_weights']:
        assert sha(r['path'])==r['sha256'];source_checks.append({**r,'unchanged_after_training':True})
    # Recheck every original target artifact after training, deduplicating shared bags.
    target=Path(c['target']);done={}
    for condition in NEW:
        for n in range(1,17):
            proof=read(target/'simulation'/f'T{n}'/condition/'trial_001/completion.json')
            for relative,digest in proof['artifacts_sha256'].items():
                p=(target/relative).resolve();assert p.is_relative_to(target.resolve())
                if p not in done:done[p]=sha(p)
                assert done[p]==digest,p
        print('FINAL_SOURCE_HASH_PASS',condition,flush=True)
    # Snapshot orchestration and the exact upstream implementation references.
    for path in HERE.iterdir():
        if path.is_file() and path.suffix in ['.py','.json','.md']:shutil.copy2(path,out('source_snapshot',path.name))
    shutil.copy2(REPO/'scripts/run_experiment4_adaptation.ps1',out('source_snapshot','run_experiment4_adaptation.ps1'))
    upstream=[]
    for name in ['networks.py','psfb_kan_model.py','psfb_kan_refinement.py','psfb_solver_audit.py','psfb_kan_identification.py','physical_inertia_fit.py','combined_actual_fit.py','exp04_actual.py','load_aware_basis.py','function_reuse_model.py']:
        path=GRAD/'pkan-robot-modeling/src/model'/name;upstream.append({'path':str(path),'sha256':sha(path),'modified_during_experiment':path.stat().st_mtime>read(out('provenance','START.json'))['unix_start']});shutil.copy2(path,out('source_snapshot','upstream',name))
    helper=GRAD/'data_analysis/h1_metrics.py';shutil.copy2(helper,out('source_snapshot','upstream','h1_metrics.py'))
    shutil.copy2(GRAD/'scripts/qa_actual_h1_pdf.py',out('source_snapshot','upstream','qa_actual_h1_pdf.py'))
    dump(out('provenance','FINAL_SOURCE_PRESERVATION.json'),{'pass':True,'registered_inputs':source_checks,'original_TCC1_artifacts_rehashed':len(done),'upstream_implementation':upstream,'upstream_hash_time':'final snapshot; existing function checkpoint hashes were verified before and after training','no_commit_or_push':True})
    records=[]
    for path in sorted(root.rglob('*')):
        if path.is_file() and path.name not in ['RUN_MANIFEST.json','RUN_MANIFEST.json.partial']:
            records.append({'path':path.relative_to(root).as_posix(),'bytes':path.stat().st_size,'sha256':sha(path)})
    total=sum(r['bytes'] for r in records);assert total<c['storage_budget_bytes']
    report=root/'reports/publication_v03/Experiment_04_TCC1_Adaptation_종합보고서_KO.pdf';verdict=read(out('analysis','VERDICT.json'))
    dump(out('RUN_MANIFEST.json'),{'run_id':c['run_id'],'status':'COMPLETED_OFFLINE_ADAPTATION','root':str(root),'report':str(report),'report_sha256':sha(report),'data_audit':read(out('provenance','DATA_AUDIT.json')),'primary_cases':126,'legacy_cases':126,'primary_adapted_model_records':1134,'additional_legacy_PSFB_model_records':504,'repetitions':3,'budgets':c['budgets'],'full_adaptation_rows_per_condition':540012,'test_rows_per_repetition':25214,'primary_PSFB_source_excludes_T15_T16':True,'legacy_T15_source_exposure_disclosed':True,'new_TCC1_in_pretraining':False,'verdict':verdict,'elapsed_seconds_from_data_preparation_including_authoring_overlap':time.time()-read(out('provenance','START.json'))['unix_start'],'storage_bytes':total,'storage_cap_bytes':c['storage_budget_bytes'],'pdf_qa':qa,'artifacts':records,'no_github_push':True,'real_robot':False,'adapted_closed_loop_control':False})
    print('FINAL_MANIFEST_PASS',len(records),total,flush=True)
if __name__=='__main__':main()
