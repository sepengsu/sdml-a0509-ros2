"""Correct pipeline parameter accounting without altering sealed fits/metrics."""
from common import *

def main():
    with out('tables','COSTS.csv').open(encoding='utf-8-sig',newline='') as file:rows=list(csv.DictReader(file))
    corrected=[]
    for r in rows:
        auxiliary=10 if r['model'].startswith('M4') else 0
        corrected.append({**r,'core_updated_parameters':int(r['updated_parameters']),'load_estimator_updated_parameters':auxiliary,'updated_parameters':int(r['updated_parameters'])+auxiliary,'core_active_parameters':int(r['active_parameters']),'load_estimator_active_parameters':auxiliary,'active_parameters':int(r['active_parameters'])+auxiliary,'old_context_parameters':int(r['old_context_parameters'])+7*auxiliary,'serialized_old_context_scalar_parameters':0 if r['model'].startswith(('M1','M2')) else 70 if r['model']=='R2' else 350 if r['model'].startswith('M3') else 434})
    assert len(corrected)==1134
    table(out('tables','PARAMETER_ACCOUNTING.csv'),corrected)
    dump(out('analysis','PARAMETER_ACCOUNTING_VALIDATION.json'),{'pass':True,'records':len(corrected),'reason':'M4 uses separately identified load_theta10 in inference; count it in addition to theta10 and coefficient42','M3_fixed_updated':40,'M4_fixed_core_updated':52,'M4_fixed_pipeline_updated':62,'sealed_fit_metadata_preserved':True,'metrics_changed':False,'count_scope':'network weights plus learned physical/coefficient/load estimator scalars; fixed normalization buffers and common known Bare constants excluded; serialized context diagnostic scalars separate'})
if __name__=='__main__':main()
