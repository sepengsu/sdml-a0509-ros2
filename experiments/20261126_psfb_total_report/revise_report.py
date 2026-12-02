"""Clarify cross-run model aliases without changing any scientific values."""
from common import *

def main():
    content=read(out('reports','REPORT_CONTENT.json'))
    section=next(s for s in content['sections'] if s['title']=='보고서 범위와 용어')
    section['paragraphs'] += [
        'S6의 B2는 Strong POD7, B3는 Joint Parametric 기준이다. S7의 K0=기본 PSFB-KAN, K1=Load-aware KAN, K2=LM-KAN Linear, K3=LM-KAN Spline이다. P0=Nominal RBD, P1=Direct PSD, P2=Sequential Parametric, P3=Joint Parametric, P4=Strong POD, P5=LM-MLP, P6=LM-POD다.',
        'S8의 M1=RBD+MLP, M2=RBD+KAN, M3=기본 PSFB-KAN, M4=Shared Function Reuse PSFB-KAN이다. head는 출력층 적응, fixed는 공통 함수 고정, full은 함수 전체 FT다. 같은 약어라도 실행 ID와 함께 읽는다.'
    ]
    for s in content['sections']:
        if s['title'].startswith('근거 자료 목록'):
            s['paragraphs']=[v.replace('\\','/') for v in s['paragraphs']]
    dump(out('reports','publication_v02','REPORT_CONTENT.json'),content)
    md=['# '+content['title'],'',content['subtitle'],'','작성일: '+content['date'],'','기존8개 실행의 근거 통합. 신규 학습·Test 추론 없음.','']
    for n,s in enumerate(content['sections'],1):
        md+=['## '+str(n)+'. '+s['title'],'',*sum(([p,''] for p in s['paragraphs']),[])];tb=s['table']
        if tb:md+=['| '+' | '.join(tb['headers'])+' |','| '+' | '.join(['---']*len(tb['headers']))+' |',*['| '+' | '.join(r)+' |' for r in tb['rows']],'']
        if s['image']:md+=['!['+s['title']+']('+s['image']+')','']
        md+=['근거: '+', '.join('['+r+']' for r in s['sources']),'']
    with out('reports','publication_v02','PSFB_KAN_Total_Report_KO_20261126.md').open('x',encoding='utf-8') as f:f.write('\n'.join(md))
    dump(out('provenance','PUBLICATION_REVISION.json'),{'revision':'publication_v02','reason':'Explicit model aliases across S6/S7/S8; normalize bibliography path separators for Korean font rendering','scientific_values_changed':False,'original_draft_preserved':True})
    print('PUBLICATION_CLARIFIED',flush=True)
if __name__=='__main__':main()
