"""Create a Korean PDF with linked contents and embedded fonts."""
import json,html
from pathlib import Path
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import SimpleDocTemplate,Paragraph,Spacer,PageBreak,LongTable,TableStyle,Image,KeepTogether,Table
from reportlab.platypus.tableofcontents import TableOfContents
from PIL import Image as PILImage

HERE=Path(__file__).resolve().parent
config=json.loads((HERE/'config.json').read_text(encoding='utf-8'));root=Path(config['output']);content=json.loads((root/'reports/publication_v02/REPORT_CONTENT.json').read_text(encoding='utf-8'))
pdfmetrics.registerFont(TTFont('KR','C:/Windows/Fonts/malgun.ttf'));pdfmetrics.registerFont(TTFont('KR-Bold','C:/Windows/Fonts/malgunbd.ttf'));pdfmetrics.registerFontFamily('KR',normal='KR',bold='KR-Bold',italic='KR',boldItalic='KR-Bold')
ink=colors.HexColor('#203846');teal=colors.HexColor('#137e86');pale=colors.HexColor('#edf4f5');gray=colors.HexColor('#526b76')
body=ParagraphStyle('Body',fontName='KR',fontSize=9.4,leading=15.5,spaceAfter=11,textColor=ink,wordWrap='CJK',splitLongWords=1)
heading=ParagraphStyle('Section',parent=body,fontName='KR-Bold',fontSize=17,leading=24,spaceAfter=19,keepWithNext=True)
small=ParagraphStyle('Small',parent=body,fontSize=8,leading=12,spaceAfter=6,textColor=gray)
cell=ParagraphStyle('Cell',parent=body,fontSize=7.8,leading=11.2,spaceAfter=0)
head=ParagraphStyle('Head',parent=cell,fontName='KR-Bold',textColor=colors.white)
cover=ParagraphStyle('Cover',parent=heading,fontSize=30,leading=43,spaceAfter=24)
deck=ParagraphStyle('Deck',parent=body,fontSize=13,leading=23,spaceAfter=18)
pagew,pageh=A4;margin=43;usable=pagew-2*margin
def p(s,style=body):return Paragraph(html.escape(str(s)),style)
def header(canvas,doc):
    canvas.saveState();canvas.setStrokeColor(teal);canvas.setLineWidth(.8);canvas.line(margin,pageh-34,pagew-margin,pageh-34);canvas.setFont('KR',7);canvas.setFillColor(gray);canvas.drawString(margin,pageh-26,'A0509 / PSFB-KAN Research Synthesis / 2026-11-26');canvas.drawRightString(pagew-margin,24,str(doc.page));canvas.restoreState()
class Report(SimpleDocTemplate):
    def afterFlowable(self,flowable):
        if hasattr(flowable,'section_key'):
            key=flowable.section_key;self.canv.bookmarkPage(key);self.canv.addOutlineEntry(flowable.getPlainText(),key,level=0,closed=False);self.notify('TOCEntry',(0,flowable.getPlainText(),self.page,key))
story=[Spacer(1,44),p('연구 총괄 보고서',small),p('PSFB-KAN',cover),Paragraph('공통 함수 재사용과<br/>동역학 모델 적응의 검증',ParagraphStyle('Cover2',parent=heading,fontSize=23,leading=33,spaceAfter=22)),p(content['subtitle'],deck),Spacer(1,20)]
cards=Table([[p('8개 등록 실행',head),p('13개 분석 그림',head),p('신규 학습 0회',head)]],colWidths=[usable/3]*3)
cards.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,-1),teal),('TOPPADDING',(0,0),(-1,-1),14),('BOTTOMPADDING',(0,0),(-1,-1),14),('LEFTPADDING',(0,0),(-1,-1),14)]));story+=[cards,Spacer(1,25),p('핵심 판정',heading),p('비선형 조건에서의 함수 재사용·경량화는 제한적으로 지지됐다. TCC1의 순수 강체 구성 변화는 물리 파라미터 식별만으로 충분했고, KAN의 보편적 우위와 전체 관성의 고유 복원은 확립되지 않았다.',deck),Spacer(1,18),p('기존 PSFB-KAN 전체 검증 + 최신 TCC1 Experiment 4 통합',small),p('작성 기준일 2026년 11월 26일 | 기존 결과의 근거 통합·해석',small),p('원본 데이터·가중치 보존 | 신규 Test 추론 없음 | GitHub Push 없음',small),PageBreak(),p('목차와 읽는 순서',heading),p('요약 → 방법·검증 원칙 → 기존 비선형/식별 연구 → TCC1 → 통합 판정·후속 검증. 각 장 끝의 [S1]-[S8]은 말미 근거 목록과 연결된다. 실험마다 집계·입력·source가 달라 실행 간 RMSE를 합산하지 않는다.',small)]
toc=TableOfContents();toc.levelStyles=[ParagraphStyle('TOC',fontName='KR',fontSize=8.9,leading=12.3,leftIndent=0,firstLineIndent=0,spaceBefore=3,textColor=ink)];story.extend([Spacer(1,12),toc,PageBreak()])
for i,s in enumerate(content['sections'],1):
    if i>1:story.append(PageBreak())
    h=p(f'{i:02d}. '+s['title'],heading);h.section_key=f'section_{i:02d}';story.append(h)
    for paragraph in s['paragraphs']:
        style=small if paragraph.startswith(('원 manifest:','원 출판본:')) else body
        story.append(p(paragraph,style))
    if s['table']:
        tb=s['table'];n=len(tb['headers']);widths=[usable/n]*n
        if tb['headers'][:2]==['근거','실행']:widths=[35,usable-160,125]
        elif tb['headers'][0]=='모델' and n==4:widths=[76,145,145,usable-366]
        elif n==6:widths=[84,49,49,101,101,usable-384]
        rows=[[p(v,head) for v in tb['headers']]]+[[p(v,cell) for v in row] for row in tb['rows']]
        table=LongTable(rows,colWidths=widths,repeatRows=1,hAlign='LEFT');table.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),teal),('ROWBACKGROUNDS',(0,1),(-1,-1),[colors.white,pale]),('VALIGN',(0,0),(-1,-1),'TOP'),('LEFTPADDING',(0,0),(-1,-1),6),('RIGHTPADDING',(0,0),(-1,-1),6),('TOPPADDING',(0,0),(-1,-1),7),('BOTTOMPADDING',(0,0),(-1,-1),7)]));story+=[Spacer(1,6),table]
    if s['image']:
        with PILImage.open(s['image']) as im:iw,ih=im.size
        width=usable;height=width*ih/iw
        if height>358:height=358;width=height*iw/ih
        fig=next(f for f in content['figures'] if f['path']==s['image']);story.extend([Spacer(1,10),Image(s['image'],width=width,height=height),Spacer(1,7),p(f"그림 {fig['id']}. {fig['title']}",small)])
    story.extend([Spacer(1,8),p('근거: '+', '.join('['+sid+']' for sid in s['sources'])+' | 원 run ID·manifest·수치 CSV는 말미 및 INPUT_AUDIT.json 참조',small)])
target=root/'reports/publication_v02/PSFB_KAN_Total_Report_KO_20261126.pdf'
if target.exists():raise FileExistsError(target)
doc=Report(str(target),pagesize=A4,rightMargin=margin,leftMargin=margin,topMargin=51,bottomMargin=42,title=content['title'],author='A0509 Research',pageCompression=1)
doc.multiBuild(story,onFirstPage=header,onLaterPages=header)
print('KOREAN_TOTAL_REPORT_CREATED',target,'pages',doc.page,flush=True)
