"""Render the measured Korean report with embedded fonts and verified figures."""
import json,html
from pathlib import Path
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import SimpleDocTemplate,Paragraph,Spacer,PageBreak,LongTable,TableStyle,Image
from PIL import Image as PILImage

HERE=Path(__file__).resolve().parent
config=json.loads((HERE/'config.json').read_text(encoding='utf-8'));root=Path(config['output']);content=json.loads((root/'reports/publication_v03/REPORT_CONTENT.json').read_text(encoding='utf-8'))
pdfmetrics.registerFont(TTFont('KR','C:/Windows/Fonts/malgun.ttf'));pdfmetrics.registerFont(TTFont('KR-Bold','C:/Windows/Fonts/malgunbd.ttf'));pdfmetrics.registerFontFamily('KR',normal='KR',bold='KR-Bold',italic='KR',boldItalic='KR-Bold')
ink=colors.HexColor('#203846');teal=colors.HexColor('#137e86');pale=colors.HexColor('#edf4f5')
body=ParagraphStyle('Body',fontName='KR',fontSize=9.2,leading=14.6,spaceAfter=10,textColor=ink,wordWrap='CJK')
heading=ParagraphStyle('Heading',parent=body,fontName='KR-Bold',fontSize=16,leading=23,spaceAfter=18,keepWithNext=True)
small=ParagraphStyle('Small',parent=body,fontSize=7.4,leading=10.6,spaceAfter=0)
cell=ParagraphStyle('Cell',parent=small,fontName='KR',textColor=ink)
head=ParagraphStyle('Head',parent=cell,fontName='KR-Bold',textColor=colors.white)
pagew,pageh=A4;margin=42;usable=pagew-2*margin
def p(s,style=body):return Paragraph(html.escape(str(s)),style)
def header(canvas,doc):
    canvas.saveState();canvas.setStrokeColor(teal);canvas.setLineWidth(1);canvas.line(margin,pageh-34,pagew-margin,pageh-34);canvas.setFont('KR',7);canvas.setFillColor(ink);canvas.drawString(margin,pageh-27,'A0509 / Experiment 4 / TCC1 Adaptation / 2026-11-26');canvas.drawRightString(pagew-margin,24,f'{doc.page}');canvas.restoreState()
story=[]
for index,s in enumerate(content['sections']):
    if index:story.append(PageBreak())
    if index==0:
        story+=[p('Experiment 4',heading),p('미학습 엔드이펙터 구성 적응 검증',heading),p(content['subtitle'],small),Spacer(1,18)]
    story.append(p(f'{index+1:02d}. '+s['title'],heading))
    story.extend(p(x) for x in s['paragraphs'])
    if s['table']:
        tb=s['table'];rows=[[p(x,head) for x in tb['headers']]]+[[p(x,cell) for x in row] for row in tb['rows']]
        widths=[usable/len(tb['headers'])]*len(tb['headers']);table=LongTable(rows,colWidths=widths,repeatRows=1,hAlign='LEFT')
        table.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),teal),('ROWBACKGROUNDS',(0,1),(-1,-1),[colors.white,pale]),('VALIGN',(0,0),(-1,-1),'TOP'),('LEFTPADDING',(0,0),(-1,-1),5),('RIGHTPADDING',(0,0),(-1,-1),5),('TOPPADDING',(0,0),(-1,-1),6),('BOTTOMPADDING',(0,0),(-1,-1),6),('LINEBELOW',(0,0),(-1,0),.5,teal)]));story+=[Spacer(1,6),table]
    if s['image']:
        with PILImage.open(s['image']) as im:iw,ih=im.size
        width=usable;height=width*ih/iw
        if height>425:height=425;width=height*iw/ih
        story.extend([Spacer(1,10),Image(s['image'],width=width,height=height)])
        fig=next(x for x in content['figures'] if x['path']==s['image']);story.extend([Spacer(1,8),p(fig['title'],small)])
target=root/'reports/publication_v03/Experiment_04_TCC1_Adaptation_종합보고서_KO.pdf'
if target.exists():raise FileExistsError(target)
doc=SimpleDocTemplate(str(target),pagesize=A4,rightMargin=margin,leftMargin=margin,topMargin=50,bottomMargin=42,title='Experiment 4 - TCC1 Adaptation',author='A0509 Research',pageCompression=1)
doc.build(story,onFirstPage=header,onLaterPages=header)
print(target)
