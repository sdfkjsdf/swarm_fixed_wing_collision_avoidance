#!/usr/bin/env python3
"""Three title-free landscape figures for a report; strictly offline drawing.

Reuse the existing C++ export, pair checks, plotting functions and PDF helpers.
No changes to runtime behavior, ROS messages, SILS or the original report PDFs.
"""
import json
import subprocess

import build_method_report_pdf as r
from reportlab.pdfgen import canvas
from reportlab.pdfbase import pdfmetrics
from reportlab.lib.units import mm
from reportlab.lib.colors import HexColor
from pypdf import PdfReader
from PIL import Image

OUT = r.ROOT / "output/pdf/auto_acas_method_20260909/insert_figures"
WIDTH_MM = 270
TEXTS = []


def t(c,x,y,value,size=17,color=r.INK,bold=False,align="left"):
    r.text(c,x,y,value,size,color,bold,align)
    length=sum(pdfmetrics.stringWidth(s,font,size) for font,s in r.runs(value,bold))
    start=x-{"left":0,"center":.5,"right":1}[align]*length
    assert start>=0 and start+length<=r.W, (value,start,start+length,r.W)
    assert size*.7<=y<=r.H-3,(value,y,r.H)
    TEXTS.append(value)


def p(c,value,x,y,width,size=17,leading=23,color=r.INK):
    result=r.para(c,value,x,y,width,size,leading,color,bottom_padding=6)
    TEXTS.append(value)
    return result


def block(c,x,y,w,h,label,fill=r.LIGHT,stroke=r.RULE,size=17,bold=False):
    r.rect(c,x,y,w,h,fill,stroke,5)
    lines=label.split("\n")
    leading=size+4
    first=y+h/2-(len(lines)-1)*leading/2+size*.32
    assert len(lines)*leading<=h-8,(label,h)
    for i,s in enumerate(lines):
        length=sum(pdfmetrics.stringWidth(run,font,size) for font,run in r.runs(s,bold))
        assert length<w-18,(label,length,w)
        t(c,x+w/2,first+i*leading,s,size,bold=bold,align="center")
    assert x>=0 and x+w<=r.W and y>=0 and y+h<=r.H


def aircraft(c,x,y,vehicle,size=32):
    """Same fixed-wing outline and per-aircraft color as the flight-result plot."""
    c.saveState()
    c.translate(x,r.H-y); c.scale(size/2,size/2)
    path=c.beginPath()
    path.moveTo(*r.AIRCRAFT_OUTLINE[0])
    for point in r.AIRCRAFT_OUTLINE[1:]:
        path.lineTo(*point)
    path.close()
    c.setFillColor(HexColor(r.AIRCRAFT_COLORS[vehicle]))
    c.drawPath(path,fill=1,stroke=0)
    c.restoreState()


def graph_example():
    """Illustrative sign masks, NOT measured flight AD values.

    Every displayed relation and graph edge comes from these same ten masks.
    """
    rolls=(-50,-30,-15,0,15,30,50)
    masks={(i,j):set() for i in range(5) for j in range(i+1,5)}
    masks[0,1]={(1,4),(2,5),(3,4),(4,2)}
    masks[1,2]={(1,5),(3,3)}
    masks[3,4]={(0,6),(6,0)}
    adjacency=[[False]*5 for _ in range(5)]
    for (i,j),cells in masks.items():
        adjacency[i][j]=adjacency[j][i]=bool(cells)
    remaining=set(range(5)); groups=[]
    while remaining:
        group=set(); pending=[min(remaining)]
        while pending:
            i=pending.pop()
            if i in group: continue
            group.add(i)
            pending.extend(j for j in range(5) if adjacency[i][j] and j not in group)
        remaining-=group; groups.append(tuple(sorted(group)))
    assert groups==[(0,1,2),(3,4)]
    assert sum(7**len(group) for group in groups)==392
    assert all(not adjacency[i][i] for i in range(5))
    assert all(adjacency[i][j]==adjacency[j][i] for i in range(5) for j in range(5))
    return rolls,masks,adjacency,groups


def plot_image(c,path,x,y,w,h):
    # Retain Matplotlib alpha compositing for covariance ellipses. Some SVG-to-PDF
    # converters discard group opacity, obscuring the mean paths and PMR marks.
    with Image.open(path) as image:
        iw,ih=image.size
    scale=min(w/iw,h/ih)
    dw,dh=iw*scale,ih*scale
    r.image(c,path,x+(w-dw)/2,y+(h-dh)/2,dw,dh)


def section(c,x,y,title,width):
    t(c,x,y,title,18,bold=True)
    r.line(c,x,y+11,x+width,y+11)


def risk(c,data,items,pairs):
    pair=pairs[5,5]
    left,right=r.risk_plots(data,items,pairs,font_scale=1.28,prefix="insert_risk")
    plot_image(c,left,8,9,278,286)
    plot_image(c,right,296,9,278,286)
    r.line(c,589,10,589,533)
    t(c,25,319,"PMR 시각의 거리 예산",18,bold=True)
    start=25; scale=522/25; x=start
    for value,col in ((data["size"],"#A8B5C0"),(data["dsd"],"#87A7C4"),
                      (pair["u95"],"#DFC4A9")):
        r.rect(c,x,362,value*scale,25,col,col,0); x+=value*scale
    xp=start+pair["pmr"]*scale
    t(c,xp,345,f"PMR {pair['pmr']:.2f} m",17,align="center")
    r.arrow(c,[(xp,349),(xp,362)],r.INK)
    t(c,559,345,f"MASD {pair['masd']:.2f} m",17,align="right")
    t(c,25,418,f"크기 1.50 m + DSD 10 m + U95 {pair['u95']:.2f} m",17)
    t(c,25,446,"+ Bcomm 0 m",17)
    t(c,559,446,f"AD = {pair['ad']:.2f} m",20,r.RED,True,align="right")
    t(c,559,474,"예측 안전 여유 부족",18,r.RED,align="right")
    p(c,"불확실성 여유는 PMR 시각에서 평가하며,\nCone 표면 사이의 최단거리를 구하는 방식은 아니다.",
      25,490,541,16,22,r.GRAY)

    x=611; width=558
    section(c,x,28,"1  같은 시각의 평균 거리에서 PMR 탐색",width)
    r.equation(c,r"R_{ij}(\tau)=\|\hat{\mathbf{p}}_j(\tau)-\hat{\mathbf{p}}_i(\tau)\|,\quad"
                 r"\mathrm{PMR}=\min_{\tau\in\mathcal{T}_{ij}}R_{ij}(\tau)",x,55,19,max_width=width)
    p(c,"p̂ᵢ, p̂ⱼ: 공통시각으로 정렬한 두 기체의 3D 평균 위치\n"
        "τ: 평가 이후 미래 시간\nTᵢⱼ: 유효한 0.1 s 간격 평가 시각 집합",x,108,width,17,24)
    section(c,x,210,"2  PMR 시각의 상대 위치 불확실성",width)
    r.equation(c,r"\Sigma_{\mathrm{rel}}=\Sigma_{p,i}+\Sigma_{p,j},\quad"
                 r"U_{95}=\sqrt{q_{95}\,\mathbf{n}^T\Sigma_{\mathrm{rel}}\mathbf{n}}",x,237,20,max_width=width)
    p(c,"Σp: 위치 공분산 / Σrel: 두 기체의 위치 공분산 합\n"
        "n: 평균 위치 사이의 단위 방향\nq95: 7.8147 / U95: 공분산 기반 거리 여유",x,291,width,17,24)
    section(c,x,394,"3  필요 안전거리 MASD와 남는 여유 AD",width)
    r.equation(c,r"\mathrm{MASD}=b_i+b_j+\mathrm{DSD}+U_{95}+B_{\mathrm{comm}}",x,421,21,max_width=width)
    r.equation(c,r"\mathrm{AD}=\mathrm{PMR}-\mathrm{MASD}",x,460,22,max_width=width)
    p(c,"bᵢ, bⱼ: 각 기체 반익폭 / DSD: 요구 분리거리\n"
        "Bcomm: 설정된 추가 통신 여유",x,501,width,17,23)


def graph(c):
    rolls,masks,adjacency,groups=graph_example()
    t(c,16,30,"기체 쌍별 롤각 조합 평가",23,bold=True)
    t(c,480,30,"⑤ 기체 간 위험 관계",23,bold=True)
    t(c,835,30,"연결된 기체의 그룹 구성",23,bold=True)
    t(c,1145,30,"⑥ 그룹별 기동 조합 비교",23,bold=True)
    t(c,16,60,"기체 0–1의 7×7 평가 예시",18)
    aircraft(c,40,91,0,29); t(c,64,98,"기체 0 · 행",18,r.AIRCRAFT_COLORS[0])
    aircraft(c,238,91,1,29); t(c,260,98,"기체 1 · 열",18,r.AIRCRAFT_COLORS[1])
    # Diagonally divided corner: candidate roll angles, never aircraft IDs.
    x,y,header,cell=16,133,90,40
    r.rect(c,x,y,header,70,r.LIGHT,r.RULE,0)
    r.line(c,x,y+70,x+header,y,r.GRAY,1)
    t(c,x+7,y+20,"기체 1",17,r.AIRCRAFT_COLORS[1])
    t(c,x+9,y+40,"열 →",16,r.AIRCRAFT_COLORS[1])
    t(c,x+header-6,y+51,"기체 0",17,r.AIRCRAFT_COLORS[0],align="right")
    t(c,x+header-6,y+66,"행 ↓",15,r.AIRCRAFT_COLORS[0],align="right")
    def roll_label(value):
        return (f"+{value}" if value>0 else str(value).replace("-","−"))+"°"
    for index,angle in enumerate(rolls):
        r.rect(c,x+header+index*cell,y,cell,70,r.LIGHT,r.RULE,0)
        t(c,x+header+(index+.5)*cell,y+43,roll_label(angle),16.5,align="center")
        r.rect(c,x,y+70+index*cell,header,cell,r.LIGHT,r.RULE,0)
        t(c,x+header/2,y+70+(index+.5)*cell+6,roll_label(angle),18,align="center")
    for row in range(7):
        for col in range(7):
            unsafe=(row,col) in masks[0,1]
            xx,yy=x+header+col*cell,y+70+row*cell
            r.rect(c,xx,yy,cell,cell,"#F1C9AC" if unsafe else "#FFFFFF",r.RULE,0)
            t(c,xx+cell/2,yy+cell/2+7,"×" if unsafe else "·",22,
              r.ORANGE if unsafe else "#A7B1BA",align="center")
    # Representative danger at row -30°, column +15°.
    c.saveState(); c.setLineWidth(2); c.setStrokeColor(HexColor(r.ORANGE))
    c.rect(x+header+4*cell,r.H-(y+70+2*cell),cell,cell,fill=0,stroke=1)
    c.restoreState()
    t(c,17,510,"×: AD<0  /  ·: AD≥0",18)
    r.arrow(c,[(405,283),(470,283)],r.ORANGE,1.5)
    t(c,438,233,"전체 10쌍",16,align="center")
    t(c,438,256,"반복 평가",16,align="center")

    t(c,480,60,"행·열은 기체 번호 0~4",18)
    t(c,480,92,"49개 중 하나라도 AD<0이면 연결",17)
    mx,my,mc=540,195,43
    for i in range(5):
        aircraft(c,mx+(i+.5)*mc,my-61,i,24)
        t(c,mx+(i+.5)*mc,my-26,str(i),21,r.AIRCRAFT_COLORS[i],align="center")
        aircraft(c,mx-47,my+(i+.5)*mc,i,24)
        t(c,mx-13,my+(i+.5)*mc+7,str(i),21,r.AIRCRAFT_COLORS[i],align="right")
        for j in range(5):
            xx,yy=mx+j*mc,my+i*mc
            fill="#E0E5EA" if i==j else "#F1C9AC" if adjacency[i][j] else "#FFFFFF"
            r.rect(c,xx,yy,mc,mc,fill,r.RULE,0)
            if adjacency[i][j]:
                t(c,xx+mc/2,yy+mc/2+7,"●",21,r.ORANGE,align="center")
    t(c,480,451,"●: 위험 관계 있음",18)
    t(c,480,478,"빈칸: 없음  /  회색: 자기 자신",17,r.GRAY)
    r.arrow(c,[(772,283),(824,283)],r.GRAY,1.5)

    t(c,835,60,"표의 연결 관계를 그대로 사용",18)
    positions={0:(874,228),1:(960,190),2:(1045,228),3:(900,391),4:(1020,391)}
    r.rect(c,835,116,250,166,r.LIGHT,r.RULE,7)
    r.rect(c,835,319,250,125,r.ORANGE_LIGHT,r.RULE,7)
    for gi,group in enumerate(groups):
        t(c,960,148 if gi==0 else 350,"그룹 "+chr(65+gi)+f" · {len(group)}대",21,align="center")
        for i in group:
            for j in group:
                if j<=i or not adjacency[i][j]: continue
                a,b=positions[i],positions[j]
                dx,dy=b[0]-a[0],b[1]-a[1]; length=(dx*dx+dy*dy)**.5
                r.line(c,a[0]+20*dx/length,a[1]+20*dy/length,
                       b[0]-20*dx/length,b[1]-20*dy/length,r.GRAY,1.7)
        for i in group:
            xx,yy=positions[i]; aircraft(c,xx,yy,i,38)
            t(c,xx,yy+37,f"기체 {i}",18,r.AIRCRAFT_COLORS[i],align="center")
    r.arrow(c,[(1088,205),(1136,205)],r.GRAY,1.5)
    r.arrow(c,[(1088,384),(1136,384)],r.GRAY,1.5)

    r.rect(c,1145,116,395,328,r.LIGHT,r.RULE,7)
    r.line(c,1165,282,1520,282)
    for gi,group in enumerate(groups):
        yy=175 if gi==0 else 344
        t(c,1342,yy,"그룹 "+chr(65+gi)+": "+"·".join(map(str,group)),22,align="center")
        exponent="³" if len(group)==3 else "²"
        t(c,1342,yy+48,f"7{exponent} = {7**len(group)}개 조합",27,align="center")
    r.arrow(c,[(1342,444),(1342,477)],r.GRAY,1.5)
    block(c,1145,477,395,67,"하나의 회피기동 조합으로 통합",size=21)

    block(c,16,541,370,49,"기체 쌍별 AD 평가값 저장",size=21)
    r.arrow(c,[(196,483),(196,541)],r.BLUE,1.5)
    r.arrow(c,[(386,566),(1106,566),(1106,461),(1220,461),(1220,444)],r.BLUE,1.6)
    t(c,730,553,"같은 회차 AD 표 재사용 · 궤적 재계산 없음",20,r.BLUE,align="center")
    r.line(c,16,605,1540,605)
    t(c,778,634,"구조 예시: 쌍별 AD 계산 10×49=490개  |  기동 조합 비교 16,807개 → 343+49=392개",20,align="center")


def coordination(c):
    t(c,83,24,"⑦ 후보 조합 독립 평가",18,bold=True)
    t(c,290,24,"전체 후보 ID 배열",18,bold=True)
    t(c,486,24,"결과 공유",18,bold=True)
    t(c,638,24,"상대 제안 확인",18,bold=True)
    t(c,905,24,"각 기체의 처리 결과",18,bold=True)
    ys=[84,153,222,291,360]
    for i,y in enumerate(ys):
        t(c,8,y+6,f"기체 {i}",17,bold=True)
        block(c,84,y-28,157,56,"후보 조합\n독립 평가",size=16)
        block(c,277,y-28,153,56,"제안 ID 배열\n6,0,5,3,1",size=16)
        r.arrow(c,[(241,y),(277,y)])
        r.arrow(c,[(430,y),(469,y)],dash=[3,2])
        r.arrow(c,[(596,y),(633,y)],dash=[3,2])
        block(c,633,y-32,166,64,"같은 회차?\n같은 기동?\n유효 제안?",size=14.5)
        r.line(c,799,y,830,y)
    block(c,469,54,127,336,"기체 간\n선택 결과\n전달\n\n중앙 결정\n노드 없음",size=17)
    r.line(c,830,84,830,360)
    r.arrow(c,[(830,222),(852,222),(852,147),(883,147)])
    r.arrow(c,[(852,222),(852,343),(883,343)])
    t(c,870,108,"상호 확인됨",16,r.BLUE)
    block(c,883,121,297,84,"현재 실행 상태·변경 조건 확인\n충족 → 새 선택 확정·갱신",size=17)
    r.arrow(c,[(1031,205),(1031,230)])
    block(c,883,230,297,47,"별도 활성화 판단·명령 전달",fill="#F4F5F6",size=17)
    block(c,883,305,297,87,"누락·불일치·변경 조건 미충족\n이전 확정 선택이 있으면 유지",r.ORANGE_LIGHT,size=16.5)
    r.arrow(c,[(1180,163),(1199,163),(1199,344),(1180,344)],r.ORANGE)
    r.line(c,8,410,1199,410)
    t(c,8,439,"각 기체는 다른 4대의 유효한 제안에서 같은 선택 회차·후보 ID 배열·유효 마스크·실행 방식 표지를 확인한다.",17)
    t(c,8,466,"AD·cost·원시 궤적 해시의 바이트 일치가 아니라 선택한 기동의 일치를 확인한다.",17)
    t(c,8,494,"위 배열은 구조 예시다. 처리 순서이며, 합의 완료가 물리적 동시 실행이나 고정 지연을 뜻하지 않는다.",16,r.GRAY)


def export(stem,width,height,draw,required):
    r.W,r.H=width,height
    TEXTS.clear()
    pdf=OUT/(stem+".pdf")
    scale=WIDTH_MM*mm/width
    c=canvas.Canvas(str(pdf),pagesize=(width*scale,height*scale))
    c.setTitle(stem); c.setAuthor("PX4 collision-avoidance research")
    c.scale(scale,scale)
    draw(c); c.save()
    reader=PdfReader(pdf)
    assert len(reader.pages)==1
    text=reader.pages[0].extract_text()
    assert "\ufffd" not in text and "\x00" not in text
    for token in required:
        # Embedded Korean/symbol font runs may be separated during extraction.
        assert "".join(token.split()) in "".join(text.split()),(stem,token)
    for font in reader.pages[0]["/Resources"]["/Font"].values():
        font=font.get_object()
        if "NanumGothic" in str(font.get("/BaseFont","")) or "DejaVuSans" in str(font.get("/BaseFont","")):
            assert "/FontFile2" in font["/FontDescriptor"]
    png=pdf.with_suffix(".png")
    subprocess.run(["/usr/bin/pdftoppm","-singlefile","-r","600","-png",str(pdf),str(png.with_suffix(""))],check=True)
    preview=r.TMP/(stem+"_preview.png")
    with Image.open(png) as image:
        size=image.size
        image.thumbnail((2100,1300))
        image.save(preview)
    return {"pdf":str(pdf),"png":str(png),"preview":str(preview),"pixels":size,
            "width_mm":WIDTH_MM,"height_mm":height/width*WIDTH_MM}


def main():
    r.register(); OUT.mkdir(parents=True,exist_ok=True)
    data,items,pairs=r.load_data()
    outputs=[
        export("04_risk_budget_landscape",1180,558,lambda c:risk(c,data,items,pairs),
               ["PMR","U95","MASD","AD","단위 방향","통신 여유"]),
        export("05_risk_graph_landscape",1560,652,graph,
               ["⑤","⑥","−50°","−30°","+15°","행 ↓","열 →","기체 4","343","49","회피기동 조합으로 통합","AD 표 재사용"]),
        export("06_coordination_landscape",1210,510,coordination,
               ["⑦","기체 0","기체 4","6,0,5,3,1","중앙 결정","유효 마스크","별도 활성화"])]
    (r.TMP/"detail_insert_manifest.json").write_text(json.dumps({"outputs":outputs,
        "native_pair_checks":49,"runtime_modified":False,"existing_report_pdfs_modified":False},
        ensure_ascii=False,indent=2))
    print(json.dumps(outputs,ensure_ascii=False,indent=2))


if __name__=="__main__": main()
