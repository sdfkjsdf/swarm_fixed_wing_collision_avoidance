#!/usr/bin/env python3
"""Offline report authoring only. No ROS imports, hooks, or runtime mutation.

Reuse exported production C++ trajectories and the existing cone geometry.
All three final PDFs share the same text pages and figure pages.
"""
from pathlib import Path
import io
import json
import math
import re
import sys
import hashlib
import subprocess
import xml.sax.saxutils as sax

ROOT = Path(__file__).resolve().parents[1]
TMP = ROOT / "tmp/pdfs/report_20260909"
sys.path.insert(0, str(TMP / "deps"))
sys.path.insert(0, str(ROOT.parent / "trajectory_prediction_hils/analysis"))
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.mathtext import math_to_image
from matplotlib.patches import Ellipse
from mpl_toolkits.mplot3d import proj3d
from reportlab.pdfgen import canvas
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor
from reportlab.lib.styles import ParagraphStyle
from reportlab.platypus import Paragraph
from reportlab.lib.pagesizes import A4
from reportlab.graphics import renderPDF
from svglib.svglib import svg2rlg
from pypdf import PdfReader, PdfWriter
from fontTools.ttLib import TTFont as FontProbe
from plot_selected_trajectory_cone_html import (
    covariance_support_rings, terminal_display_cap)

OUT = ROOT / "output/pdf/auto_acas_method_20260909"
ASSETS = TMP / "assets"
W, H = A4
INK = "#18334B"
BLUE = "#234F78"
LIGHT = "#EFF5FA"
ORANGE = "#AC672B"
ORANGE_LIGHT = "#FBF2E9"
GRAY = "#586573"
RULE = "#CED6DF"
RED = "#B1473D"
# Shared report-only aircraft silhouette and identities, also used by flight plots.
AIRCRAFT_COLORS = ["#245780", "#C97723", "#398364", "#AC4F54", "#8063A4"]
AIRCRAFT_OUTLINE = [(0, 1), (.12, .18), (.84, -.21), (.84, -.36),
                    (.12, -.20), (.11, -.68), (.37, -.85), (.37, -.96),
                    (0, -.81), (-.37, -.96), (-.37, -.85), (-.11, -.68),
                    (-.12, -.20), (-.84, -.36), (-.84, -.21), (-.12, .18), (0, 1)]
REG = TMP / "NanumGothic-Regular.ttf"
BOLD = TMP / "NanumGothic-Bold.ttf"
KO = FontProperties(fname=str(REG))
BOUNDS = []
KO_GLYPHS = set()
SYMBOL_GLYPHS = set()


def register():
    global KO_GLYPHS, SYMBOL_GLYPHS
    for directory in (TMP, OUT, ASSETS):
        directory.mkdir(parents=True, exist_ok=True)
    pdfmetrics.registerFont(TTFont("Ko", str(REG)))
    pdfmetrics.registerFont(TTFont("KoBold", str(BOLD)))
    symbols=Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
    pdfmetrics.registerFont(TTFont("Symbols",str(symbols)))
    pdfmetrics.registerFont(TTFont("SymbolsBold",str(symbols.with_name("DejaVuSans-Bold.ttf"))))
    KO_GLYPHS=set(FontProbe(REG).getBestCmap())
    SYMBOL_GLYPHS=set(FontProbe(symbols).getBestCmap())
    plt.rcParams.update({"font.size": 11, "axes.spines.top": False,
                         "axes.spines.right": False, "svg.fonttype": "path",
                         "mathtext.fontset": "dejavusans",
                         "savefig.facecolor": "white"})


def runs(value,bold=False):
    result=[]
    for char in value:
        if char=="\n": name="Ko"
        elif ord(char) in KO_GLYPHS: name="Ko"
        elif ord(char) in SYMBOL_GLYPHS: name="Symbols"
        else: raise ValueError(f"Unsupported glyph {char!r} U+{ord(char):04X}")
        if bold: name+="Bold"
        if result and result[-1][0]==name: result[-1]=(name,result[-1][1]+char)
        else: result.append((name,char))
    return result


def rich(value,bold=False):
    return "".join(f'<font name="{font}">{sax.escape(s).replace(chr(10), "<br/>")}</font>'
                   for font,s in runs(value,bold))


def text(c, x, y, value, size=11, color=INK, bold=False, align="left"):
    c.setFillColor(HexColor(color))
    pieces=runs(value,bold)
    total=sum(pdfmetrics.stringWidth(s,font,size) for font,s in pieces)
    start=x-({"left":0,"center":.5,"right":1}[align])*total
    for font,s in pieces:
        c.setFont(font,size); c.drawString(start,H-y,s)
        start+=pdfmetrics.stringWidth(s,font,size)


def para(c, value, x, y, width, size=11, leading=17.5, color=INK, bold=False,
         bottom_padding=23):
    style = ParagraphStyle("report", fontName="KoBold" if bold else "Ko",
                           fontSize=size, leading=leading, wordWrap="CJK",
                           textColor=HexColor(color), splitLongWords=True)
    p = Paragraph(rich(value,bold), style)
    _, height = p.wrap(width, H)
    if y+height > H-bottom_padding:
        raise ValueError(f"Paragraph overflow: {y+height:.1f}, {value[:50]}")
    p.drawOn(c, x, H-y-height)
    BOUNDS.append({"kind": "paragraph", "top": y, "bottom": y+height,
                   "text": value[:45]})
    return y+height


def line(c, x1, y1, x2, y2, color=RULE, width=.8, dash=None):
    c.saveState()
    c.setStrokeColor(HexColor(color)); c.setLineWidth(width)
    if dash: c.setDash(dash)
    c.line(x1,H-y1,x2,H-y2)
    c.restoreState()


def arrow(c, points, color=GRAY, width=1.2, dash=None, both=False):
    for a,b in zip(points[:-1],points[1:]):
        line(c,*a,*b,color,width,dash)
    def head(a,b):
        angle=math.atan2(b[1]-a[1],b[0]-a[0]); length=6
        p=c.beginPath(); p.moveTo(b[0],H-b[1])
        for delta in (-.45,.45):
            p.lineTo(b[0]-length*math.cos(angle+delta),
                     H-(b[1]-length*math.sin(angle+delta)))
        p.close(); c.setFillColor(HexColor(color)); c.drawPath(p,fill=1,stroke=0)
    head(points[-2],points[-1])
    if both: head(points[1],points[0])


def rect(c,x,y,w,h,fill="#FFFFFF",stroke=RULE,radius=4):
    c.setFillColor(HexColor(fill)); c.setStrokeColor(HexColor(stroke))
    c.setLineWidth(.9)
    c.roundRect(x,H-y-h,w,h,radius,stroke=1,fill=1)


def box(c,x,y,w,h,label,number=None,fill=LIGHT,stroke=RULE,size=11):
    rect(c,x,y,w,h,fill,stroke)
    lines=label.split("\n")
    if number:
        text(c,x+10,y+18,number,12,BLUE,True)
        xpad=19
    else: xpad=0
    base=y+h/2-(len(lines)-1)*8+4
    for j,t in enumerate(lines):
        text(c,x+w/2+xpad/2,base+j*16,t,size,align="center")


def header(c,tag,title,subtitle=""):
    text(c,40,32,"분산형 고정익 충돌회피  /  궤적 공유와 기동 결정",9.5,GRAY)
    text(c,W-40,32,tag,9.5,GRAY,align="right")
    line(c,40,43,W-40,43)
    text(c,40,76,title,18,bold=True)
    if subtitle: para(c,subtitle,40,90,W-80,10.7,16,color=GRAY)


def equation(c, formula, x, y, size=16, max_width=510):
    # Convert math glyphs to vector paths; do not rely on viewer-installed TeX/fonts.
    buffer=io.BytesIO()
    math_to_image("$"+formula+"$",buffer,format="svg",
                  prop=FontProperties(size=size),color=INK)
    drawing=svg2rlg(io.BytesIO(buffer.getvalue()))
    if drawing.width > max_width:
        raise ValueError(f"Equation too wide ({drawing.width:.1f}>{max_width}): {formula}")
    renderPDF.draw(drawing,c,x,H-y-drawing.height)
    BOUNDS.append({"kind":"math","top":y,"bottom":y+drawing.height,
                   "width":drawing.width,"formula":formula})
    return drawing.height


def subhead(c,y,number,title):
    line(c,40,y-17,W-40,y-17)
    text(c,40,y,f"{number}  {title}",12.5,bold=True)


def caption(c,value):
    line(c,40,779,W-40,779)
    para(c,value,40,788,W-80,9.4,13.5,GRAY)


def new_page(name):
    path=TMP/(name+".pdf")
    return canvas.Canvas(str(path),pagesize=A4),path


def save_plot(fig,name):
    path=ASSETS/(name+".png")
    fig.savefig(path,dpi=330)
    fig.savefig(path.with_suffix(".svg"))
    plt.close(fig)
    return path


def image(c,path,x,y,w,h):
    c.drawImage(str(path),x,H-y-h,width=w,height=h,mask="auto")


def load_data():
    data=json.loads((TMP/"example.json").read_text())
    items={(v["aircraft"],v["candidate"]):v for v in data["trajectories"]}
    pairs={(v["a"],v["b"]):v for v in data["pairs"]}
    for (a,b),p in pairs.items():
        pa=np.array([s["p"] for s in items[0,a]["samples"]])
        pb=np.array([s["p"] for s in items[1,b]["samples"]])
        delta=pb-pa; delta[:,2]*=-1
        r=np.linalg.norm(delta,axis=1); k=int(np.argmin(r))
        cov=sum(np.array(items[i,c]["samples"][k]["P_ned"]).reshape(3,3)
                for i,c in ((0,a),(1,b)))
        n=delta[k]/r[k]; u=np.sqrt(data["chi2"]*(n@cov@n))
        assert abs(k*data["dt"]-p["t_pmr"])<1e-8
        assert abs(r[k]-p["pmr"])<1e-7 and abs(u-p["u95"])<1e-7
        assert abs(p["pmr"]-p["masd"]-p["ad"])<1e-8
    return data,items,pairs


def path_plot(item,name,with_raw=True,width=4.05,height=4.15):
    pa=np.array([s["p"] for s in item["samples"]])
    raw=np.array([s["raw_p"] for s in item["samples"]])
    keys=np.array(item["key_positions_ned"])
    velocities=np.array(item["key_velocities_ned"])
    fig,ax=plt.subplots(figsize=(width,height))
    fig.subplots_adjust(left=.23,right=.97,bottom=.20,top=.91)
    if with_raw:
        ax.plot(raw[:,1],raw[:,0],"o",color="#B6C4D1",ms=2.9)
        ax.plot(raw[:,1],raw[:,0],color=BLUE,lw=1.8)
    else:
        ax.plot(raw[:,1],raw[:,0],color="#B6C4D1",lw=1,ls=":")
        ax.plot(pa[:,1],pa[:,0],color=BLUE,lw=2)
    ax.scatter(keys[:,1],keys[:,0],color=ORANGE,s=32,zorder=5)
    for k in range(4):
        ax.annotate(f"{1.5*k:g} s",(keys[k,1],keys[k,0]),
                    xytext=(8,-15) if k==3 else (7,-4 if k==0 else 4),
                    textcoords="offset points",fontsize=11)
    for k,v in ((0,velocities[0]),(3,velocities[1])):
        unit=v[[1,0]]/np.linalg.norm(v[:2]); p=keys[k,[1,0]]
        ax.annotate("",p+unit*12,p,
                    arrowprops={"arrowstyle":"-|>","color":ORANGE,"lw":1.3})
    ax.set(xlabel="East [m]",ylabel="North [m]",xlim=(-7,64),ylim=(-8,98))
    ax.set_aspect("equal"); ax.grid(alpha=.18)
    return save_plot(fig,name)


def cone_plot(item):
    pn=np.array([s["p"] for s in item["samples"]]); pn[:,2]*=-1
    cov=np.array([s["P_ned"] for s in item["samples"]]).reshape(-1,3,3)
    centers,rings,cplot,tangents,normals=covariance_support_rings(pn,cov,37)
    cap=terminal_display_cap(centers[-1],cplot[-1],tangents[-1].copy(),rings[-1],normals[-1])
    origin=centers[0].copy(); centers-=origin; rings-=origin; cap-=origin
    fig=plt.figure(figsize=(4.05,4.15)); ax=fig.add_subplot(projection="3d")
    fig.subplots_adjust(left=.0,right=.91,bottom=.18,top=.89)
    for surf,col in ((rings,"#528AAF"),(cap,ORANGE)):
        ax.plot_surface(*np.moveaxis(surf,-1,0),color=col,alpha=.1,shade=False,linewidth=0)
        for k in range(0,len(surf),4): ax.plot(*surf[k].T,color=col,lw=.55,alpha=.8)
        for k in range(0,surf.shape[1]-1,4): ax.plot(*surf[:,k].T,color=col,lw=.55,alpha=.8)
    ax.plot(*centers.T,color=BLUE,lw=2.2)
    ax.plot(*rings[-1].T,color=ORANGE,lw=.9)
    allp=np.concatenate((rings.reshape(-1,3),cap.reshape(-1,3)))
    span=np.ptp(allp,axis=0); ax.set_box_aspect(span*[1,1,3])
    ax.view_init(elev=24,azim=-48)
    ax.set_xlabel("East [m]",labelpad=6); ax.set_ylabel("North [m]",labelpad=7)
    ax.set_zlabel("Height [m]",labelpad=7)
    ax.tick_params(labelsize=10,pad=0)
    ax.set_xticks([0,20,40]); ax.set_yticks([0,40,80]); ax.set_zticks([-4,0,4])
    for axis in (ax.xaxis,ax.yaxis,ax.zaxis):
        axis.set_pane_color((1,1,1,0)); axis._axinfo["grid"]["color"]=(.7,.7,.7,.25)
    fig.canvas.draw()
    for label,point,labelpos in (("평균 궤적",centers[0],(.13,.69)),
                                 ("불확실성",rings[24,0],(.22,.89)),
                                 ("끝단 cap",cap[6,0],(.74,.85))):
        x,y,_=proj3d.proj_transform(*point,ax.get_proj())
        ax.annotate(label,(x,y),xytext=labelpos,textcoords="figure fraction",
                    fontproperties=KO,fontsize=11,ha="center",
                    arrowprops={"arrowstyle":"-|>","lw":.8,"color":GRAY},
                    annotation_clip=False)
    return save_plot(fig,"g2_cone")


def risk_plots(data,items,pairs,font_scale=1.0,prefix="g3"):
    pair=pairs[5,5]; k=int(round(pair["t_pmr"]/.1))
    paths=[np.array([s["p"] for s in items[a,5]["samples"]]) for a in (0,1)]
    fig,ax=plt.subplots(figsize=(3.55,3.25))
    fig.subplots_adjust(left=.23,right=.97,bottom=.23,top=.87)
    for a,(path,color) in enumerate(zip(paths,(BLUE,ORANGE))):
        ax.plot(path[:,1],path[:,0],color=color,lw=1.8,label=f"Aircraft {a}")
        ax.scatter(*path[k,[1,0]],color=color,s=26,zorder=5)
        cov=np.array(items[a,5]["samples"][k]["P_ned"]).reshape(3,3)[np.ix_([1,0],[1,0])]
        eig,vec=np.linalg.eigh(cov); order=np.argsort(eig)[::-1]; eig=eig[order]; vec=vec[:,order]
        angle=np.degrees(np.arctan2(vec[1,0],vec[0,0]))
        ax.add_patch(Ellipse(path[k,[1,0]],*(2*np.sqrt(data["chi2"]*eig)),angle=angle,
                            facecolor=color,alpha=.14,edgecolor=color,lw=.8))
    ax.plot([p[k,1] for p in paths],[p[k,0] for p in paths],color=INK,ls="--",lw=1)
    ax.annotate("PMR",np.mean([p[k,[1,0]] for p in paths],axis=0),
                xytext=(32,13),textcoords="offset points",fontsize=11*font_scale,
                arrowprops={"arrowstyle":"->","lw":.8})
    ax.set(xlabel="East [m]",ylabel="North [m]")
    ax.xaxis.label.set_size(11*font_scale); ax.yaxis.label.set_size(11*font_scale)
    ax.tick_params(labelsize=10*font_scale)
    ax.set_aspect("equal",adjustable="datalim"); ax.grid(alpha=.18)
    ax.legend(loc="upper center",bbox_to_anchor=(.5,1.22),ncol=2,frameon=False,
              fontsize=10*font_scale,columnspacing=.8)
    left=save_plot(fig,prefix+"_geometry")
    fig,ax=plt.subplots(figsize=(3.55,3.25))
    fig.subplots_adjust(left=.23,right=.97,bottom=.23,top=.87)
    ranges=np.linalg.norm(paths[1]-paths[0],axis=1)
    ax.plot(np.arange(46)*.1,ranges,color=BLUE,lw=1.8)
    ax.axvline(pair["t_pmr"],color=GRAY,ls=":",lw=.8)
    ax.plot(pair["t_pmr"],pair["pmr"],"o",color=ORANGE,ms=5)
    ax.annotate(f"{pair['t_pmr']:.1f} s / {pair['pmr']:.2f} m",
                (pair["t_pmr"],pair["pmr"]),xytext=(-100,43),
                textcoords="offset points",fontsize=11*font_scale,
                arrowprops={"arrowstyle":"->","lw":.8})
    ax.set(xlabel="Prediction time [s]",ylabel="3D range [m]",xlim=(0,4.5),ylim=(0,130))
    ax.xaxis.label.set_size(11*font_scale); ax.yaxis.label.set_size(11*font_scale)
    ax.tick_params(labelsize=10*font_scale)
    ax.grid(alpha=.18)
    return left,save_plot(fig,prefix+"_range")


def g0():
    c,path=new_page("G0")
    header(c,"전체도 G0","궤적 공유에서 분산 기동 결정까지",
           "자기 정보와 상대 정보를 같은 시각으로 맞춘 뒤, 각 기체가 독립적으로 계산한다.")
    xs=[40,220,400]; width=155
    box(c,40,140,width,54,"자기 PX4 상태\n초기 공분산")
    box(c,220,140,width,54,"후보 기동별\n평균 궤적·공분산 예측",size=10.5)
    box(c,400,140,width,54,"압축·공유","①")
    arrow(c,[(195,167),(220,167)]); arrow(c,[(375,167),(400,167)])
    arrow(c,[(477,194),(477,211)],dash=[3,2])
    text(c,477,228,"다른 기체로 전송",10.5,GRAY,align="center")
    box(c,40,269,width,58,"상대가 보낸\n압축 궤적 정보")
    box(c,220,269,width,58,"궤적·불확실성\n복원","②")
    box(c,400,269,width,58,"공통시각\n정렬","③")
    arrow(c,[(195,298),(220,298)],dash=[3,2]); arrow(c,[(375,298),(400,298)])
    arrow(c,[(297,194),(297,245),(450,245),(450,269)])
    text(c,334,238,"자기 예측정보",10,GRAY,align="center")
    line(c,40,375,555,375)
    text(c,220,402,"위험 평가와 기동 결정",13,bold=True)
    arrow(c,[(477,327),(477,352),(116,352),(116,438)])
    box(c,40,438,width,67,"불확실성을 포함한\n충돌 위험 평가","④")
    box(c,220,438,width,67,"위험 그룹\n구성","⑤",ORANGE_LIGHT,ORANGE)
    box(c,400,438,width,67,"그룹별\n조합 평가","⑥",ORANGE_LIGHT,ORANGE)
    arrow(c,[(195,472),(220,472)]); arrow(c,[(375,472),(400,472)])
    arrow(c,[(112,505),(112,545),(437,545),(437,505)],BLUE)
    text(c,260,540,"계산한 AD 표 재사용",11,BLUE,align="center")
    text(c,260,568,"주황 테두리: 본 연구의 위험 그룹·계산 재사용 설계",10,GRAY,align="center")
    box(c,40,621,width,66,"다른 기체의\n선택 제안")
    box(c,220,621,335,66,"선택 결과 공유·상호 확인","⑦")
    arrow(c,[(195,655),(220,655)],dash=[3,2],both=True)
    arrow(c,[(515,505),(574,505),(574,607),(480,607),(480,621)])
    box(c,220,715,width,45,"확인된 기동 조합")
    box(c,400,715,width,45,"별도 활성화·명령 전달",fill="#F4F5F6",size=10.5)
    arrow(c,[(297,687),(297,715)]); arrow(c,[(375,737),(400,737)])
    caption(c,"①–⑦은 본문과 같은 번호다. Auto ACAS Figure 3의 정보 합류 구조를 참고해 현재 구현에 맞게 재구성하였다.")
    c.save(); return path


def g1(item):
    c,path=new_page("G1")
    header(c,"상세 그림 G1 · 본문 ①","① 핵심 궤적 정보의 압축·공유",
           "후보 하나의 평균 경로에서 네 위치와 양 끝 속도를 추출한다.")
    image(c,path_plot(item,"g1_path"),40,138,292,299)
    text(c,185,134,"평균 궤적과 핵심 표본",12,bold=True,align="center")
    box(c,365,176,190,80,"평균 궤적 정보\n위치 4개 + 속도 2개",fill=ORANGE_LIGHT,stroke=ORANGE,size=12)
    box(c,365,277,190,133,"함께 전달하는 정보\n초기 상태·공분산\n후보 ID·제어입력\n기준시각·선택 회차",size=11.5)
    arrow(c,[(310,216),(365,216)],ORANGE)
    text(c,339,205,"추출",10.5,ORANGE,align="center")
    para(c,"속도 화살표는 경로의 끝점 진행 방향을 나타낸다.",50,450,500,11,17)
    subhead(c,499,"1","공유할 평균 궤적 정보")
    equation(c,r"t_\ell=1.5\ell\;\mathrm{s},\quad\ell=0,1,2,3,\quad T=4.5\;\mathrm{s}",48,515,17)
    equation(c,r"\mathcal{D}_{\mathrm{mean}}=(\mathbf{p}_0,\mathbf{p}_1,\mathbf{p}_2,\mathbf{p}_3,\mathbf{v}_0,\mathbf{v}_3)",48,558,18)
    y=605
    for s in ("tℓ: 핵심 위치의 예측 시각   /   T: 전체 예측 길이",
              "pℓ: 각 시각의 3차원 위치   /   v₀, v₃: 시작·끝의 3차원 속도",
              "Dmean: 전체 패킷 중 평균 경로를 표현하는 부분"):
        y=para(c,s,48,y,505,11.3,18)+8
    para(c,"초기 상태·공분산·후보·시각 정보는 평균 경로 정보와 구분해 함께 전달한다.",48,716,505,11.5,18,bold=True)
    caption(c,"기존 오프라인 예제의 +30° 후보. 네 위치만으로 전체 통신 패킷을 나타내는 그림은 아니다.")
    c.save(); return path


def g2(item):
    c,path=new_page("G2")
    header(c,"상세 그림 G2 · 본문 ②","② 평균 궤적과 불확실성 복원",
           "위치·속도로 경로를 복원하고, 초기 공분산과 예측모델로 불확실성을 전파한다.")
    text(c,174,137,"3D 불확실성 영역",12,bold=True,align="center")
    text(c,442,137,"수평 궤적 복원",12,bold=True,align="center")
    image(c,cone_plot(item),28,149,291,298)
    image(c,path_plot(item,"g2_reconstruction",False,3.12,4.15),330,149,225,298)
    subhead(c,477,"1","세 구간의 cubic spline으로 평균 경로 복원")
    equation(c,r"\hat{\mathbf{p}}(s)=\mathbf{p}_\ell+\mathbf{b}_\ell\zeta+\mathbf{c}_\ell\zeta^2+\mathbf{d}_\ell\zeta^3",48,490,16)
    equation(c,r"\zeta=s-t_\ell,\quad\ell=0,1,2;\qquad\dot{\hat{\mathbf{p}}}(0)=\mathbf{v}_0,\quad\dot{\hat{\mathbf{p}}}(T)=\mathbf{v}_3",48,524,14.5)
    para(c,"s: 궤적 시작 기준 시간 / tℓ: 구간 시작 시각 / ζ: 구간 내 경과시간\np̂: 복원 평균 위치 / pℓ: 수신 위치 / bℓ, cℓ, dℓ: 구간 계수\nv₀, v₃: 양 끝 속도 / T: 4.5 s / ℓ: 구간 인덱스",48,564,505,10.8,16.3)
    subhead(c,641,"2","복원 평균 상태를 따라 공분산 전파")
    equation(c,r"P_{k+1}=A_kP_kA_k^T+Q_c\Delta t",48,654,17)
    equation(c,r"A_k=\left.\frac{\partial F_{\Delta t}(x,u)}{\partial x}\right|_{x=\hat{x}_k}",335,650,15,max_width=220)
    para(c,"Pₖ: 상태 오차 공분산 / Aₖ: RK4 전이함수의 수치 Jacobian\nQ_c: 과정잡음 공분산 밀도 / Δt: 0.1 s 전파 간격 / k: 표본 인덱스\nx̂ₖ: 복원 평균 상태 / x: 예측 상태 / u: 후보 입력 / F: 한 스텝 예측 함수",48,706,505,10.8,16.5)
    caption(c,"위치·속도는 spline으로 복원하며 롤은 예측모델로 전파한다. 3D는 높이 축을 수평 대비 3배 강조해 표시했다.")
    c.save(); return path


def g3(data,items,pairs):
    c,path=new_page("G3"); pair=pairs[5,5]
    header(c,"상세 그림 G3 · 본문 ④","④ 필요한 안전거리를 차감한 여유",
           "같은 미래 시각의 평균 거리에서 기체 크기·요구 분리거리·불확실성을 차감한다.")
    left,right=risk_plots(data,items,pairs)
    image(c,left,35,124,257,224); image(c,right,303,124,257,224)
    text(c,40,361,"PMR 시각의 거리 예산",11.5,bold=True)
    scale=480/25; xx=50; yy=391
    for value,col in ((data["size"],"#A8B5C0"),(data["dsd"],"#87A7C4"),(pair["u95"],"#DFC4A9")):
        rect(c,xx,yy,value*scale,18,col,col,0); xx+=value*scale
    px=50+pair["pmr"]*scale
    arrow(c,[(px,378),(px,391)],INK)
    text(c,px,376,f"PMR {pair['pmr']:.2f} m",10.3,align="center")
    text(c,550,379,f"MASD {pair['masd']:.2f} m",10.5,align="right")
    text(c,50,429,f"크기 1.50 m + DSD 10 m + U95 {pair['u95']:.2f} m + Bcomm 0 m",10.7)
    text(c,550,453,f"AD = {pair['ad']:.2f} m  ·  예측 안전 여유 부족",11.5,RED,True,align="right")
    subhead(c,487,"1","같은 시각의 평균 거리에서 PMR 탐색")
    equation(c,r"R_{ij}(\tau)=\|\hat{\mathbf{p}}_j(\tau)-\hat{\mathbf{p}}_i(\tau)\|,\quad\mathrm{PMR}=\min_{\tau\in\mathcal{T}_{ij}}R_{ij}(\tau)",48,501,15.5)
    para(c,"p̂ᵢ, p̂ⱼ: 공통시각으로 정렬한 두 기체의 3D 평균 위치\nτ: 평가 이후 미래 시간 / Tᵢⱼ: 유효한 0.1 s 간격 평가 시각 집합",48,534,505,11,16)
    subhead(c,590,"2","PMR 시각의 상대 위치 불확실성")
    equation(c,r"\Sigma_{\mathrm{rel}}=\Sigma_{p,i}+\Sigma_{p,j},\quad U_{95}=\sqrt{q_{95}\,\mathbf{n}^T\Sigma_{\mathrm{rel}}\mathbf{n}}",48,603,16)
    para(c,"Σp: 위치 공분산 / Σrel: 두 기체의 위치 공분산 합\nn: 평균 위치 사이의 단위 방향 / q95: 7.8147 / U95: 거리 여유",48,637,505,11,16)
    subhead(c,689,"3","필요 안전거리 MASD와 남는 여유 AD")
    equation(c,r"\mathrm{MASD}=b_i+b_j+\mathrm{DSD}+U_{95}+B_{\mathrm{comm}}",48,701,15.5)
    equation(c,r"\mathrm{AD}=\mathrm{PMR}-\mathrm{MASD}",354,742,13.5,max_width=205)
    para(c,"bᵢ, bⱼ: 각 기체 반익폭 / DSD: 요구 분리거리\nBcomm: 설정된 추가 통신 여유",48,737,297,11,16)
    caption(c,"두 +30° 후보의 오프라인 예제. 공분산 여유는 PMR 시각에서 계산하며, Cone 표면 사이 최단거리를 구하는 방식이 아니다.")
    c.save(); return path


def node(c,x,y,label):
    c.setFillColor(HexColor("#FFFFFF")); c.setStrokeColor(HexColor(BLUE))
    c.circle(x,H-y,16,stroke=1,fill=1); text(c,x,y+4,label,12,bold=True,align="center")


def g4():
    c,path=new_page("G4")
    header(c,"상세 그림 G4 · 본문 ⑤·⑥","⑤·⑥ 위험 그룹 구성과 계산 재사용",
           "기체 쌍별 AD 표를 먼저 계산하고, 같은 입력 회차의 그룹 탐색·최종 확인에 재사용한다.")
    text(c,40,145,"기체 쌍별 7×7 후보 평가",12.5,bold=True)
    text(c,349,145,"⑤ 위험 관계와 연결 그룹",12.5,bold=True)
    x,y,cell=77,190,21
    for row in range(7):
        text(c,x-15,y+row*cell+14,str(row),10.5,align="center")
        text(c,x+row*cell+10,y-8,str(row),10.5,align="center")
        for col in range(7):
            unsafe=(row,col) in ((1,4),(2,5),(3,4),(4,2))
            rect(c,x+col*cell,y+row*cell,cell,cell,
                 "#F0C8B4" if unsafe else "#EDF3F8","#D3DCE5",0)
            text(c,x+col*cell+10,y+row*cell+14,"−" if unsafe else "+",10.5,align="center")
    text(c,151,365,"행: 기체 0 후보 / 열: 기체 1 후보",10.2,align="center")
    text(c,150,170,"후보 ID",10.5,GRAY,align="center")
    arrow(c,[(241,251),(308,251)],ORANGE)
    para(c,"최소 AD가\n기준 미만",246,204,69,10.5,15)
    rect(c,330,185,224,100,LIGHT,RULE,10)
    line(c,364,232,442,213,BLUE,1.3); line(c,442,213,516,249,BLUE,1.3)
    for xx,yy,s in ((364,232,"0"),(442,213,"1"),(516,249,"2")): node(c,xx,yy,s)
    rect(c,361,309,164,62,ORANGE_LIGHT,RULE,10)
    line(c,396,340,491,340,BLUE,1.3); node(c,396,340,"3"); node(c,491,340,"4")
    text(c,442,298,"그룹 A: 0·1·2",11,align="center")
    text(c,442,390,"그룹 B: 3·4",11,align="center")
    line(c,40,418,555,418)
    text(c,40,444,"⑥ 그룹별 조합 비교",12.5,bold=True)
    text(c,550,444,"저장한 AD 표 재사용",11,BLUE,align="right")
    box(c,40,473,245,81,"그룹 A: 3대\n7³ = 343개 조합",fill=LIGHT,size=12)
    box(c,310,473,245,81,"그룹 B: 2대\n7² = 49개 조합",fill=ORANGE_LIGHT,size=12)
    arrow(c,[(152,370),(152,458),(164,458),(164,473)],BLUE)
    arrow(c,[(152,458),(433,458),(433,473)],BLUE)
    arrow(c,[(164,554),(164,574),(299,574),(299,590)])
    arrow(c,[(433,554),(433,574),(299,574)])
    box(c,128,590,344,43,"그룹별 결과를 전체 후보 배열로 조립",size=11.5)
    arrow(c,[(299,633),(299,648)])
    box(c,128,648,344,45,"tuple 유효성 + 그룹 간 pair 안전 확인",size=11.2)
    arrow(c,[(152,458),(24,458),(24,670),(128,670)],BLUE,dash=[3,2])
    text(c,82,635,"AD 표",10.5,BLUE,align="center")
    arrow(c,[(299,693),(299,701),(206,701),(206,713)])
    arrow(c,[(299,701),(434,701),(434,713)])
    box(c,128,713,161,27,"통과 → ⑦에 제안",size=10.8)
    box(c,310,713,245,27,"무효·그룹 간 위험 → 새 제안 제외",fill=ORANGE_LIGHT,size=10.5)
    para(c,"안전 조합: AD 역수 합 최소 / 없음: 최악 AD 최대 (예측 안전 미충족)\n최종 확인 통과와 전체 예측 안전 충족은 별도로 구분한다.",40,746,515,11,15)
    caption(c,"예시: pair 평가 10×49=490개, 조합 비교 16,807→392개. 두 계산의 비용은 다르며, 완전 연결이면 7⁵를 비교한다.")
    c.save(); return path


def g5():
    c,path=new_page("G5")
    header(c,"상세 그림 G5 · 본문 ⑦","⑦ 독립적으로 선택하고 서로 확인",
           "각 기체는 다른 4대의 제안을 확인한다. 확인 대상은 같은 회차의 같은 기동 조합이다.")
    width=95; xs=[40+i*105 for i in range(5)]
    for i,x in enumerate(xs):
        text(c,x+width/2,143,f"기체 {i}",12.5,bold=True,align="center")
        box(c,x,163,width,58,"후보 조합\n독립 평가",size=11.2)
        arrow(c,[(x+width/2,221),(x+width/2,247)])
        box(c,x,247,width,56,"제안 ID 배열\n6,0,5,3,1",size=10.8)
        arrow(c,[(x+width/2,303),(x+width/2,336)],dash=[3,2])
    box(c,40,336,515,50,"기체 간 선택 결과 전달  ·  중앙 결정 노드 없음",size=12)
    for x in xs:
        arrow(c,[(x+width/2,386),(x+width/2,446)],dash=[3,2])
        box(c,x,446,width,65,"같은 회차?\n같은 기동?\n유효 제안?",size=10.8)
        line(c,x+width/2,511,x+width/2,536)
    rect(c,78,403,439,25,"#FFFFFF","#FFFFFF",0)
    text(c,297,420,"후보 ID 배열 · 유효 마스크 · 실행 방식 표지 확인",11,align="center")
    line(c,87,536,507,536)
    arrow(c,[(297,536),(297,561),(165,561),(165,583)])
    arrow(c,[(297,561),(433,561),(433,583)])
    text(c,165,576,"확인됨",11,BLUE,align="center")
    text(c,433,576,"누락·불일치",11,ORANGE,align="center")
    box(c,40,583,245,78,"현재 실행 상태·변경 조건 확인\n충족 → 새 선택 확정·갱신",size=11.4)
    box(c,310,583,245,78,"누락·불일치·변경 조건 미충족\n이전 확정 선택이 있으면 유지",fill=ORANGE_LIGHT,size=11.2)
    arrow(c,[(285,621),(310,621)],ORANGE)
    arrow(c,[(163,661),(163,687)])
    box(c,40,687,245,43,"별도 활성화 판단·명령 전달",fill="#F4F5F6",size=11)
    para(c,"AD·cost·원시 궤적 해시의 바이트 일치가 아니라 선택한 기동을 확인한다.",40,752,515,10.8,16)
    caption(c,"배열은 일치 확인을 위한 구조 예시다. 아래쪽은 처리 순서이며, 합의 완료가 물리적 동시 실행이나 고정 지연 시간을 뜻하지 않는다.")
    c.save(); return path


def e1(c,y):
    subhead(c,y+17,"수식","위치와 위치 공분산에 같은 시간 이동 적용")
    y+=38
    for formula in (r"\delta_i=t_{\mathrm{eval}}-t_{\mathrm{src},i}",
                    r"\hat{\mathbf{p}}^{\mathrm{eval}}_i(\tau)=\mathcal{I}_{p,i}(\delta_i+\tau)",
                    r"\Sigma^{\mathrm{eval}}_{p,i}(\tau)=\mathcal{I}_{\Sigma,i}(\delta_i+\tau)",
                    r"0\leq\tau\leq T_{\mathrm{common}},\quad T_{\mathrm{common}}=\min_i(T-\delta_i)"):
        equation(c,formula,52,y,16); y+=38
    terms=("tsrc,i: 궤적 초기 상태의 기준시각 / teval: 공통 평가시각",
           "δi: 기준시각부터 경과한 시간 / τ: 평가 이후 미래 시간",
           "Ip,i · IΣ,i: 복원 위치·위치 공분산 표본의 시간 보간 함수",
           "p̂eval · Σeval: 정렬된 평균 위치·위치 공분산 / i: 비교 기체",
           "T: 4.5 s 예측 길이 / Tcommon: 비교 기체에 공통으로 남은 길이")
    for term in terms: y=para(c,term,52,y,W-104,10.8,16.5)+5
    return y+18


def body_pages():
    source=(ROOT/"docs/REPORT_TEXT_20260909.md").read_text()
    chunks=re.split(r"<!-- page: (T\d) -->",source)
    pages={}
    for key,body in zip(chunks[1::2],chunks[2::2]):
        c,path=new_page(key)
        header(c,f"본문 {key[1]}","분산형 고정익 충돌회피" if key=="T1" else "궤적 공유와 위험 그룹 기반 기동 결정")
        y=108
        for block in re.split(r"\n\s*\n",body.strip()):
            block=block.strip()
            if block.startswith("<!-- equations:"):
                y=e1(c,y+6); continue
            if block.startswith("#### "):
                y+=10; text(c,40,y+12,block[5:],12.5,bold=True); y+=30
            elif block.startswith("### "):
                y+=7; text(c,40,y+13,block[4:],14,bold=True); y+=34
            else:
                is_ref=block.startswith("[")
                y=para(c,block,40,y,W-80,10.5 if is_ref else 11.1,
                       16 if is_ref else 18.0)+11
        if y>H-40: raise ValueError(f"Text page {key} is too long: {y}")
        pages[key]=path; c.save()
    return pages


def assemble(paths,filename,title):
    writer=PdfWriter()
    expected=[]
    for index,path in enumerate(paths):
        page=PdfReader(path).pages[0]
        expected.append(page.extract_text())
        overlay=io.BytesIO(); c=canvas.Canvas(overlay,pagesize=A4)
        text(c,40,H-18,title,9,GRAY)
        text(c,W-40,H-18,f"{index+1} / {len(paths)}",9,GRAY,align="right")
        c.save(); overlay.seek(0)
        page.merge_page(PdfReader(overlay).pages[0]); writer.add_page(page)
    writer.add_metadata({"/Title":title,"/Author":"PX4 collision-avoidance research",
                         "/Subject":"Numbered method explanation; offline figures",
                         "/Lang":"ko-KR"})
    path=OUT/filename
    with path.open("wb") as f: writer.write(f)
    reopened=PdfReader(path)
    assert len(reopened.pages)==len(paths)
    for page,source_text in zip(reopened.pages,expected):
        exported=page.extract_text()
        assert exported.startswith(source_text), "Merged page changed source text"
        assert "\ufffd" not in exported and "\x00" not in exported
        for font in page["/Resources"]["/Font"].values():
            font=font.get_object()
            if "NanumGothic" in str(font.get("/BaseFont","")) or "DejaVuSans" in str(font.get("/BaseFont","")):
                assert "/FontFile2" in font["/FontDescriptor"], "Font not embedded"
    return path


def main():
    register()
    data,items,pairs=load_data()
    figures=[g0(),g1(items[0,5]),g2(items[0,5]),g3(data,items,pairs),g4(),g5()]
    body=body_pages()
    outputs=[assemble(list(body.values()),"01_text.pdf","본문 · 궤적 공유와 분산 기동 결정"),
             assemble(figures,"02_figures.pdf","그림 모음 · 궤적 공유와 분산 기동 결정"),
             assemble([figures[0],body["T1"],figures[1],figures[2],body["T2"],
                       body["T3"],figures[3],figures[4],body["T4"],figures[5]],
                      "03_combined.pdf","통합본 · 궤적 공유와 분산 기동 결정")]
    manifest={"outputs":[{"path":str(p),"pages":len(PdfReader(p).pages),
                           "bytes":p.stat().st_size} for p in outputs],
              "native_pair_checks":49,"example_pair":pairs[5,5],
              "data_sha256":hashlib.sha256((TMP/"example.json").read_bytes()).hexdigest(),
              "text_sha256":hashlib.sha256((ROOT/"docs/REPORT_TEXT_20260909.md").read_bytes()).hexdigest(),
              "layout_bounds":BOUNDS,"runtime_modified_by_builder":False,
              "verification":{"source_page_text_preserved":True,
                              "no_replacement_glyphs_in_pdf_text":True,
                              "korean_and_symbol_fonts_embedded":True}}
    (TMP/"manifest.json").write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    print(json.dumps({"outputs":manifest["outputs"],"native_pair_checks":49},ensure_ascii=False,indent=2))


if __name__=="__main__": main()
