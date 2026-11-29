#!/usr/bin/env python3
"""Export only the existing overview as a title-free report insertion asset.

Offline drawing: no ROS callbacks, simulation, predictor changes or PDF rewriting.
The three previously delivered report PDFs remain untouched.
"""
import json
import subprocess

import build_method_report_pdf as report
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfgen import canvas
from pypdf import PdfReader
from PIL import Image


OUT = report.ROOT / "output/pdf/auto_acas_method_20260909/insert_figures"
PAGE_W, PAGE_H = 1120, 367
EXPORT_WIDTH_MM = 270
EXPORT_WIDTH = EXPORT_WIDTH_MM * mm
SCALE = EXPORT_WIDTH / PAGE_W
BLOCKS = []


def block(c, x, y, w, h, label, number=None, research=False, output=False):
    fill = report.ORANGE_LIGHT if research else ("#F4F5F6" if output else report.LIGHT)
    stroke = report.ORANGE if research else "#AFBFCD"
    report.rect(c, x, y, w, h, fill, stroke, 4)
    if number:
        report.text(c, x+10, y+20, number, 16.5, report.BLUE, True)
    rows = label.split("\n")
    fontsize = 17.2
    base = y+h/2-(len(rows)-1)*10+5+(5 if number else 0)
    for j, row in enumerate(rows):
        width = sum(pdfmetrics.stringWidth(s, f, fontsize) for f, s in report.runs(row))
        assert width <= w-20, (label, width, w)
        report.text(c, x+w/2, base+j*20, row, fontsize, align="center")
    assert 0 <= x and x+w <= PAGE_W and 0 <= y and y+h <= PAGE_H
    BLOCKS.append(label)


def draw(c):
    arrow = report.arrow
    text = report.text
    # Upper lane: ownship state -> prediction -> compressed transmission.
    block(c, 8, 8, 158, 70, "자기 PX4 상태\n초기 공분산")
    block(c, 192, 8, 176, 70, "후보 기동별\n평균 궤적·공분산\n예측")
    block(c, 394, 8, 158, 70, "압축·공유", "①")
    arrow(c, [(166,43),(192,43)])
    arrow(c, [(368,43),(394,43)])
    arrow(c, [(552,43),(603,43)], dash=[3,2])
    text(c, 616, 49, "다른 기체로 전송", 16, report.GRAY)

    # Main horizontal lane: received information -> time alignment -> risk/search.
    block(c, 8, 116, 158, 80, "상대가 보낸\n압축 궤적 정보")
    block(c, 192, 116, 176, 80, "궤적·불확실성\n복원", "②")
    block(c, 394, 116, 158, 80, "공통시각\n정렬", "③")
    arrow(c, [(166,156),(192,156)], dash=[3,2])
    arrow(c, [(368,156),(394,156)])
    arrow(c, [(280,78),(280,102),(428,102),(428,116)])
    text(c, 351, 96, "자기 예측정보", 14.8, report.GRAY, align="center")
    block(c, 586, 116, 168, 80, "불확실성을 포함한\n충돌 위험 평가", "④")
    block(c, 788, 116, 146, 80, "위험 그룹\n구성", "⑤", research=True)
    block(c, 960, 116, 152, 80, "그룹별\n조합 평가", "⑥", research=True)
    arrow(c, [(552,156),(586,156)])
    arrow(c, [(754,156),(788,156)])
    arrow(c, [(934,156),(960,156)])

    # The cache reference and selection-result route are kept on separate lanes.
    arrow(c, [(650,196),(650,231),(988,231),(988,196)], report.BLUE)
    text(c, 819, 222, "계산한 AD 표 재사용", 16, report.BLUE, align="center")
    arrow(c, [(1060,196),(1060,261),(670,261),(670,285)])

    # Lower lane: peer awareness -> qualified tuple -> separate activation/output.
    block(c, 394, 285, 158, 72, "다른 기체의\n선택 제안")
    block(c, 586, 285, 168, 72, "선택 결과\n공유·상호 확인", "⑦")
    arrow(c, [(552,321),(586,321)], dash=[3,2], both=True)
    block(c, 788, 285, 146, 72, "확인된\n기동 조합")
    block(c, 960, 285, 152, 72, "별도 활성화·\n명령 전달", output=True)
    arrow(c, [(754,321),(788,321)])
    arrow(c, [(934,321),(960,321)])
    text(c, 8, 312, "주황 테두리: 본 연구의 설계", 15.5, report.GRAY)
    text(c, 8, 336, "위험 그룹 구성·계산 재사용", 15.5, report.GRAY)


def main():
    report.register()
    report.W, report.H = PAGE_W, PAGE_H
    OUT.mkdir(parents=True, exist_ok=True)
    pdf = OUT / "01_overview_landscape.pdf"
    c = canvas.Canvas(str(pdf), pagesize=(EXPORT_WIDTH, PAGE_H*SCALE))
    c.setTitle("전체 블록다이어그램 - 가로형 보고서 삽입용")
    c.setAuthor("PX4 collision-avoidance research")
    c.scale(SCALE, SCALE)
    draw(c)
    c.save()
    reader = PdfReader(pdf)
    assert len(reader.pages) == 1
    contents = reader.pages[0].extract_text()
    for number in "①②③④⑤⑥⑦":
        assert number in contents
    for label in BLOCKS:
        for row in label.split("\n"):
            assert row in contents
    assert "전체도 G0" not in contents and "1 /" not in contents
    assert "궤적 공유에서 분산 기동 결정까지" not in contents
    png = OUT / "01_overview_landscape.png"
    subprocess.run(["/usr/bin/pdftoppm", "-singlefile", "-r", "600", "-png",
                    str(pdf), str(png.with_suffix(""))], check=True)
    # A compact preview is only for visual QA; the insertion PNG stays at 600 dpi.
    preview = report.TMP / "overview_landscape_preview.png"
    with Image.open(png) as image:
        original_size = image.size
        image.thumbnail((2000,1200))
        image.save(preview)
    print(json.dumps({"pdf":str(pdf),"png":str(png),"pixels":original_size,
                      "physical_width_mm":EXPORT_WIDTH_MM,
                      "physical_height_mm":PAGE_H/PAGE_W*EXPORT_WIDTH_MM,
                      "preview":str(preview),"numbered_blocks":7,
                      "unchanged_existing_report_pdfs":True}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
