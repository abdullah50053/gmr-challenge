"""BOM PDF with the write-up appended (deliverable 3).

    python -m py.bom.pdf --bom docs/bom/bom.json --writeup docs/WRITEUP.md --out docs/BOM_and_writeup.pdf

The write-up is plain Markdown (headings, paragraphs, bullets, simple tables, images).
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import inch
from reportlab.platypus import Image, KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

SS = getSampleStyleSheet()
BODY = ParagraphStyle("body", parent=SS["BodyText"], fontSize=9.5, leading=12.5, spaceAfter=5)
SMALL = ParagraphStyle("small", parent=BODY, fontSize=7.2, leading=8.8, spaceAfter=0)
H1 = ParagraphStyle("h1", parent=SS["Heading1"], fontSize=17, spaceAfter=8)
H2 = ParagraphStyle("h2", parent=SS["Heading2"], fontSize=13, spaceBefore=8, spaceAfter=5)
H3 = ParagraphStyle("h3", parent=SS["Heading3"], fontSize=11, spaceBefore=6, spaceAfter=3)
BUL = ParagraphStyle("bul", parent=BODY, leftIndent=14, bulletIndent=4, spaceAfter=2)


def inline(s: str) -> str:
    s = s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    s = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", s)
    s = re.sub(r"`(.+?)`", r"<font face='Courier'>\1</font>", s)
    s = re.sub(r"\[(.+?)\]\((https?://[^)]+)\)", r"<link href='\2' color='blue'>\1</link>", s)
    s = re.sub(r"(?<![\w*])\*(?!\s)(.+?)(?<!\s)\*(?![\w*])", r"<i>\1</i>", s)
    return s


def bom_flow(b, width):
    flow = [Paragraph(f'Bill of materials: {inline(b["system"])}', H1),
            Paragraph(inline(b["description"]), BODY),
            Paragraph(f'Perception sensors: <b>{b["perception_sensors"]} / 20</b>. Total system cost: <b>${b["total_usd"]:,.0f}</b> (USD). '
                      'Prices are list or distributor prices where published; otherwise estimates from reseller listings, marked as such. '
                      'Every line comes from the same YAML catalog the simulator runs.', BODY), Spacer(1, 6)]
    hdr = ["Item", "Qty", "Unit $", "Ext. $", "Price basis / source", "Datasheet", "Notes (why this part)"]
    rows = [[Paragraph(f"<b>{h}</b>", SMALL) for h in hdr]]
    for l in b["lines"]:
        ds = f"<link href='{l['datasheet']}' color='blue'>link</link>" if l["datasheet"] else ""
        rows.append([Paragraph(inline(l["item"]), SMALL), Paragraph(str(l["qty"]), SMALL), Paragraph(f'{l["unit_usd"]:,.0f}', SMALL),
                     Paragraph(f'{l["ext_usd"]:,.0f}', SMALL), Paragraph(inline(f'{l["basis"]}: {l["source"]}'), SMALL), Paragraph(ds, SMALL),
                     Paragraph(inline(l["notes"]), SMALL)])
    rows.append([Paragraph("<b>Total</b>", SMALL), "", "", Paragraph(f'<b>{b["total_usd"]:,.0f}</b>', SMALL), "", "", ""])
    fr = [0.19, 0.04, 0.065, 0.075, 0.22, 0.075, 0.335]
    t = Table(rows, colWidths=[f * width for f in fr], repeatRows=1)
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e8edf3")),
        ("GRID", (0, 0), (-1, -1), 0.25, colors.HexColor("#b8c2cc")),
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ("ALIGN", (1, 1), (3, -1), "RIGHT"),
        ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 2),
    ]))
    flow.append(t)
    return flow


def md_flow(md: str, base: Path, width):
    flow = []
    lines = md.splitlines()
    i = 0
    para: list[str] = []

    def flush():
        if para:
            flow.append(Paragraph(inline(" ".join(para)), BODY))
            para.clear()

    while i < len(lines):
        ln = lines[i]
        if not ln.strip():
            flush(); i += 1; continue
        m = re.match(r"^(#{1,3})\s+(.*)", ln)
        if m:
            flush()
            flow.append(Paragraph(inline(m.group(2)), {1: H1, 2: H2, 3: H3}[len(m.group(1))]))
            i += 1; continue
        m = re.match(r"^!\[(.*?)\]\((.+?)\)", ln)
        if m:
            flush()
            p = (base / m.group(2)).resolve()
            if p.exists():
                img = Image(str(p))
                s = min(width / img.imageWidth, 4.2 * inch / img.imageHeight)
                img.drawWidth, img.drawHeight = img.imageWidth * s, img.imageHeight * s
                flow.append(KeepTogether([img, Paragraph(f"<i>{inline(m.group(1))}</i>", SMALL), Spacer(1, 6)]))
            i += 1; continue
        LI = r"^\s*(?:[-*]|\d+\.)\s+"
        if re.match(LI, ln):
            flush()
            while i < len(lines) and re.match(LI, lines[i]):
                num = re.match(r"^\s*(\d+)\.", lines[i])
                item = re.sub(LI, "", lines[i])
                i += 1
                while i < len(lines) and lines[i].startswith(("  ", "   ")) and lines[i].strip() and not re.match(LI, lines[i]):
                    item += " " + lines[i].strip(); i += 1
                flow.append(Paragraph(inline(item), BUL, bulletText=f"{num.group(1)}." if num else "•"))
            continue
        if ln.startswith("|"):
            flush()
            rows = []
            while i < len(lines) and lines[i].startswith("|"):
                cells = [c.strip() for c in lines[i].strip().strip("|").split("|")]
                if not all(re.match(r"^:?-+:?$", c) for c in cells):
                    rows.append([Paragraph(inline(c), SMALL) for c in cells])
                i += 1
            n = max(len(r) for r in rows)
            rows = [r + [""] * (n - len(r)) for r in rows]
            # column widths follow the content: the longest cell text per column, square-rooted so long
            # columns do not starve short ones, with a floor for narrow columns such as "#"
            lens = [max(len(re.sub(r"<[^>]+>", "", r[c].text)) if hasattr(r[c], "text") else 1 for r in rows) for c in range(n)]
            wts = [max(4.0, L) ** 0.5 for L in lens]
            t = Table(rows, colWidths=[width * w / sum(wts) for w in wts], repeatRows=1)
            t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e8edf3")), ("GRID", (0, 0), (-1, -1), 0.25, colors.HexColor("#b8c2cc")), ("VALIGN", (0, 0), (-1, -1), "TOP")]))
            flow += [t, Spacer(1, 6)]
            continue
        para.append(ln.strip())
        i += 1
    flush()
    return flow


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bom", required=True)
    ap.add_argument("--writeup", nargs="*", default=[], help="Markdown files appended in order, each on a new page")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    b = json.loads(Path(a.bom).read_text())
    size = landscape(letter)
    doc = SimpleDocTemplate(a.out, pagesize=size, leftMargin=0.5 * inch, rightMargin=0.5 * inch, topMargin=0.5 * inch, bottomMargin=0.5 * inch,
                            title=f'BOM and write-up: {b["system"]}')
    width = size[0] - inch
    flow = bom_flow(b, width)
    for w in a.writeup:
        wp = Path(w)
        flow += [PageBreak()] + md_flow(wp.read_text(), wp.parent, width)
    doc.build(flow)
    print(f"wrote {a.out} ({Path(a.out).stat().st_size / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
