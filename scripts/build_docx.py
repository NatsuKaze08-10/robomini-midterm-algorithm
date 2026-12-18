"""将 docs/技术文档.html 转换为可编辑的 Word 文档（.docx）。

用法（先运行 scripts/build_tech_doc.py 生成 HTML）：
    python scripts/build_docx.py

依赖：python-docx、beautifulsoup4（仅生成文档时需要，不影响算法运行）。
"""
from __future__ import annotations

import base64
import io
import re
from pathlib import Path

from bs4 import BeautifulSoup, NavigableString, Tag
from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Mm, Pt, RGBColor

ROOT = Path(__file__).resolve().parents[1]
HTML_PATH = ROOT / "docs" / "技术文档.html"
DOCX_PATH = ROOT / "docs" / "技术文档_能量机关视觉识别与瞄准算法.docx"

FONT_CN = "Microsoft YaHei"
FONT_CODE = "Consolas"
COLOR_TEXT = RGBColor(0x26, 0x30, 0x3E)
COLOR_HEAD = RGBColor(0x1F, 0x3A, 0x5F)
COLOR_MUTED = RGBColor(0x6E, 0x7C, 0x8E)
COLOR_CODE = RGBColor(0x9C, 0x2A, 0x00)


def _set_run_font(run, name=FONT_CN, size=None, bold=None, italic=None, color=None):
    run.font.name = name
    rpr = run._element.get_or_add_rPr()
    rfonts = rpr.find(qn("w:rFonts"))
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.append(rfonts)
    rfonts.set(qn("w:eastAsia"), name)
    rfonts.set(qn("w:ascii"), name)
    rfonts.set(qn("w:hAnsi"), name)
    if size is not None:
        run.font.size = Pt(size)
    if bold is not None:
        run.bold = bold
    if italic is not None:
        run.italic = italic
    if color is not None:
        run.font.color.rgb = color


def _shade_paragraph(p, fill):
    ppr = p._p.get_or_add_pPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    ppr.append(shd)


def _shade_cell(cell, fill):
    tcpr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    tcpr.append(shd)


def _cell_margins(cell, top=60, bottom=60, left=100, right=100):
    tcpr = cell._tc.get_or_add_tcPr()
    mar = OxmlElement("w:tcMar")
    for tag, val in (("top", top), ("bottom", bottom), ("left", left), ("right", right)):
        el = OxmlElement(f"w:{tag}")
        el.set(qn("w:w"), str(val))
        el.set(qn("w:type"), "dxa")
        mar.append(el)
    tcpr.append(mar)


def _add_run(p, text, bold=False, italic=False, code=False, size=None, color=None):
    if not text:
        return None
    run = p.add_run(text)
    if code:
        _set_run_font(run, FONT_CODE, size=size or 8.8, bold=bold, italic=italic, color=COLOR_CODE)
    else:
        _set_run_font(run, FONT_CN, size=size or 10.5, bold=bold, italic=italic, color=color or COLOR_TEXT)
    return run


def _clean_text(text):
    return re.sub(r"\s+", " ", text)


def add_inline(p, node, bold=False, italic=False, size=None, color=None):
    for child in node.children:
        if isinstance(child, NavigableString):
            text = _clean_text(str(child))
            if text.strip():
                _add_run(p, text, bold=bold, italic=italic, size=size, color=color)
        elif isinstance(child, Tag):
            name = child.name.lower()
            if name == "br":
                p.add_run().add_break()
            elif name in ("strong", "b"):
                add_inline(p, child, bold=True, italic=italic, size=size, color=color)
            elif name in ("em", "i"):
                add_inline(p, child, bold=bold, italic=True, size=size, color=color)
            elif name == "code":
                _add_run(p, _clean_text(child.get_text()), bold=bold, italic=italic, code=True, size=size, color=COLOR_CODE)
            else:
                add_inline(p, child, bold=bold, italic=italic, size=size, color=color)


def _fill_cell(cell, node, size=8.8, bold=False, color=None):
    p = cell.paragraphs[0]
    p.paragraph_format.space_before = Pt(1)
    p.paragraph_format.space_after = Pt(1)
    add_inline(p, node, bold=bold, size=size, color=color)
    _cell_margins(cell)


def add_heading(doc, node, level, first_h1=False):
    text = _clean_text(node.get_text())
    p = doc.add_heading("", level=level)
    run = p.add_run(text)
    if level == 1:
        _set_run_font(run, FONT_CN, size=16, bold=True, color=COLOR_HEAD)
        p.paragraph_format.space_before = Pt(10)
        p.paragraph_format.space_after = Pt(8)
        if not first_h1:
            p.paragraph_format.page_break_before = True
    else:
        _set_run_font(run, FONT_CN, size=12.5, bold=True, color=COLOR_HEAD)
        p.paragraph_format.space_before = Pt(10)
        p.paragraph_format.space_after = Pt(4)
    return p


def add_paragraph(doc, node):
    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(5)
    p.paragraph_format.line_spacing = 1.25
    cls = " ".join(node.get("class", []))
    if "note" in cls:
        add_inline(p, node, italic=True, size=9.5, color=COLOR_MUTED)
    else:
        add_inline(p, node)
    return p


def add_list(doc, node):
    ordered = node.name == "ol"
    for i, li in enumerate(node.find_all("li", recursive=False), 1):
        style = "List Number" if ordered else "List Bullet"
        try:
            p = doc.add_paragraph(style=style)
        except Exception:
            p = doc.add_paragraph()
            _add_run(p, ("%d. " % i) if ordered else "• ", bold=False)
        p.paragraph_format.space_after = Pt(2)
        p.paragraph_format.line_spacing = 1.2
        add_inline(p, li, size=10.2)


def add_code_block(doc, pre):
    text = pre.get_text()
    lines = [ln.rstrip() for ln in text.strip("\n").splitlines()]
    p = doc.add_paragraph()
    p.paragraph_format.space_before = Pt(4)
    p.paragraph_format.space_after = Pt(8)
    p.paragraph_format.left_indent = Cm(0.25)
    p.paragraph_format.line_spacing = 1.05
    _shade_paragraph(p, "F4F6F9")
    for i, line in enumerate(lines):
        if i:
            p.add_run().add_break()
        run = p.add_run(line)
        _set_run_font(run, FONT_CODE, size=8.2, color=RGBColor(0x24, 0x34, 0x47))


def add_callout(doc, div):
    table = doc.add_table(rows=1, cols=1)
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    cell = table.cell(0, 0)
    _shade_cell(cell, "EEF5FD")
    _cell_margins(cell, 120, 120, 160, 160)
    first = True
    for child in div.children:
        if not isinstance(child, Tag):
            continue
        if child.name == "p":
            p = cell.paragraphs[0] if first else cell.add_paragraph()
            first = False
            p.paragraph_format.space_after = Pt(3)
            add_inline(p, child, size=10)
        elif child.name in ("ul", "ol"):
            for li in child.find_all("li", recursive=False):
                p = cell.paragraphs[0] if first else cell.add_paragraph()
                first = False
                _add_run(p, "• ", size=10)
                add_inline(p, li, size=10)
    doc.add_paragraph().paragraph_format.space_after = Pt(2)


def add_table(doc, tbl):
    cls = " ".join(tbl.get("class", []))
    rows = tbl.find_all("tr", recursive=True)
    if not rows:
        return
    ncols = max(len(r.find_all(["td", "th"], recursive=False)) for r in rows)
    table = doc.add_table(rows=len(rows), cols=ncols)
    table.style = "Table Grid"
    table.alignment = WD_TABLE_ALIGNMENT.CENTER

    if "kpi-table" in cls:
        for c_idx, td in enumerate(rows[0].find_all("td", recursive=False)[:ncols]):
            cell = table.cell(0, c_idx)
            _shade_cell(cell, "F5F8FC")
            _cell_margins(cell, 120, 120, 120, 120)
            ps = td.find_all("p", recursive=False)
            for p_idx, psrc in enumerate(ps):
                p = cell.paragraphs[0] if p_idx == 0 else cell.add_paragraph()
                p.alignment = WD_ALIGN_PARAGRAPH.CENTER
                p.paragraph_format.space_after = Pt(2)
                txt = _clean_text(psrc.get_text())
                run = p.add_run(txt)
                if "kpi-value" in " ".join(psrc.get("class", [])):
                    _set_run_font(run, FONT_CN, size=17, bold=True, color=COLOR_HEAD)
                else:
                    _set_run_font(run, FONT_CN, size=8.2, color=COLOR_MUTED)
        return

    for r_idx, tr in enumerate(rows):
        cells = tr.find_all(["td", "th"], recursive=False)
        is_head = (tr.find("th") is not None) or ("sum-row" in " ".join(tr.get("class", [])))
        for c_idx, src in enumerate(cells[:ncols]):
            cell = table.cell(r_idx, c_idx)
            bold = src.name == "th"
            if src.name == "th":
                _shade_cell(cell, "DCE6F2")
            elif "sum-row" in " ".join(tr.get("class", [])):
                _shade_cell(cell, "F2F5F9")
                bold = True
            if "cover-meta" in cls and c_idx == 0:
                _shade_cell(cell, "F2F5F9")
                bold = True
            size = 9.5 if "cover-meta" in cls else 8.4
            _fill_cell(cell, src, size=size, bold=bold, color=(COLOR_HEAD if bold else COLOR_TEXT))
    doc.add_paragraph().paragraph_format.space_after = Pt(2)


def add_figure(doc, fig):
    img = fig.find("img")
    if img is not None and img.get("src", "").startswith("data:"):
        b64 = img["src"].split(",", 1)[1]
        data = base64.b64decode(b64)
        p = doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_before = Pt(4)
        p.paragraph_format.space_after = Pt(2)
        run = p.add_run()
        try:
            run.add_picture(io.BytesIO(data), width=Cm(15.5))
        except Exception:
            pass
    cap = fig.find("figcaption")
    if cap is not None:
        p = doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_after = Pt(8)
        add_inline(p, cap, italic=True, size=8.8, color=COLOR_MUTED)


def add_cover(doc, section):
    cat = section.find("p", class_="cover-category")
    title = section.find("p", class_="cover-title")
    sub = section.find("p", class_="cover-subtitle")
    foot = section.find("p", class_="cover-foot")

    for _ in range(4):
        doc.add_paragraph()
    if cat is not None:
        p = doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        r = p.add_run(_clean_text(cat.get_text()))
        _set_run_font(r, FONT_CN, size=11, bold=True, color=RGBColor(0x46, 0x74, 0xA8))
    if title is not None:
        p = doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_before = Pt(10)
        p.paragraph_format.space_after = Pt(10)
        r = p.add_run("\n".join([_clean_text(x) for x in title.stripped_strings]))
        _set_run_font(r, FONT_CN, size=30, bold=True, color=COLOR_HEAD)
    if sub is not None:
        p = doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_after = Pt(18)
        r = p.add_run(_clean_text(sub.get_text()))
        _set_run_font(r, FONT_CN, size=12.5, color=RGBColor(0x46, 0x5A, 0x72))

    meta = section.find("table", class_="cover-meta")
    if meta is not None:
        rows = meta.find_all("tr")
        table = doc.add_table(rows=len(rows), cols=2)
        table.style = "Table Grid"
        table.alignment = WD_TABLE_ALIGNMENT.CENTER
        for r_idx, tr in enumerate(rows):
            tds = tr.find_all("td", recursive=False)
            if len(tds) < 2:
                continue
            _shade_cell(table.cell(r_idx, 0), "F2F5F9")
            _fill_cell(table.cell(r_idx, 0), tds[0], size=10, bold=True, color=COLOR_HEAD)
            _fill_cell(table.cell(r_idx, 1), tds[1], size=10)
        doc.add_paragraph()
    if foot is not None:
        p = doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_before = Pt(18)
        add_inline(p, foot, italic=True, size=8.8, color=COLOR_MUTED)


def add_toc_page(doc):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run("目 录")
    _set_run_font(r, FONT_CN, size=18, bold=True, color=COLOR_HEAD)
    p.paragraph_format.space_after = Pt(12)

    p = doc.add_paragraph()
    fld = OxmlElement("w:fldSimple")
    fld.set(qn("w:instr"), 'TOC \\o "1-2" \\h \\z \\u')
    link = OxmlElement("w:r")
    t = OxmlElement("w:t")
    t.text = "（在 Word 中右键此处 → 更新域，即可生成带页码的目录）"
    link.append(t)
    fld.append(link)
    p._p.append(fld)
    p.paragraph_format.space_after = Pt(6)


def add_field(paragraph, instr):
    run = paragraph.add_run()
    fld_begin = OxmlElement("w:fldChar")
    fld_begin.set(qn("w:fldCharType"), "begin")
    instr_el = OxmlElement("w:instrText")
    instr_el.set(qn("xml:space"), "preserve")
    instr_el.text = instr
    fld_sep = OxmlElement("w:fldChar")
    fld_sep.set(qn("w:fldCharType"), "separate")
    fld_end = OxmlElement("w:fldChar")
    fld_end.set(qn("w:fldCharType"), "end")
    run._r.append(fld_begin)
    run._r.append(instr_el)
    run._r.append(fld_sep)
    run._r.append(fld_end)


def add_header_footer(section):
    section.different_first_page_header_footer = True
    hp = section.header.paragraphs[0]
    hp.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    r = hp.add_run("机甲杯算法考核 · 能量机关视觉识别与自动打靶算法（v2.1）")
    _set_run_font(r, FONT_CN, size=8, color=COLOR_MUTED)

    fp = section.footer.paragraphs[0]
    fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = fp.add_run("第 ")
    _set_run_font(r, FONT_CN, size=8.5, color=COLOR_MUTED)
    add_field(fp, " PAGE ")
    r = fp.add_run(" 页 / 共 ")
    _set_run_font(r, FONT_CN, size=8.5, color=COLOR_MUTED)
    add_field(fp, " NUMPAGES ")
    r = fp.add_run(" 页")
    _set_run_font(r, FONT_CN, size=8.5, color=COLOR_MUTED)


def set_document_defaults(doc):
    sec = doc.sections[0]
    sec.page_width = Mm(210)
    sec.page_height = Mm(297)
    sec.top_margin = Mm(18)
    sec.bottom_margin = Mm(18)
    sec.left_margin = Mm(20)
    sec.right_margin = Mm(20)
    normal = doc.styles["Normal"]
    normal.font.name = FONT_CN
    normal.font.size = Pt(10.5)
    normal.font.color.rgb = COLOR_TEXT
    rpr = normal.element.get_or_add_rPr()
    rfonts = rpr.find(qn("w:rFonts"))
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.append(rfonts)
    rfonts.set(qn("w:eastAsia"), FONT_CN)


def convert():
    if not HTML_PATH.exists():
        raise SystemExit(f"未找到 {HTML_PATH}，请先运行 python scripts/build_tech_doc.py")
    soup = BeautifulSoup(HTML_PATH.read_text(encoding="utf-8"), "html.parser")
    doc = Document()
    set_document_defaults(doc)
    add_header_footer(doc.sections[0])

    cover = soup.find("section", class_="report-cover")
    if cover is not None:
        add_cover(doc, cover)
        doc.add_page_break()

    add_toc_page(doc)
    doc.add_page_break()

    body = soup.find("section", role="body")
    if body is None:
        raise SystemExit("HTML 中未找到正文 section")
    first_h1 = True
    for node in body.children:
        if not isinstance(node, Tag):
            continue
        name = node.name.lower()
        if name == "h1":
            add_heading(doc, node, 1, first_h1=first_h1)
            first_h1 = False
        elif name == "h2":
            add_heading(doc, node, 2)
        elif name == "p":
            add_paragraph(doc, node)
        elif name in ("ul", "ol"):
            add_list(doc, node)
        elif name == "pre":
            add_code_block(doc, node)
        elif name == "table":
            add_table(doc, node)
        elif name == "figure":
            add_figure(doc, node)
        elif name == "div" and "callout" in " ".join(node.get("class", [])):
            add_callout(doc, node)
        elif name == "div":
            for sub in node.children:
                if isinstance(sub, Tag) and sub.name == "p":
                    add_paragraph(doc, sub)

    doc.core_properties.title = "能量机关视觉识别与自动打靶算法 技术文档"
    doc.core_properties.author = "机甲杯参赛队 · 算法组"
    doc.core_properties.subject = "机甲杯算法考核（视觉算法方向）"
    doc.save(DOCX_PATH)
    print("written", DOCX_PATH, f"{DOCX_PATH.stat().st_size / 1024:.0f} KB")


if __name__ == "__main__":
    convert()

