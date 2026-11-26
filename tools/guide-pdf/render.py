"""Typeset the PM100 guide from the Markdown and vector drawings in a checkout."""

import argparse
import html
import json
import os
import re
import subprocess
from collections import Counter
from pathlib import Path
from tempfile import NamedTemporaryFile, TemporaryDirectory
from urllib.parse import quote
from xml.etree import ElementTree as ET
from xml.sax.saxutils import escape, quoteattr

from PIL import Image
from pypdf import PdfReader, PdfWriter, Transformation
from reportlab.lib.colors import HexColor, white
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.utils import ImageReader
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    BaseDocTemplate,
    CondPageBreak,
    Flowable,
    Frame,
    LongTable,
    NextPageTemplate,
    PageBreak,
    PageTemplate,
    Paragraph,
    Spacer,
    Table,
    TableStyle,
    XPreformatted,
)

TOOLS = Path(__file__).resolve().parent
PHOTO = Path("references/Ref3_PM100DX_Inverter_Drawing_180-100-002.00.png")
EXTRA_PLATES = ("ignition-start", "references")
W, H = letter
M = 37
BOTTOM = 37
TOP = 39
AREA = W - 2 * M
HEIGHT = H - BOTTOM - TOP
ink = "#192F3B"
teal = "#0F6273"
muted = "#465D67"
line = "#B9C9CC"


def register_fonts():
    for key, name in [
        ("A", "Arial"),
        ("AB", "Arial Bold"),
        ("AI", "Arial Italic"),
        ("ABI", "Arial Bold Italic"),
        ("Mono", "Courier New"),
    ]:
        pdfmetrics.registerFont(
            TTFont(key, "/System/Library/Fonts/Supplemental/" + name + ".ttf")
        )
    pdfmetrics.registerFontFamily(
        "A", normal="A", bold="AB", italic="AI", boldItalic="ABI"
    )


def style(name, **kw):
    return ParagraphStyle(
        name,
        **(
            {
                "fontName": "A",
                "fontSize": 10.15,
                "leading": 14.1,
                "textColor": HexColor(ink),
                "spaceAfter": 6,
                "splitLongWords": True,
                "allowWidows": False,
                "allowOrphans": False,
            }
            | kw
        ),
    )


body = style("body")
note_style = style("note", fontSize=9.4, leading=13.05, textColor=HexColor(muted))
quote_style = style(
    "quote",
    leftIndent=10,
    rightIndent=5,
    textColor=HexColor(muted),
    fontSize=9.45,
    leading=13.2,
)
section_style = style(
    "section_style",
    fontName="AB",
    fontSize=14.2,
    leading=17.4,
    spaceBefore=10,
    spaceAfter=6,
    keepWithNext=True,
)
subsection = style(
    "subsection",
    fontName="AB",
    fontSize=11.7,
    leading=14.6,
    spaceBefore=9,
    spaceAfter=5,
    keepWithNext=True,
)
chapter_style = style(
    "chapter",
    fontName="AB",
    fontSize=20,
    leading=24,
    spaceBefore=17,
    spaceAfter=10,
    keepWithNext=True,
)
lead = style(
    "label",
    fontName="AB",
    fontSize=10.15,
    leading=13.8,
    spaceBefore=4,
    spaceAfter=5,
    keepWithNext=True,
)
cell = style(
    "cell",
    fontSize=8.85,
    leading=11.35,
    spaceAfter=0,
    allowOrphans=True,
    allowWidows=True,
)
headcell = style(
    "tablehead",
    fontName="AB",
    fontSize=8.75,
    leading=11.15,
    spaceAfter=0,
    textColor=HexColor(ink),
)
code_style = style("code", fontName="Mono", fontSize=8.65, leading=11.9, spaceAfter=3)


def heading_slug(s):
    return re.sub(r"[^\w\- ]", "", s.lower()).replace(" ", "-")


def escaped_text(s):
    return escape(html.unescape(s.replace("⚠️", "Caution —").replace("⚠", "Caution —")))


def anchor(name):
    return "a-" + heading_slug(name)


def linked(label, target):
    return (
        '<link color="' + teal + '" href=' + quoteattr(target) + ">" + label + "</link>"
    )


def image_href(t):
    tok = t["tokens"]
    if len(tok) != 1:
        return
    a = tok[0]
    if a["type"] == "link" and len(a["tokens"]) == 1:
        a = a["tokens"][0]
    return a["href"] if a["type"] == "image" else None


def stand_heading(txt, level):
    p = Paragraph(escaped_text(txt), chapter_style if level == 0 else section_style)
    p.ident = (txt, level)
    return p


class Figure(Flowable):
    def __init__(self, path):
        super().__init__()
        self.path = path
        self.name = path.stem
        self.orig = tuple(
            float(v) for v in ET.parse(path).getroot().get("viewBox").split()[2:]
        )
        self.spaceAfter = 6
        self.hAlign = "CENTER"

    def wrap(self, aw, ah):
        ow, oh = self.orig
        z = min(aw / ow, (HEIGHT - 5) / oh)
        # Allow modest scaling to keep diagrams beside their accompanying explanation.
        if (
            ah > 0
            and ah < z * oh
            and (ah / oh)
            >= z
            * (
                0.97
                if self.name
                in (
                    "junction-1",
                    "junction-2",
                    "control-inputs",
                    "ignition-start",
                    "references",
                )
                else 0.91
            )
        ):
            z = ah / oh
        self.width, self.height = ow * z, oh * z
        return self.width, self.height

    def draw(self):
        cv = self.canv
        x, y = cv.absolutePosition(0, 0)
        cv.bookmarkHorizontalAbsolute("fig-" + self.name, y + self.height)
        self._doctemplate.pagemap["fig-" + self.name] = cv.getPageNumber()
        self._doctemplate.figures.append(
            [self.name, cv.getPageNumber(), x, y, self.width, self.height]
        )
        cv.linkURL(
            self._doctemplate.layout.remote(
                self.path.relative_to(self._doctemplate.layout.root).as_posix()
            ),
            (0, 0, self.width, self.height),
            relative=1,
            thickness=0,
        )


class SourcePhoto(Flowable):
    def __init__(self, photo):
        super().__init__()
        self.photo = photo

    def wrap(self, aw, ah):
        self.width = aw
        width, height = self.photo.getSize()
        self.height = aw * height / width
        return self.width, self.height

    def draw(self):
        cv = self.canv
        _x, y = cv.absolutePosition(0, 0)
        cv.bookmarkHorizontalAbsolute("fig-swindon", y + self.height)
        self._doctemplate.pagemap["fig-swindon"] = cv.getPageNumber()
        cv.drawImage(self.photo, 0, 0, self.width, self.height)
        cv.linkURL(
            self._doctemplate.layout.remote(PHOTO.as_posix()),
            (0, 0, self.width, self.height),
            relative=1,
            thickness=0,
        )


class Guide(BaseDocTemplate):
    def __init__(self, filename, layout):
        self.layout = layout
        super().__init__(
            filename,
            title="PM100 Motor Inverter — Engineer's Reference Guide",
            author="Project BlueBoy",
            subject="PM100 reference guide and wiring diagrams",
            pageCompression=1,
            allowSplitting=1,
            invariant=True,
        )
        self.figures = []
        self.pagemap = {}
        self.section_name = ""
        self.start_section = ""

        def frame(sw, sh):
            return Frame(
                M,
                BOTTOM,
                sw - 2 * M,
                sh - TOP - BOTTOM,
                leftPadding=0,
                rightPadding=0,
                topPadding=0,
                bottomPadding=0,
            )

        for name, (sw, sh) in [("body", letter), ("landscape", landscape(letter))]:
            self.addPageTemplates(
                PageTemplate(
                    id=name,
                    pagesize=(sw, sh),
                    frames=[frame(sw, sh)],
                    onPage=self.start,
                    onPageEnd=self.finish,
                )
            )

    def start(self, cv, doc):
        self.start_section = self.section_name
        self.first_content_section = None

    def finish(self, cv, doc):
        sw, sh = self.pageTemplate.pagesize
        cv.saveState()
        cv.setStrokeColor(HexColor(line))
        cv.setLineWidth(0.45)
        cv.line(M, sh - 29, sw - M, sh - 29)
        cv.line(M, 27, sw - M, 27)
        cv.setFont("AB", 8)
        cv.setFillColor(HexColor(teal))
        cv.drawString(M, sh - 21, "PROJECT BLUEBOY")
        cv.setFont("A", 8)
        cv.setFillColor(HexColor(muted))
        cv.drawRightString(
            sw - M,
            sh - 21,
            self.first_content_section
            or self.start_section
            or "Engineer’s reference guide",
        )
        cv.drawString(M, 15, "PM100 Motor Inverter")
        if any(
            name == "junction-1" and page == self.page
            for name, page, *_ in self.figures
        ):
            ref = self.layout.pages.get("fig-references", "00")
            cv.setFillColor(HexColor(teal))
            cv.drawCentredString(
                sw / 2, 15, f"Wiring sheet 5 · Source comparison on guide p. {ref}"
            )
            cv.linkRect(
                "", "fig-references", (sw / 2 - 110, 11, sw / 2 + 110, 24), thickness=0
            )
        cv.setFont("AB", 8.1)
        cv.drawRightString(sw - M, 15, str(self.page))
        cv.restoreState()

    def afterFlowable(self, f):
        if isinstance(getattr(f, "ident", None), tuple):
            txt, level = f.ident
            key = anchor(txt)
            self.canv.bookmarkHorizontalAbsolute(key, self.frame._y + f.height)
            self.canv.addOutlineEntry(txt, key, level=level, closed=True)
            self.pagemap[key] = self.page
            if level == 0:
                self.section_name = txt
                if not self.first_content_section and (
                    self.frame._y + f.height > self.pageTemplate.pagesize[1] - TOP - 45
                    or not self.start_section
                ):
                    self.first_content_section = txt


class Layout:
    def __init__(self, root, work):
        self.root = root.resolve()
        self.work = work
        self.tokens = json.loads(
            subprocess.check_output(
                ["node", TOOLS / "lex.mjs", self.root / "PM100_Reference_Guide.md"]
            )
        )
        self.sections = {
            heading_slug(t["text"]): t["text"]
            for t in self.tokens
            if t["type"] == "heading"
        }
        self.pages = {}
        self.revision = subprocess.check_output(
            ["git", "-C", self.root, "rev-parse", "HEAD"], text=True
        ).strip()
        self.art = {}
        self.figure_names = []
        for token in self.tokens:
            if token["type"] != "paragraph":
                continue
            href = image_href(token)
            if href is None or Path(href) == PHOTO:
                continue
            path = (self.root / href).with_suffix(".svg")
            if path.stem in self.art and self.art[path.stem] != path:
                raise ValueError(f"Ambiguous diagram name: {path}")
            self.art[path.stem] = path
            self.figure_names.append(path.stem)
        for name in EXTRA_PLATES:
            self.art[name] = (
                self.root / "images/schematics/pm100dx-low-voltage" / (name + ".svg")
            )
            self.figure_names.append(name)
        for name, path in sorted(self.art.items()):
            subprocess.run(
                [
                    "rsvg-convert",
                    "--format=pdf",
                    "--output",
                    work / (name + ".pdf"),
                    path,
                ],
                check=True,
            )
        jpeg = work / "swindon.jpg"
        with Image.open(self.root / PHOTO) as original:
            im = original.convert("RGB")
            im.thumbnail((4500, 3300), Image.Resampling.LANCZOS)
            im.save(jpeg, quality=94, subsampling=0, optimize=True)
        # ImageReader keys the PDF image by content, independent of temporary paths.
        self.photo = ImageReader(str(jpeg))

    def remote(self, path):
        if "://" in path or path.startswith("mailto:"):
            return path
        return (
            f"https://github.com/deepgrant/ProjectBlueBoy/blob/{self.revision}/"
            + quote(path, safe="/#=:.?&+")
        )

    def local_link(self, label, key, show=False):
        num = self.pages.get(key, 0)
        return linked(
            label + ((f" (p. {num})" if num else " (p. 00)") if show else ""), "#" + key
        )

    def inline(self, toks):
        out = ""
        for x in toks:
            ty = x["type"]
            val = x.get("text", "")
            if ty == "link":
                label = self.inline(x["tokens"])
                href = x["href"]
                if href.startswith("#"):
                    if href[1:] not in self.sections:
                        raise ValueError(f"Unknown guide anchor: {href}")
                    v = self.local_link(label, anchor(self.sections[href[1:]]))
                elif href.endswith((".png", ".svg")) and (
                    Path(href).stem in self.art or Path(href).name == PHOTO.name
                ):
                    key = "fig-" + (
                        Path(href).stem if Path(href).stem in self.art else "swindon"
                    )
                    v = self.local_link(label, key, True)
                else:
                    v = linked(label, self.remote(href))
            elif ty in ("strong", "em"):
                tag = "b" if ty == "strong" else "i"
                v = "<" + tag + ">" + self.inline(x["tokens"]) + "</" + tag + ">"
            elif ty == "codespan":
                lab = '<font name="Mono">' + escaped_text(val) + "</font>"
                v = linked(lab, val) if val.startswith("https://") else lab
            elif ty == "text":
                v = self.inline(x["tokens"]) if "tokens" in x else escaped_text(val)
            elif ty == "br":
                v = "<br/>"
            else:
                raise ValueError(x)
            out += v
        return out

    def table(self, t):
        data = [t["header"]] + t["rows"]
        values = [[self.inline(c["tokens"]) for c in row] for row in data]
        h = [v["text"] for v in t["header"]]
        n = len(h)
        presets = {
            ("Pin", "Signal", "Dir", "Function", "Notes"): [
                0.055,
                0.141,
                0.061,
                0.306,
                0.437,
            ],
            ("Pin", "Signal", "Dir", "Function"): [0.065, 0.165, 0.078, 0.692],
            ("What you see", "What to check"): [0.22, 0.78],
            ("Ref", "Document", "Version / Date", "Publisher", "Local Copy", "Notes"): [
                0.053,
                0.132,
                0.129,
                0.128,
                0.226,
                0.332,
            ],
            ("Bit", "Byte", "Byte Value", "POST Fault Description"): [
                0.07,
                0.08,
                0.14,
                0.71,
            ],
            ("Bit", "Byte", "Byte Value", "Run Fault Description"): [
                0.07,
                0.08,
                0.14,
                0.71,
            ],
            ("Bytes", "Signal", "Format", "Scale", "Description"): [
                0.075,
                0.285,
                0.15,
                0.135,
                0.355,
            ],
            ("Bits", "Signal", "Format", "Scale", "Description"): [
                0.075,
                0.285,
                0.15,
                0.135,
                0.355,
            ],
            ("Byte", "Bit(s)", "Signal", "Values / Meaning"): [
                0.069,
                0.08,
                0.29,
                0.561,
            ],
            ("Step", "Byte 0–1", "Byte 2–3", "Byte 4", "Byte 5", "Byte 6–7", "Notes"): [
                0.178,
                0.102,
                0.107,
                0.093,
                0.1,
                0.107,
                0.313,
            ],
            ("Addr", "Name", "Format", "Default", "Description"): [
                0.061,
                0.278,
                0.124,
                0.103,
                0.434,
            ],
            ("Addr", "Name", "Format", "Description"): [0.068, 0.306, 0.139, 0.487],
            ("Addr", "Name", "Format", "Values"): [0.068, 0.306, 0.14, 0.486],
            ("Address", "Parameter", "Description", "Typical Value"): [
                0.087,
                0.236,
                0.453,
                0.224,
            ],
            ("Term", "Definition"): [0.187, 0.813],
            ("Parameter Name", "Description"): [0.32, 0.68],
        }
        if tuple(h) in presets:
            widths = [AREA * f for f in presets[tuple(h)]]
        else:
            raw = [
                [html.unescape(re.sub(r"<[^>]+>", "", row[j])) for row in values]
                for j in range(n)
            ]
            widths = []
            for j, col in enumerate(raw):
                lens = sorted(pdfmetrics.stringWidth(s, "A", 8.85) for s in col)
                widths.append(
                    min(
                        295,
                        max(
                            lens[int((len(lens) - 1) * 0.75)],
                            min(lens[-1], 145),
                            pdfmetrics.stringWidth(col[0], "AB", 8.75),
                        ),
                    )
                    + 15
                )
            if sum(widths) < AREA:
                gap = AREA - sum(widths)
                share = [v**1.4 for v in widths]
                widths = [v + gap * w / sum(share) for v, w in zip(widths, share)]
            else:
                widths = [x * AREA / sum(widths) for x in widths]
        cells = [
            [Paragraph(v, cell if i else headcell) for v in row]
            for i, row in enumerate(values)
        ]
        table = LongTable(
            cells,
            colWidths=widths,
            repeatRows=1,
            hAlign="LEFT",
            style=TableStyle(
                [
                    ("VALIGN", (0, 0), (-1, -1), "TOP"),
                    ("LEFTPADDING", (0, 0), (-1, -1), 5),
                    ("RIGHTPADDING", (0, 0), (-1, -1), 5),
                    ("TOPPADDING", (0, 0), (-1, -1), 3.5),
                    ("BOTTOMPADDING", (0, 0), (-1, -1), 3.5),
                    ("BACKGROUND", (0, 0), (-1, 0), HexColor("#DFE9EB")),
                    ("ROWBACKGROUNDS", (0, 1), (-1, -1), [white, HexColor("#F5F8F8")]),
                    ("LINEBELOW", (0, 0), (-1, 0), 0.75, HexColor("#7A989D")),
                    ("LINEBELOW", (0, -1), (-1, -1), 0.4, HexColor(line)),
                ]
            ),
        )
        table.spaceBefore = 2
        table.spaceAfter = 7
        return table

    def section(self, t):
        p = Paragraph(
            self.inline(t["tokens"]),
            {2: chapter_style, 3: section_style, 4: subsection}[t["depth"]],
        )
        p.ident = (t["text"], t["depth"] - 2)
        return p

    def listing(self, t, depth=0):
        flow = []
        for i, it in enumerate(t["items"]):
            marker = (str(int(t["start"]) + i) + ".") if t["ordered"] else "•"
            first = True
            for child in it["tokens"]:
                if child["type"] == "space":
                    continue
                if child["type"] == "list":
                    flow += self.listing(child, depth + 1)
                    continue
                if child["type"] not in ("text", "paragraph"):
                    raise ValueError(f"Unsupported list item: {child}")
                item_style = style(
                    "list",
                    leftIndent=17 + depth * 15,
                    bulletIndent=depth * 15 + 1,
                    spaceAfter=3.2,
                    bulletFontName="AB",
                    bulletFontSize=9.0,
                )
                p = Paragraph(
                    self.inline(child["tokens"]),
                    item_style,
                    bulletText=marker if first else None,
                )
                flow.append(p)
                first = False
        return flow

    def captionref(self):
        return Paragraph(
            self.local_link(
                "Original Swindon low-voltage drawing · Issue 00, sheet 2 of 3",
                "fig-swindon",
                True,
            ),
            note_style,
        )

    def toc(self):
        f = [
            Paragraph(
                "PM100 Motor Inverter",
                style(
                    "cover",
                    fontName="AB",
                    fontSize=33,
                    leading=38,
                    spaceBefore=7,
                    spaceAfter=0,
                ),
            ),
            Paragraph(
                "Engineer’s Reference Guide",
                style(
                    "subtitle",
                    fontSize=20.2,
                    leading=26,
                    textColor=HexColor(teal),
                    spaceAfter=12,
                ),
            ),
        ]
        for t in self.tokens[1:]:
            if t["type"] == "hr":
                break
            if t["type"] == "paragraph":
                if t["text"].startswith("Select a redrawn"):
                    f.append(
                        Paragraph(
                            "Select a diagram to open its scalable source. The wiring plates and the original Swindon drawing are also indexed below.",
                            note_style,
                        )
                    )
                else:
                    f.append(Paragraph(self.inline(t["tokens"]), body))
            if t["type"] == "blockquote":
                f.append(Paragraph(self.inline(t["tokens"][0]["tokens"]), quote_style))
        heading = stand_heading("Contents", 0)
        f.append(heading)
        toc_entries = []
        for t in self.tokens:
            if t["type"] == "heading" and (
                t["depth"] == 2
                and t["text"] != "Contents"
                or t["text"].startswith("8.1.1 ")
            ):
                toc_entries.append((t["text"], anchor(t["text"])))
        toc_entries += [
            ("Wiring sheets", None),
            ("1   Junction 1 · 35-way AMPSEAL", "fig-junction-1"),
            ("2   Junction 2 · 23-way AMPSEAL", "fig-junction-2"),
            ("3   Ignition and start", "fig-ignition-start"),
            ("4   Pedals and control switches", "fig-control-inputs"),
            ("5   Drawing references and source comparison", "fig-references"),
            ("Original Swindon low-voltage drawing", "fig-swindon"),
        ]
        rows = []
        for txt, key in toc_entries:
            if key is None:
                rows.append(
                    [
                        Paragraph(
                            "<b>Wiring sheets</b>",
                            style(
                                "index group", fontName="AB", leading=14, spaceAfter=0
                            ),
                        ),
                        None,
                    ]
                )
                continue
            ind = "8.1.1" in txt
            p = Paragraph(
                self.local_link(escaped_text(txt), key),
                style(
                    "toc-cell",
                    fontSize=9.6,
                    leading=12.15,
                    leftIndent=15 if ind else 0,
                    spaceAfter=0,
                ),
            )
            q = Paragraph(
                self.local_link(str(self.pages.get(key, "00")), key),
                style(
                    "folio",
                    fontName="AB",
                    fontSize=9.3,
                    alignment=2,
                    leading=12.15,
                    spaceAfter=0,
                ),
            )
            rows.append([p, q])
        table = Table(
            rows,
            colWidths=[AREA - 37, 37],
            style=TableStyle(
                [
                    ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
                    ("LEFTPADDING", (0, 0), (-1, -1), 0),
                    ("RIGHTPADDING", (0, 0), (-1, -1), 1),
                    ("TOPPADDING", (0, 0), (-1, -1), 1.5),
                    ("BOTTOMPADDING", (0, 0), (-1, -1), 1.5),
                    ("LINEBELOW", (0, 0), (-1, -1), 0.3, HexColor("#D6DFE0")),
                ]
            ),
        )
        f.extend(
            [
                table,
                Spacer(1, 8),
                Paragraph(
                    linked(
                        "Offline document library", self.remote("references/README.md")
                    ),
                    note_style,
                ),
                PageBreak(),
            ]
        )
        return f

    def story(self):
        f = self.toc()
        inside = False
        seen_contents = False
        plates = {"3.2 ": "junction-1", "4.3 ": "junction-2", "5.2 ": "control-inputs"}
        plate_names = {
            "junction-1": "Gen 3 J1 connector and pin table",
            "junction-2": "J2 connector and pin table",
            "control-inputs": "Pedal and switch wiring sheet",
        }
        for t in self.tokens:
            ty = t["type"]
            if ty == "heading" and t["depth"] == 2:
                if seen_contents:
                    inside = True
                if t["text"] == "Contents":
                    seen_contents = True
            if not inside:
                continue
            if ty == "heading":
                for prefix, plate in plates.items():
                    if t["text"].startswith(prefix):
                        f.append(Figure(self.art[plate]))
                if t["depth"] == 2:
                    f.append(CondPageBreak(130))
                if t["text"].startswith("8.1.1 "):
                    f.append(CondPageBreak(235))
                f.append(self.section(t))
                continue
            if ty in ("space", "hr"):
                continue
            if ty == "html":
                if t["text"].strip() == "</details>" or re.fullmatch(
                    r"<details>\s*<summary>[^<]*</summary>\s*", t["text"]
                ):
                    continue
                raise ValueError(f"Unsupported guide HTML: {t['text']}")
            if ty == "paragraph":
                href = image_href(t)
                name = Path(href).stem if href else None
                if name:
                    if name in plate_names:
                        f.append(
                            Paragraph(
                                self.local_link(plate_names[name], "fig-" + name, True),
                                note_style,
                            )
                        )
                    else:
                        f.append(
                            Figure(self.art[name])
                            if name in self.art
                            else self.captionref()
                        )
                    continue
                s = self.inline(t["tokens"])
                sty = body
                if len(t["tokens"]) == 1:
                    if t["tokens"][0]["type"] == "strong":
                        sty = lead
                    if t["tokens"][0]["type"] == "link":
                        sty = note_style
                f.append(Paragraph(s, sty))
            elif ty == "table":
                f.append(self.table(t))
            elif ty == "blockquote":
                for block in t["tokens"]:
                    if block["type"] == "space":
                        continue
                    if block["type"] != "paragraph":
                        raise ValueError(f"Unsupported blockquote: {block}")
                    f.append(Paragraph(self.inline(block["tokens"]), quote_style))
            elif ty == "list":
                f.extend(self.listing(t))
            elif ty == "code":
                p = XPreformatted(escaped_text(t["text"]), code_style)
                tb = Table(
                    [[p]],
                    colWidths=[AREA],
                    style=[
                        ("BACKGROUND", (0, 0), (-1, -1), HexColor("#F0F4F5")),
                        ("BOX", (0, 0), (-1, -1), 0.45, HexColor(line)),
                        ("LEFTPADDING", (0, 0), (-1, -1), 9),
                        ("TOPPADDING", (0, 0), (-1, -1), 6),
                        ("BOTTOMPADDING", (0, 0), (-1, -1), 6),
                    ],
                )
                tb.spaceAfter = 7
                f.append(tb)
            else:
                raise ValueError(ty)
        for i, name in enumerate(EXTRA_PLATES):
            f.append(PageBreak())
            fig = Figure(self.art[name])
            fig.ident = (
                ("Supplementary wiring plates", 0)
                if i == 0
                else ("Sources for the wiring plates", 1)
            )
            f.append(fig)
        f += [
            NextPageTemplate("landscape"),
            PageBreak(),
            stand_heading("Original Swindon low-voltage drawing", 0),
            Paragraph("Drawing 180-100-002.00 · Issue 00 · Sheet 2 of 3", note_style),
            SourcePhoto(self.photo),
        ]
        # Keep each heading with the first rows, allowing a long table to continue on the next page.
        i = len(f) - 1
        while i > 0:
            if isinstance(f[i], LongTable):
                j = i
                while (
                    j and isinstance(f[j - 1], Paragraph) and f[j - 1].getKeepWithNext()
                ):
                    j -= 1
                if j < i:
                    table = f[i]
                    table.wrap(AREA, HEIGHT)
                    req = sum(table._rowHeights[: min(3, len(table._rowHeights))]) + 9
                    for item in f[j:i]:
                        req += (
                            item.wrap(AREA, HEIGHT)[1]
                            + item.getSpaceBefore()
                            + item.getSpaceAfter()
                        )
                        item.keepWithNext = False
                    f.insert(j, CondPageBreak(min(HEIGHT, req)))
                    i = j
            i -= 1
        return f

    def render(self, output):
        for attempt in range(4):
            doc = Guide(str(self.work / "text.pdf"), self)
            doc.build(self.story())
            if doc.pagemap == self.pages:
                break
            self.pages = doc.pagemap.copy()
        else:
            raise RuntimeError("Guide page references did not converge")
        if Counter(f[0] for f in doc.figures) != Counter(self.figure_names):
            raise ValueError("The guide and the printed diagram inventory differ")
        writer = PdfWriter(clone_from=self.work / "text.pdf")
        for name, page, x, y, w, h in doc.figures:
            source = PdfReader(self.work / (name + ".pdf")).pages[0]
            transform = (
                Transformation()
                .scale(
                    w / float(source.mediabox.width), h / float(source.mediabox.height)
                )
                .translate(x, y)
            )
            writer.pages[page - 1].merge_transformed_page(source, transform)
            writer.pages[page - 1].compress_content_streams()
        writer.pdf_header = "%PDF-1.7"
        writer.page_mode = "/UseNone"
        output.parent.mkdir(parents=True, exist_ok=True)
        # Publish a complete file even if a previous build exists or this build fails.
        with NamedTemporaryFile(dir=output.parent, suffix=".pdf", delete=False) as dest:
            temp_output = Path(dest.name)
            try:
                writer.write(dest)
                dest.close()
                temp_output.replace(output)
            finally:
                temp_output.unlink(missing_ok=True)
        writer.close()
        print(f"{output}: {doc.page} pages, {len(doc.figures)} vector diagrams")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--source", type=Path, default=TOOLS.parents[1], help="Source git checkout"
    )
    parser.add_argument(
        "--output", type=Path, default=Path("output/pdf/PM100_Reference_Guide.pdf")
    )
    args = parser.parse_args()
    # Both ReportLab and Cairo consume SOURCE_DATE_EPOCH.
    os.environ["SOURCE_DATE_EPOCH"] = subprocess.check_output(
        ["git", "-C", args.source, "show", "-s", "--format=%ct", "HEAD"], text=True
    ).strip()
    register_fonts()
    with TemporaryDirectory(prefix="pm100-guide-") as folder:
        Layout(args.source, Path(folder)).render(args.output)
