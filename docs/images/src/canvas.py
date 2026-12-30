"""One SVG picture: a white rounded sheet, shapes and lettering."""

from pathlib import Path
from xml.sax.saxutils import escape

from lettering import face
from tokens import INK, LINE, WHITE

IMAGES = Path(__file__).resolve().parents[1]
README_WIDTH = 830
SMALLEST_SHOWN = 11


class Canvas:
    def __init__(self, width: int, height: int, title: str, description: str):
        self.width, self.height = width, height
        self.title, self.description = title, description
        self.parts: list[str] = []
        self.defs: list[str] = []
        self.glyphs: dict[str, str] = {}
        self.style = ""

    def add(self, markup: str) -> None:
        self.parts.append(markup)

    def rect(self, x, y, w, h, r=12, fill=WHITE, stroke="none", sw=1.5, extra=""):
        self.add(
            f'<rect x="{x:g}" y="{y:g}" width="{w:g}" height="{h:g}" rx="{r:g}" fill="{fill}" '
            f'stroke="{stroke}" stroke-width="{sw:g}" {extra}/>'
        )

    def line(self, x1, y1, x2, y2, stroke=LINE, sw=1.5, extra=""):
        self.add(
            f'<path d="M{x1:.1f} {y1:.1f}L{x2:.1f} {y2:.1f}" stroke="{stroke}" '
            f'stroke-width="{sw:g}" fill="none" stroke-linecap="round" {extra}/>'
        )

    def path(self, d, stroke="none", sw=1.5, fill="none", extra=""):
        self.add(
            f'<path d="{d}" stroke="{stroke}" stroke-width="{sw:g}" fill="{fill}" '
            f'stroke-linecap="round" stroke-linejoin="round" {extra}/>'
        )

    def circle(self, x, y, r, fill=WHITE, stroke="none", sw=1.5, extra=""):
        self.add(
            f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:g}" fill="{fill}" stroke="{stroke}" '
            f'stroke-width="{sw:g}" {extra}/>'
        )

    def text(self, x, y, text, size=18, weight=400, fill=INK, anchor="start", tracking=0.0):
        """Draws one line with its baseline at y. Returns its width."""
        shown = size * min(README_WIDTH / self.width, 1)
        if shown < SMALLEST_SHOWN:
            raise ValueError(f"{text!r} would be {shown:.1f} px high in a README")
        font = face(weight)
        width = font.width(text, size, tracking)
        x -= {"start": 0, "middle": width / 2, "end": width}[anchor]
        if x < 4 or x + width > self.width - 4:
            raise ValueError(f"{text!r} leaves the sheet")
        scale = size / font.unit
        uses, pen = [], 0.0
        for char in text:
            name = font.name(char)
            if char != " ":
                key = f"g{weight}_{ord(char)}"
                self.glyphs.setdefault(key, font.outline(name))
                uses.append(f'<use href="#{key}" x="{pen:g}"/>')
            pen += font.advances[name][0] + tracking / scale
        self.add(
            f'<g fill="{fill}" transform="translate({x:.2f} {y:.2f}) scale({scale:.5f} {-scale:.5f})">'
            + "".join(uses)
            + "</g>"
        )
        return width

    def lines(self, x, y, texts, size=18, leading=1.4, **options):
        for i, text in enumerate(texts):
            self.text(x, y + i * size * leading, text, size, **options)

    def pill(self, x, y, text, fill, ink, size=17, weight=500, anchor="start", dot=None):
        """A small tag whose middle line is at y."""
        width = face(weight).width(text, size) + size * 1.5 + (size * 0.9 if dot else 0)
        x -= {"start": 0, "middle": width / 2, "end": width}[anchor]
        self.rect(x, y - size * 0.95, width, size * 1.9, r=size * 0.95, fill=fill)
        start = x + size * 0.75
        if dot:
            self.circle(start + size * 0.22, y, size * 0.24, fill=dot)
            start += size * 0.9
        self.text(start, y + size * 0.35, text, size, weight, fill=ink)
        return width

    def save(self, name: str) -> None:
        glyphs = "".join(f'<path id="{k}" d="{d}"/>' for k, d in sorted(self.glyphs.items()))
        svg = (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.width}" height="{self.height}" '
            f'viewBox="0 0 {self.width} {self.height}" role="img" aria-labelledby="t d">'
            f'<title id="t">{escape(self.title)}</title><desc id="d">{escape(self.description)}</desc>'
            f"<defs>{glyphs}{''.join(self.defs)}</defs>"
            + (f"<style>{self.style}</style>" if self.style else "")
            + f'<rect x="0.75" y="0.75" width="{self.width - 1.5}" height="{self.height - 1.5}" '
            f'rx="18" fill="{WHITE}" stroke="{LINE}" stroke-width="1.5"/>'
            + "".join(self.parts)
            + "</svg>\n"
        )
        if len(svg.encode()) > 300_000:
            raise ValueError(f"{name} is larger than 300 KB")
        (IMAGES / name).write_text(svg)
        print(f"{name}: {len(svg) // 1024} KB")
