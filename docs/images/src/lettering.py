"""Text as paths in the project font, so that a picture needs no font where it is shown."""

from pathlib import Path

from fontTools.pens.svgPathPen import SVGPathPen
from fontTools.ttLib import TTFont

FONTS = Path(__file__).resolve().parents[3] / "ui" / "public" / "fonts"


class Face:
    def __init__(self, weight: int):
        font = TTFont(FONTS / f"instrument-sans-latin-{weight}-normal.woff2")
        self.weight = weight
        self.unit = font["head"].unitsPerEm
        self.glyphs = font.getGlyphSet()
        self.names = font.getBestCmap()
        self.advances = font["hmtx"]

    def name(self, char: str) -> str:
        if ord(char) not in self.names:
            raise ValueError(f"the font has no glyph for {char!r}")
        return self.names[ord(char)]

    def outline(self, name: str) -> str:
        pen = SVGPathPen(self.glyphs, ntos=lambda v: f"{v:g}")
        self.glyphs[name].draw(pen)
        return pen.getCommands()

    def width(self, text: str, size: float, tracking: float = 0) -> float:
        units = sum(self.advances[self.name(c)][0] for c in text)
        return units * size / self.unit + tracking * max(len(text) - 1, 0)


FACES: dict[int, Face] = {}


def face(weight: int) -> Face:
    if weight not in FACES:
        FACES[weight] = Face(weight)
    return FACES[weight]
