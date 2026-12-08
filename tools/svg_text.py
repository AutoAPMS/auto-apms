# Copyright 2026 Robin Müller
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Text as SVG outlines in the AutoAPMS typeface, shared by the scripts that draw the README graphics.

AutoAPMS graphics use Oxanium (SIL Open Font License). Converting text to paths keeps the SVGs independent of
installed fonts, which matters because GitHub renders SVG images without web fonts.
"""
import io
import pathlib
import urllib.request

from fontTools.pens.svgPathPen import SVGPathPen
from fontTools.pens.transformPen import TransformPen
from fontTools.ttLib import TTFont
from fontTools.varLib.instancer import instantiateVariableFont

FONT_URL = "https://raw.githubusercontent.com/google/fonts/main/ofl/oxanium/Oxanium%5Bwght%5D.ttf"
FONT_HELP = "Oxanium variable font (default: download from Google Fonts)"

_FONT_CACHE = {}


class Typeface:
    def __init__(self, source=None, weight=560):
        key = source or FONT_URL
        if key not in _FONT_CACHE:
            _FONT_CACHE[key] = pathlib.Path(source).read_bytes() if source else urllib.request.urlopen(FONT_URL).read()
        font = TTFont(io.BytesIO(_FONT_CACHE[key]))
        self.font = instantiateVariableFont(font, {"wght": weight}) if "fvar" in font else font
        self.glyphs = self.font.getGlyphSet()
        self.cmap = self.font.getBestCmap()
        self.upm = self.font["head"].unitsPerEm
        self.hmtx = self.font["hmtx"]

    def _names(self, text):
        return [self.cmap.get(ord(c), "space") for c in text]

    def width(self, text, size, spacing=0.8):
        names = self._names(text)
        return sum(self.hmtx[n][0] for n in names) * size / self.upm + spacing * max(len(names) - 1, 0)

    def path(self, text, x, y, size, fill, anchor="middle", spacing=0.8):
        """One <path> with the outlines of text; y is the baseline."""
        scale = size / self.upm
        width = self.width(text, size, spacing)
        cx = x - {"start": 0, "middle": width / 2, "end": width}[anchor]
        parts = []
        for n in self._names(text):
            pen = SVGPathPen(self.glyphs, ntos=lambda v: f"{v:.2f}".rstrip("0").rstrip("."))
            self.glyphs[n].draw(TransformPen(pen, (scale, 0, 0, -scale, cx, y)))
            parts.append(pen.getCommands())
            cx += self.hmtx[n][0] * scale + spacing
        return f'<path d="{" ".join(p for p in parts if p)}" fill="{fill}"/>'
