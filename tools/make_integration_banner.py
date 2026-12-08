#!/usr/bin/env python3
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
"""Generate the README banner of an AutoAPMS integration repository.

The banner shows the AutoAPMS logo on the left and the title, a subtitle and a few chips on the right. With --icon,
the brand icon of the integrated framework is placed on a light tile between the two.

GitHub does not load external resources in SVG images, so the logo and the icon are embedded in the SVG.

Example:
  python3 tools/make_integration_banner.py \\
    --title "Nav2 Navigators" --subtitle "AutoAPMS behaviors inside the Nav2 BT Navigator" \\
    --chip NavigateToPose --chip "Any behavior" --chip "Nav2 BT nodes" \\
    --icon https://raw.githubusercontent.com/ros-navigation/navigation2/main/doc/nav2_logo.png \\
    -o docs/banner.svg
"""
import argparse
import base64
import html
import mimetypes
import pathlib
import re
import sys
import urllib.request

LOGO_URL = "https://autoapms.github.io/auto-apms-guide/logo/autoapms_logo.svg"
LOGO_VIEWBOX = "0 0 2338.641 650.87138"
LOGO_ASPECT = 650.87138 / 2338.641

WIDTH, HEIGHT = 1280, 320
RIGHT_EDGE = 1240
CHIP_STYLES = [("#c2387a", 0.28), ("#7a6aa0", 0.32), ("#22a6b8", 0.28)]


def read_source(src: str) -> bytes:
    if re.match(r"https?://", src):
        return urllib.request.urlopen(src).read()
    return pathlib.Path(src).read_bytes()


def text_width(text: str, font_size: float, factor: float) -> float:
    """Rough rendered width; banners are viewed with different fonts, so keep some margin."""
    return len(text) * font_size * factor


def inline_logo(svg: str, x: float, y: float, width: float) -> str:
    svg = re.sub(r"<\?xml[^>]*\?>", "", svg)
    svg = re.sub(r"<metadata.*?</metadata>", "", svg, flags=re.S)
    svg = re.sub(r"<sodipodi:namedview.*?(/>|</sodipodi:namedview>)", "", svg, flags=re.S)
    svg = re.sub(r"<text\b.*?</text>", "", svg, flags=re.S)  # hidden font-based copies of the wordmark
    svg = re.sub(r'\s(inkscape|sodipodi):[\w-]+="[^"]*"', "", svg)
    svg = re.sub(r'-inkscape-[\w-]+:[^;"]*;?', "", svg)
    svg = re.sub(r"\s+", " ", svg)
    height = width * LOGO_ASPECT
    svg = re.sub(
        r"<svg\b[^>]*>",
        f'<svg x="{x:g}" y="{y:g}" width="{width:g}" height="{height:.1f}" viewBox="{LOGO_VIEWBOX}" '
        'preserveAspectRatio="xMidYMid meet">',
        svg,
        count=1,
    )
    # prefix ids so they cannot clash with the banner's own ids
    for i in sorted(set(re.findall(r'\sid="([^"]+)"', svg)), key=len, reverse=True):
        svg = re.sub(r'(\sid=")' + re.escape(i) + '"', r"\1logo-" + i + '"', svg)
        svg = re.sub(r"url\(#" + re.escape(i) + r"\)", "url(#logo-" + i + ")", svg)
        svg = re.sub(r'href="#' + re.escape(i) + '"', 'href="#logo-' + i + '"', svg)
    return svg


def icon_data_uri(src: str) -> str:
    data = read_source(src)
    mime = mimetypes.guess_type(re.sub(r"\?.*$", "", src))[0]
    if mime is None:
        mime = "image/svg+xml" if data.lstrip().startswith(b"<") else "image/png"
    return f"data:{mime};base64,{base64.b64encode(data).decode()}"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--title", required=True, help="Title, shown in the AutoAPMS gradient")
    parser.add_argument("--subtitle", default="", help="One line below the title")
    parser.add_argument("--chip", action="append", default=[], help="Short label below the subtitle (repeatable)")
    parser.add_argument("--icon", help="Brand icon of the integrated framework (SVG, PNG or JPEG; path or URL)")
    parser.add_argument(
        "--icon-tile", default="#f8fafc", help="Tile color behind the icon, or 'none' (default: %(default)s)"
    )
    parser.add_argument("--logo", default=LOGO_URL, help="AutoAPMS logo SVG (path or URL, default: the guide)")
    parser.add_argument("-o", "--output", required=True, help="Output SVG file")
    args = parser.parse_args()

    logo_svg = read_source(args.logo).decode()

    # Horizontal layout: [logo] | [icon] title/subtitle/chips
    if args.icon:
        logo_x, logo_w, divider_x = 48, 440, 528
        tile_x, tile_y, tile_size = 564, 92, 136
        text_x = tile_x + tile_size + 32
    else:
        logo_x, logo_w, divider_x = 56, 520, 628
        text_x = divider_x + 40
    available = RIGHT_EDGE - text_x
    logo_y = 160 - logo_w * LOGO_ASPECT / 2

    title_size = 60.0
    while title_size > 36 and text_width(args.title, title_size, 0.52) > available:
        title_size -= 2
    subtitle_size = 24.0
    while subtitle_size > 16 and text_width(args.subtitle, subtitle_size, 0.5) > available:
        subtitle_size -= 1
    title_w = min(text_width(args.title, title_size, 0.52), available)

    chips = []
    chip_x = text_x
    for idx, label in enumerate(args.chip):
        w = round(text_width(label, 16, 0.5) + 32)
        if chip_x + w > RIGHT_EDGE:
            print(f"warning: chip '{label}' does not fit and is left out", file=sys.stderr)
            break
        color, opacity = CHIP_STYLES[idx % len(CHIP_STYLES)]
        chips.append(
            f'      <rect x="{chip_x}" y="222" width="{w}" height="32" rx="16" fill="{color}" fill-opacity="{opacity}"/>\n'
            f'      <text x="{chip_x + w / 2:g}" y="243" text-anchor="middle">{html.escape(label)}</text>'
        )
        chip_x += w + 12

    icon = ""
    if args.icon:
        pad = 14
        if args.icon_tile != "none":
            icon += (
                f'  <rect x="{tile_x}" y="{tile_y}" width="{tile_size}" height="{tile_size}" rx="24" '
                f'fill="{args.icon_tile}" stroke="#2b3648" stroke-width="2"/>\n'
            )
        icon += (
            f'  <image x="{tile_x + pad}" y="{tile_y + pad}" width="{tile_size - 2 * pad}" '
            f'height="{tile_size - 2 * pad}" preserveAspectRatio="xMidYMid meet" '
            f'href="{icon_data_uri(args.icon)}"/>\n'
        )

    subtitle = ""
    if args.subtitle:
        subtitle = (
            f'    <text x="{text_x + 2}" y="196" font-size="{subtitle_size:g}" fill="#94a3b8">'
            f"{html.escape(args.subtitle)}</text>\n"
        )
    chips_group = ""
    if chips:
        chips_group = '    <g font-size="16" fill="#e2e8f0">\n' + "\n".join(chips) + "\n    </g>\n"

    banner = f"""<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" width="{WIDTH}" height="{HEIGHT}" viewBox="0 0 {WIDTH} {HEIGHT}">
  <defs>
    <linearGradient id="bg" x1="0" y1="0" x2="1" y2="1">
      <stop offset="0" stop-color="#0d1117"/>
      <stop offset="1" stop-color="#141c2b"/>
    </linearGradient>
    <linearGradient id="accent" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0" stop-color="#c2387a"/>
      <stop offset="1" stop-color="#22a6b8"/>
    </linearGradient>
    <linearGradient id="accent-title" gradientUnits="userSpaceOnUse" x1="{text_x}" y1="0" x2="{text_x + title_w:.0f}" y2="0">
      <stop offset="0" stop-color="#e0508f"/>
      <stop offset="1" stop-color="#2ec4d6"/>
    </linearGradient>
    <clipPath id="card"><rect x="1" y="1" width="{WIDTH - 2}" height="{HEIGHT - 2}" rx="24"/></clipPath>
    <pattern id="bits" width="40" height="40" patternUnits="userSpaceOnUse">
      <circle cx="4" cy="4" r="1.6" fill="#ffffff" fill-opacity="0.07"/>
    </pattern>
  </defs>
  <rect x="1" y="1" width="{WIDTH - 2}" height="{HEIGHT - 2}" rx="24" fill="url(#bg)" stroke="#2b3648" stroke-width="2"/>
  <rect x="{divider_x}" y="1" width="{WIDTH - 2 - divider_x}" height="{HEIGHT - 2}" rx="24" fill="url(#bits)"/>
  <rect x="1" y="{HEIGHT - 14}" width="{WIDTH - 2}" height="14" fill="url(#accent)" opacity="0.85" clip-path="url(#card)"/>
  {inline_logo(logo_svg, logo_x, logo_y, logo_w)}
  <rect x="{divider_x}" y="92" width="3" height="136" rx="1.5" fill="url(#accent)"/>
{icon}  <g font-family="'Segoe UI', 'Helvetica Neue', Helvetica, Arial, sans-serif">
    <text x="{text_x}" y="150" font-size="{title_size:g}" font-weight="700" fill="url(#accent-title)" letter-spacing="-1">{html.escape(args.title)}</text>
{subtitle}{chips_group}  </g>
</svg>
"""
    banner = "\n".join(line.rstrip() for line in banner.splitlines()) + "\n"
    out = pathlib.Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(banner)
    print(f"wrote {out} ({len(banner)} bytes)")


if __name__ == "__main__":
    main()
