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
"""Generate the architecture figure of the README and the guide: the application on top of AutoAPMS, which connects
BehaviorTree.CPP and ROS 2.

Text is converted to outlines in the AutoAPMS typeface Oxanium (see svg_text.py) and the logo is embedded, so the SVG
renders the same everywhere. Icons from Lucide (ISC license). The figure has no background and comes in two versions:
autoapms_architecture.svg for dark and autoapms_architecture_light.svg for light pages. The guide hosts them, and the
README of this repository loads them from there.

Usage: python3 tools/make_architecture_figure.py [--font Oxanium.ttf] <guide>/src/public/images
"""
import argparse
import pathlib
import re

from make_integration_banner import LOGO_URL, read_source
from svg_text import FONT_HELP, Typeface

W, H = 720, 900

# Replacements for the version on light pages
LIGHT = {
    'fill="#ffffff" fill-opacity="0.045" stroke="#ffffff" stroke-opacity="0.08"': 'fill="#ffffff" stroke="#d5dbe6"',
    'fill="#ffffff" fill-opacity="0.07"': 'fill="#1b2434" fill-opacity="0.07"',  # tags
    "#18202d": "#f6f6f7",  # boxes
    "#2b3648": "#d5dbe6",
    "#1c2535": "#f6f6f7",  # AutoAPMS box
    "#172231": "#f6f6f7",
    "#f1f5f9": "#1b2434",  # text
    "#e2e8f0": "#1b2434",
    "#cbd5e1": "#5d6a80",  # tag text and arrow heads
    "#e0508f": "#c2387a",  # title
    "#2ec4d6": "#148a9c",
    "#f472b6": "#d0488a",  # icons
    "#38bdf8": "#148a9c",
}

ICONS = {
    "gear": '<path d="M12.22 2h-.44a2 2 0 0 0-2 2v.18a2 2 0 0 1-1 1.73l-.43.25a2 2 0 0 1-2 0l-.15-.08a2 2 0 0 0-2.73.73l-.22.38a2 2 0 0 0 .73 2.73l.15.1a2 2 0 0 1 1 1.72v.51a2 2 0 0 1-1 1.74l-.15.09a2 2 0 0 0-.73 2.73l.22.38a2 2 0 0 0 2.73.73l.15-.08a2 2 0 0 1 2 0l.43.25a2 2 0 0 1 1 1.73V20a2 2 0 0 0 2 2h.44a2 2 0 0 0 2-2v-.18a2 2 0 0 1 1-1.73l.43-.25a2 2 0 0 1 2 0l.15.08a2 2 0 0 0 2.73-.73l.22-.39a2 2 0 0 0-.73-2.73l-.15-.08a2 2 0 0 1-1-1.74v-.5a2 2 0 0 1 1-1.74l.15-.09a2 2 0 0 0 .73-2.73l-.22-.38a2 2 0 0 0-2.73-.73l-.15.08a2 2 0 0 1-2 0l-.43-.25a2 2 0 0 1-1-1.73V4a2 2 0 0 0-2-2z"/><circle cx="12" cy="12" r="3"/>',
    "pencil": '<path d="M12 20h9"/><path d="M16.376 3.622a1 1 0 0 1 3.002 3.002L7.368 18.635a2 2 0 0 1-.855.506l-2.872.838a.5.5 0 0 1-.62-.62l.838-2.872a2 2 0 0 1 .506-.854z"/>',
    "code": '<path d="m16 18 6-6-6-6"/><path d="m8 6-6 6 6 6"/>',
    "puzzle": '<path d="M19.439 7.85c-.049.322.059.648.289.878l1.568 1.568c.47.47.706 1.087.706 1.704s-.235 1.233-.706 1.704l-1.611 1.611a.98.98 0 0 1-.837.276c-.47-.07-.802-.48-.968-.925a2.501 2.501 0 1 0-3.214 3.214c.446.166.855.497.925.968a.979.979 0 0 1-.276.837l-1.61 1.61a2.404 2.404 0 0 1-1.705.707 2.402 2.402 0 0 1-1.704-.706l-1.568-1.568a1.026 1.026 0 0 0-.877-.29c-.493.074-.84.504-1.02.968a2.5 2.5 0 1 1-3.237-3.237c.464-.18.894-.527.967-1.02a1.026 1.026 0 0 0-.289-.877l-1.568-1.568A2.402 2.402 0 0 1 1.998 12c0-.617.236-1.234.706-1.704L4.23 8.77c.24-.24.581-.353.917-.303.515.077.877.528 1.073 1.01a2.5 2.5 0 1 0 3.259-3.259c-.482-.196-.933-.558-1.01-1.073-.05-.336.062-.676.303-.917l1.525-1.525A2.402 2.402 0 0 1 12 1.998c.617 0 1.234.236 1.704.706l1.568 1.568c.23.23.556.338.877.29.493-.074.84-.504 1.02-.968a2.5 2.5 0 1 1 3.237 3.237c-.464.18-.894.527-.967 1.02Z"/>',
    "play": '<circle cx="12" cy="12" r="10"/><path d="M10 8.5v7l5.5-3.5z"/>',
    "tree": '<circle cx="18" cy="5" r="3"/><circle cx="6" cy="12" r="3"/><circle cx="18" cy="19" r="3"/><path d="m8.59 13.51 6.83 3.98"/><path d="m15.41 6.51-6.82 3.98"/>',
}


def icon(name, cx, cy, size, stroke="url(#icon)"):
    s = size / 24.0
    return (
        f'<g transform="translate({cx - size / 2:.1f},{cy - size / 2:.1f}) scale({s:.4f})" fill="none" '
        f'stroke="{stroke}" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round">{ICONS[name]}</g>'
    )


def logo_mark(svg, x, y, size):
    """The icon part of the AutoAPMS logo (left of the wordmark)."""
    svg = re.sub(r"<\?xml[^>]*\?>", "", svg)
    svg = re.sub(r"<metadata.*?</metadata>", "", svg, flags=re.S)
    svg = re.sub(r"<sodipodi:namedview.*?(/>|</sodipodi:namedview>)", "", svg, flags=re.S)
    svg = re.sub(r"<text\b.*?</text>", "", svg, flags=re.S)
    svg = re.sub(r'\s(inkscape|sodipodi):[\w-]+="[^"]*"', "", svg)
    svg = re.sub(r'-inkscape-[\w-]+:[^;"]*;?', "", svg)
    svg = re.sub(r"\s+", " ", svg)
    for i in sorted(set(re.findall(r'\sid="([^"]+)"', svg)), key=len, reverse=True):
        svg = re.sub(r'(\sid=")' + re.escape(i) + '"', r"\1lg-" + i + '"', svg)
        svg = re.sub(r"url\(#" + re.escape(i) + r"\)", "url(#lg-" + i + ")", svg)
        svg = re.sub(r'href="#' + re.escape(i) + '"', 'href="#lg-' + i + '"', svg)
    return re.sub(
        r"<svg\b[^>]*>",
        f'<svg x="{x}" y="{y}" width="{size}" height="{size}" viewBox="0 0 650 651" preserveAspectRatio="xMidYMid meet">',
        svg,
        count=1,
    )


def ros_dots(cx, cy, gap, r):
    return "".join(
        f'<circle cx="{cx + (j - 1) * gap}" cy="{cy + (i - 1) * gap}" r="{r}" fill="url(#icon)"/>'
        for i in range(3)
        for j in range(3)
    )


def arrow(x, y1, y2):
    head = 'fill="none" stroke="#cbd5e1" stroke-width="3" stroke-linecap="round" stroke-linejoin="round"'
    return (
        f'<line x1="{x}" y1="{y1 + 12}" x2="{x}" y2="{y2 - 12}" stroke="#94a3b8" stroke-width="3" '
        'stroke-linecap="round"/>'
        f'<path d="M{x - 9} {y1 + 18} L{x} {y1 + 5} L{x + 9} {y1 + 18}" {head}/>'
        f'<path d="M{x - 9} {y2 - 18} L{x} {y2 - 5} L{x + 9} {y2 - 18}" {head}/>'
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--font", help=FONT_HELP)
    parser.add_argument("--logo", default=LOGO_URL, help="AutoAPMS logo SVG (path or URL, default: the guide)")
    parser.add_argument("output", type=pathlib.Path, help="Directory for both files")
    args = parser.parse_args()
    bold, semi = Typeface(args.font, weight=700), Typeface(args.font, weight=600)
    logo = read_source(args.logo).decode()

    def text(face, s, x, y, size, fill="#f1f5f9", anchor="middle", spacing=0.4):
        return face.path(s, x, y, size, fill, anchor, spacing)

    parts = []
    add = parts.append
    # application
    add('<rect x="230" y="36" width="260" height="128" rx="22" fill="#18202d" stroke="#2b3648"/>')
    add(icon("gear", 360, 82, 46, stroke="#e2e8f0"))
    add(text(semi, "Application", 360, 141, 25))
    add(arrow(360, 164, 232))
    # AutoAPMS
    add(
        '<rect x="36" y="232" width="648" height="356" rx="26" fill="url(#core)" stroke="url(#accent)" stroke-width="2.5"/>'
    )
    title_w = bold.width("AutoAPMS", 40, 0)
    logo_size, gap = 64, 12
    x_logo = 360 - (logo_size + gap + title_w) / 2
    add(logo_mark(logo, round(x_logo, 1), 254, logo_size))
    add(text(bold, "AutoAPMS", x_logo + logo_size + gap, 300, 40, "url(#title)", "start", 0))
    tiles = [
        ("pencil", "Resource", "Registration"),
        ("code", "Builder", "API"),
        ("puzzle", "Node/Builder", "Plugins"),
        ("play", "Behavior", "Executor"),
    ]
    tw, tgap, x0 = 140, 16, 60
    for k, (ic, l1, l2) in enumerate(tiles):
        x = x0 + k * (tw + tgap)
        add(
            f'<rect x="{x}" y="346" width="{tw}" height="214" rx="18" fill="#ffffff" fill-opacity="0.045" '
            'stroke="#ffffff" stroke-opacity="0.08"/>'
        )
        add(icon(ic, x + tw / 2, 414, 58))
        size = 18 if semi.width(l1, 18) < tw - 16 else 16
        add(text(semi, l1, x + tw / 2, 490, size, "#e2e8f0"))
        add(text(semi, l2, x + tw / 2, 516, size, "#e2e8f0"))
    add(arrow(196, 588, 656))
    add(arrow(524, 588, 656))
    # BehaviorTree.CPP and ROS 2
    for x, tag, label, kind in [(36, "BEHAVIORTREE.CPP", "Logic", "tree"), (384, "ROS 2", "System", "dots")]:
        tag_w = semi.width(tag, 14, 1.4) + 28
        add(f'<rect x="{x}" y="656" width="300" height="208" rx="22" fill="#18202d" stroke="#2b3648"/>')
        add(f'<rect x="{x + 18}" y="674" width="{tag_w:.1f}" height="30" rx="15" fill="#ffffff" fill-opacity="0.07"/>')
        add(text(semi, tag, x + 18 + tag_w / 2, 694, 14, "#cbd5e1", spacing=1.4))
        add(icon("tree", x + 150, 768, 70) if kind == "tree" else ros_dots(x + 150, 768, 26, 9))
        add(text(semi, label, x + 150, 840, 24))

    svg = f"""<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" width="{W}" height="{H}" viewBox="0 0 {W} {H}" role="img" aria-label="AutoAPMS architecture: the application sits on AutoAPMS, which connects BehaviorTree.CPP and ROS 2">
  <defs>
    <linearGradient id="core" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#1c2535"/><stop offset="1" stop-color="#172231"/></linearGradient>
    <linearGradient id="accent" x1="0" y1="0" x2="1" y2="0"><stop offset="0" stop-color="#c2387a"/><stop offset="1" stop-color="#22a6b8"/></linearGradient>
    <linearGradient id="title" gradientUnits="userSpaceOnUse" x1="{x_logo + logo_size + gap:.0f}" y1="0" x2="{x_logo + logo_size + gap + title_w:.0f}" y2="0"><stop offset="0" stop-color="#e0508f"/><stop offset="1" stop-color="#2ec4d6"/></linearGradient>
    <linearGradient id="icon" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#f472b6"/><stop offset="1" stop-color="#38bdf8"/></linearGradient>
  </defs>
"""
    svg += "".join(f"  {p}\n" for p in parts) + "</svg>\n"
    svg = "\n".join(line.rstrip() for line in svg.splitlines()) + "\n"
    (args.output / "autoapms_architecture.svg").write_text(svg)
    for dark, light in LIGHT.items():
        svg = svg.replace(dark, light)
    (args.output / "autoapms_architecture_light.svg").write_text(svg)


if __name__ == "__main__":
    main()
