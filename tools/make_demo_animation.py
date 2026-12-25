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
"""Generate the overview animation of the README and the guide: a minimal, abstract loop of the AutoAPMS idea.

- Plugins everywhere: build handlers and node plugins plug into the framework; the build handler is the
  adapter between requests and the executor.
- Online requests: a compact behavior request travels to the build handler at runtime.
- Composability: the build handler assembles a behavior tree from node plugins, including a nested behavior, and the
  executor runs it while the leaves act through ROS 2.
- Your code: the first cycle uses only built-in plugins (grey). In the second cycle an application-specific build
  handler and node plugins (solid gradient) take the same slots, and your nested behavior joins the tree as one
  block, because behavior trees compose like nodes. The built-in executor runs both behavior trees.

The visual language follows the AutoAPMS logo: circuit traces with dot terminals and the pink to teal gradient, with the
Oxanium typeface (SIL Open Font License). Labels are converted to outlines, so the SVG does not depend on
installed fonts. The animation uses SMIL only, so it plays in GitHub READMEs. It has no background and comes in two
versions: autoapms_demo_stage.svg for dark and autoapms_demo_stage_light.svg for light pages. The guide hosts them, and
the README of this repository loads them from there.

Usage: python3 tools/make_demo_animation.py [--font Oxanium.ttf] <guide>/src/public/images
Without --font the font is downloaded from the Google Fonts repository.
"""
import argparse
import pathlib

from svg_text import FONT_HELP, Typeface

W, H = 1200, 430
CYCLE = 7.0
DUR = 2 * CYCLE

BUILTIN = "#93a1b6"
YOURS = "url(#accent)"
TRACE, MUTED, LABEL = "#2c3953", "#445472", "#7f8da6"
TILE_FILL = "#121a28"
DOT = "#2fcce0"

# Replacements for the version on light pages. Other white parts are on tiles with the gradient and stay white
LIGHT = {
    BUILTIN: "#5d6a80",
    LABEL: "#5d6a80",
    MUTED: "#94a1b6",
    TRACE: "#c9d1de",
    DOT: "#06859b",
    TILE_FILL: "#f6f6f7",
    "#111a28": "#f6f6f7",  # build handler
    "#0f1622": "#ffffff",  # executor
    "#0d131e": "#ffffff",  # slot of the build handler
    "#e2e8f0": "#1b2434",  # active nested behavior
    ";#ffffff;": ";#1b2434;",  # active node
    'rx="9" fill="none" stroke="#ffffff"': 'rx="9" fill="none" stroke="#1b2434"',  # active block
}

TILE = 38  # node plugin tile size
STROKE = 2.6
LABEL_SIZE = 20

MID_Y = 250
SENDER_X = 78
EXECUTOR = (470, 128, 470, 244)  # x, y, w, h of the executor slot
HANDLER = (EXECUTOR[0] - 70, 180, 140, 140)  # straddles the left edge of the executor: the adapter between both
BUS_X = 1060

# node plugin palette, centered above the executor: (x, y, tint, glyph)
_EX_CX = EXECUTOR[0] + EXECUTOR[2] / 2
_KINDS = [
    (BUILTIN, "circle"),
    (BUILTIN, "triangle"),
    (BUILTIN, "square"),
    (BUILTIN, "diamond"),
    (YOURS, "ring"),  # application-specific nodes, only in the second cycle
    (YOURS, "bar"),
]
PALETTE = [(_EX_CX + (i - 2.5) * 54, 84, tint, kind) for i, (tint, kind) in enumerate(_KINDS)]
USER_TILES = {4, 5}


# --- animation helpers ---------------------------------------------------------------------------------------------
def _normalized(points):
    pts = sorted(points, key=lambda p: p[0])
    if pts[0][0] > 0:
        pts.insert(0, (0, pts[0][1]))
    if pts[-1][0] < DUR:
        pts.append((DUR, pts[-1][1]))
    clean = []
    for t, v in pts:
        if clean and t <= clean[-1][0]:
            t = clean[-1][0] + 0.001
        clean.append((t, v))
    return clean


def animate(attr, points, mode="linear"):
    pts = _normalized(points)
    return (
        f'<animate attributeName="{attr}" dur="{DUR}s" repeatCount="indefinite" calcMode="{mode}" '
        f'keyTimes="{";".join(f"{t / DUR:.4f}" for t, _ in pts)}" values="{";".join(str(v) for _, v in pts)}"/>'
    )


def translate(points):
    pts = _normalized(points)
    return (
        f'<animateTransform attributeName="transform" type="translate" dur="{DUR}s" repeatCount="indefinite" '
        f'keyTimes="{";".join(f"{t / DUR:.4f}" for t, _ in pts)}" '
        f'values="{";".join(f"{x} {y}" for _, (x, y) in pts)}"/>'
    )


def window(t0, t1, d=0.3):
    return [(0, 0), (t0, 0), (t0 + d, 1), (t1, 1), (t1 + d, 0)]


def pulse(path, t, d, r=4.5):
    """A signal dot travelling along a trace between t and t + d."""
    timing = f'keyPoints="0;0;1;1" keyTimes="0;{t / DUR:.4f};{(t + d) / DUR:.4f};1" calcMode="linear"'
    return "".join(
        f'<circle r="{rr}" fill="{DOT}" opacity="0"{extra}>'
        f'<animateMotion dur="{DUR}s" repeatCount="indefinite" path="{path}" {timing}/>'
        + animate("opacity", [(0, 0), (t, 0), (t + 0.01, 1), (t + d, 1), (t + d + 0.05, 0)])
        + "</circle>"
        for rr, extra in [(r * 2, ' filter="url(#glow)" fill-opacity="0.7"'), (r, "")]
    )


# --- shapes --------------------------------------------------------------------------------------------------------
def glyph(kind, x, y, color):
    s = TILE / 28  # glyphs are designed for 28 px tiles
    if kind == "circle":
        return f'<circle cx="{x}" cy="{y}" r="{5.5 * s}" fill="{color}"/>'
    if kind == "triangle":
        return (
            f'<path d="M{x} {y - 6.5 * s} L{x + 6.5 * s} {y + 5.5 * s} L{x - 6.5 * s} {y + 5.5 * s} Z" fill="{color}"/>'
        )
    if kind == "square":
        return f'<rect x="{x - 5.5 * s}" y="{y - 5.5 * s}" width="{11 * s}" height="{11 * s}" fill="{color}"/>'
    if kind == "diamond":
        return f'<path d="M{x} {y - 7 * s} L{x + 7 * s} {y} L{x} {y + 7 * s} L{x - 7 * s} {y} Z" fill="{color}"/>'
    if kind == "ring":
        return f'<circle cx="{x}" cy="{y}" r="{5.5 * s}" fill="none" stroke="{color}" stroke-width="{2.6 * s}"/>'
    return f'<rect x="{x - 8 * s}" y="{y - 3 * s}" width="{16 * s}" height="{6 * s}" fill="{color}"/>'


def tile(x, y, tint, kind, extra="", size=TILE):
    """Built-in plugins are dark with a grey outline, your plugins are solid gradient with a white glyph."""
    if tint == YOURS:
        fill, stroke, glyph_color = "url(#accent)", "url(#accent)", "#ffffff"
    else:
        fill, stroke, glyph_color = TILE_FILL, tint, tint
    return (
        f'<rect x="{x - size / 2}" y="{y - size / 2}" width="{size}" height="{size}" rx="6" fill="{fill}" '
        f'stroke="{stroke}" stroke-width="{STROKE}">{extra}</rect>' + glyph(kind, x, y, glyph_color)
    )


def brackets(x, y, w, h, color=MUTED, arm=20):
    """Corner brackets marking a plugin slot (like a component footprint)."""
    d = (
        f"M{x} {y + arm} V{y} H{x + arm} M{x + w - arm} {y} H{x + w} V{y + arm} "
        f"M{x + w} {y + h - arm} V{y + h} H{x + w - arm} M{x + arm} {y + h} H{x} V{y + h - arm}"
    )
    return f'<path d="{d}" stroke="{color}" stroke-width="{STROKE}" fill="none"/>'


def trace(d, terminals=()):
    out = f'<path d="{d}" stroke="{TRACE}" stroke-width="{STROKE}" fill="none" stroke-linejoin="round"/>'
    for tx, ty in terminals:
        out += f'<circle cx="{tx}" cy="{ty}" r="4.5" fill="{TRACE}"/>'
    return out


def ros_mark(x, y, color, r=4.2, gap=12.5):
    """The nine dots of the ROS logo."""
    return "".join(
        f'<circle cx="{x + (i - 1) * gap}" cy="{y + (j - 1) * gap}" r="{r}" fill="{color}"/>'
        for i in range(3)
        for j in range(3)
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--font", help=FONT_HELP)
    parser.add_argument("output", type=pathlib.Path, help="Directory for both files")
    args = parser.parse_args()
    face = Typeface(args.font)

    out = []
    add = out.append

    def label(x, y, text, anchor="middle", size=LABEL_SIZE, fill=LABEL):
        add("  " + face.path(text.upper(), x, y, size, fill, anchor, spacing=2.2))

    add(
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" role="img" '
        'aria-label="AutoAPMS: an online request reaches a build handler plugin, the adapter to the executor; it composes a '
        "behavior tree from node plugins and a nested behavior that joins as one block, the executor runs it and the leaves act through "
        'ROS 2. First with built-in plugins, then with an application-specific build handler and nodes.">'
    )
    add(
        """  <defs>
    <linearGradient id="accent" x1="0" y1="0" x2="1" y2="1">
      <stop offset="0" stop-color="#d0488a"/>
      <stop offset="1" stop-color="#22b6c8"/>
    </linearGradient>
    <filter id="glow" x="-100%" y="-100%" width="300%" height="300%"><feGaussianBlur stdDeviation="3"/></filter>
  </defs>"""
    )

    hx, hy, hw, hh = HANDLER
    ex, ey, ew, eh = EXECUTOR

    # legend
    add("  " + tile(54, 42, BUILTIN, "circle"))
    label(84, 49, "built in", "start", 18)
    add("  " + tile(54, 88, YOURS, "ring"))
    label(84, 95, "your code", "start", 18)

    # online request: client and trace to the build handler
    add(f'  <circle cx="{SENDER_X}" cy="{MID_Y}" r="11" fill="none" stroke="{MUTED}" stroke-width="{STROKE}"/>')
    add(f'  <circle cx="{SENDER_X}" cy="{MID_Y}" r="4" fill="{MUTED}"/>')
    wire = f"M{SENDER_X + 11} {MID_Y} H150 L175 {MID_Y + 25} H245 L270 {MID_Y} H{hx}"
    add("  " + trace(wire, [(hx - 5, MID_Y)]))
    label((SENDER_X + hx) / 2 + 10, MID_Y + 68, "online request")

    label(hx - 18, MID_Y - 34, "build handler", "end")

    # node plugin palette, centered above the executor
    for i, (x, y, tint, kind) in enumerate(PALETTE):
        if i in USER_TILES:
            add("  " + brackets(x - TILE / 2, y - TILE / 2, TILE, TILE, TRACE, 9))
            add(
                '  <g opacity="0">'
                + animate("opacity", window(CYCLE + 0.1, DUR - 0.5))
                + translate(
                    [
                        (0, (0, -50)),
                        (CYCLE + 0.1, (0, -50)),
                        (CYCLE + 0.6, (0, 0)),
                        (DUR - 0.5, (0, 0)),
                        (DUR, (0, -50)),
                    ]
                )
                + tile(x, y, tint, kind)
                + "</g>"
            )
        else:
            add("  " + tile(x, y, tint, kind))
    label(_EX_CX, PALETTE[0][1] - TILE / 2 - 14, "behavior trees & nodes")

    # executor (built-in in both cycles) and the ROS 2 bus
    add("  " + brackets(ex, ey, ew, eh))
    add(
        f'  <rect x="{ex + 9}" y="{ey + 9}" width="{ew - 18}" height="{eh - 18}" rx="7" fill="#0f1622" '
        f'stroke="{BUILTIN}" stroke-width="{STROKE}"/>'
    )
    label(ex + ew / 2, ey + eh + 40, "executor")
    add("  " + trace(f"M{BUS_X} {ey + 12} V{ey + eh - 12}", [(BUS_X, ey + 12), (BUS_X, ey + eh - 12)]))
    add("  " + ros_mark(BUS_X + 70, MID_Y, "#7f8da6"))
    label(BUS_X + 70, MID_Y + 54, "ROS 2")

    # build handler slot across the left edge of the executor
    add(f'  <rect x="{hx}" y="{hy}" width="{hw}" height="{hh}" fill="#0d131e"/>')
    add("  " + brackets(hx, hy, hw, hh))

    def plugin_module(x, y, w, h, tint, inner, t_in, t_out, from_dy):
        add(
            '  <g opacity="0">'
            + animate("opacity", window(t_in, t_out))
            + translate(
                [
                    (0, (0, from_dy)),
                    (t_in, (0, from_dy)),
                    (t_in + 0.5, (0, 0)),
                    (t_out, (0, 0)),
                    (t_out + 0.4, (0, from_dy)),
                ]
            )
            + f'<rect x="{x + 11}" y="{y + 11}" width="{w - 22}" height="{h - 22}" rx="7" fill="#111a28" '
            f'stroke="{tint}" stroke-width="3"/>'
            + (
                f'<rect x="{x + 11}" y="{y + 11}" width="{w - 22}" height="{h - 22}" rx="7" fill="url(#accent)" '
                'fill-opacity="0.9"/>'
                if tint == YOURS
                else ""
            )
            + f"{inner}</g>"
        )

    def run_cycle(t0, handler_tint, handler_inner, layout):
        t_out = t0 + CYCLE - 0.5
        plugin_module(hx, hy, hw, hh, handler_tint, handler_inner, t0 + 0.1, t_out, -70)

        # the online request travels to the build handler
        t_s0, t_s1 = t0 + 0.9, t0 + 2.0
        add("  " + pulse(wire, t_s0, t_s1 - t_s0, 5.5))
        add(
            f'  <rect x="{hx + 11}" y="{hy + 11}" width="{hw - 22}" height="{hh - 22}" rx="7" fill="{DOT}" opacity="0" '
            'filter="url(#glow)">'
            + animate("opacity", [(0, 0), (t_s1, 0), (t_s1 + 0.2, 0.3), (t_s1 + 0.9, 0)])
            + "</rect>"
        )

        # composition: node plugins fly from the palette into the executor and form a tree (left to right)
        t_b = t_s1 + 0.3
        run_t = t_b + 1.3
        step = 0.42
        parents = {a for a, _ in layout["edges"]}
        block = layout.get("block")  # a nested behavior that arrives as one custom block
        in_block = set(block[4]) if block else set()
        for x0, y0, x1, y1, members in layout["boxes"]:
            k0 = min(layout["order"].index(m) for m in members)
            k1 = max(layout["order"].index(m) for m in members)
            add(
                f'  <rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" rx="7" fill="none" stroke="{MUTED}" '
                f'stroke-width="{STROKE}" stroke-dasharray="6 5" opacity="0">'
                + animate("opacity", window(t_b + 0.5, t_out - 0.2))
                + animate(
                    "stroke", [(0, MUTED), (run_t + k0 * step, "#e2e8f0"), (run_t + (k1 + 1) * step, MUTED)], "discrete"
                )
                + "</rect>"
            )
        root_x = min(x for x, _ in layout["tiles"].values())
        add(
            f'  <path d="M{hx + hw - 11} {MID_Y} H{root_x - TILE / 2}" stroke="{MUTED}" stroke-width="{STROKE}" '
            f'opacity="0">' + animate("opacity", window(t_b + 0.9, t_out - 0.2)) + "</path>"
        )

        def edge_path(a, b):
            (xa, ya), (xb, yb) = layout["tiles"][a], layout["tiles"][b]
            mid = (xa + xb) / 2
            return f"M{xa + TILE / 2} {ya} H{mid} V{yb} H{xb - TILE / 2}"

        for a, b in layout["edges"]:
            if a in in_block:
                continue
            add(
                f'  <path d="{edge_path(a, b)}" stroke="{MUTED}" stroke-width="{STROKE}" fill="none" opacity="0">'
                + animate("opacity", window(t_b + 0.9, t_out - 0.2))
                + "</path>"
            )
        for key, (tx, ty) in layout["tiles"].items():
            if key in in_block and key not in parents:  # leaves of the block act through ROS 2 as well
                add(
                    f'  <path d="M{tx + TILE / 2} {ty} H{BUS_X}" stroke="{TRACE}" stroke-width="2" '
                    'stroke-dasharray="3 6" opacity="0">'
                    + animate("opacity", window(t_b + 0.9, t_out - 0.2))
                    + "</path>"
                )
        if block:
            x0, y0, x1, y1, members = block
            k0 = min(layout["order"].index(m) for m in members)
            k1 = max(layout["order"].index(m) for m in members)
            t_in = t_b + 0.6  # after the loose tiles have landed
            inner = (
                f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" rx="9" fill="url(#accent)" '
                f'stroke="url(#accent)" stroke-width="{STROKE}"/>'
                f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" rx="9" fill="none" stroke="#ffffff" '
                f'stroke-width="{STROKE}" opacity="0">'
                + animate("opacity", [(0, 0), (run_t + k0 * step, 1), (run_t + (k1 + 1) * step, 0)], "discrete")
                + "</rect>"
            )
            for a, b in layout["edges"]:
                if a in in_block:
                    inner += f'<path d="{edge_path(a, b)}" stroke="#ffffff" stroke-width="{STROKE}" fill="none"/>'
            for key in members:
                tx, ty = layout["tiles"][key]
                t_act = run_t + layout["order"].index(key) * step
                lit = animate("fill-opacity", [(0, 0.16), (t_act, 0.55), (t_act + step - 0.02, 0.16)], "discrete")
                inner += (
                    f'<rect x="{tx - TILE / 2}" y="{ty - TILE / 2}" width="{TILE}" height="{TILE}" rx="6" '
                    f'fill="#ffffff" fill-opacity="0.16" stroke="#ffffff" stroke-width="{STROKE}">{lit}</rect>'
                    + glyph(PALETTE[key[0]][3], tx, ty, "#ffffff")
                )
            add(
                '  <g opacity="0">'
                + animate("opacity", window(t_in, t_out - 0.2, 0.2))
                + translate([(0, (0, -60)), (t_in, (0, -60)), (t_in + 0.6, (0, 0))])
                + inner
                + "</g>"
            )
        for i, (key, (tx, ty)) in enumerate(layout["tiles"].items()):
            px, py, tint, kind = PALETTE[key[0]]
            fly0 = t_b + i * 0.08
            t_act = run_t + layout["order"].index(key) * step
            if key in in_block:
                if key not in parents:
                    add("  " + pulse(f"M{tx + TILE / 2} {ty} H{BUS_X}", t_act + 0.05, 0.4))
                continue
            highlight = animate("stroke", [(0, tint), (t_act, "#ffffff"), (t_act + step - 0.02, tint)], "discrete")
            add(
                '  <g opacity="0">'
                + animate("opacity", window(fly0, t_out - 0.2, 0.15))
                + translate([(0, (0, 0)), (fly0, (0, 0)), (fly0 + 0.7, (tx - px, ty - py))])
                + tile(px, py, tint, kind, highlight)
                + "</g>"
            )
            if key not in parents:  # leaves act through ROS 2
                path = f"M{tx + TILE / 2} {ty} H{BUS_X}"
                add(
                    f'  <path d="{path}" stroke="{TRACE}" stroke-width="2" stroke-dasharray="3 6" opacity="0">'
                    + animate("opacity", window(t_b + 0.9, t_out - 0.2))
                    + "</path>"
                )
                add("  " + pulse(path, t_act + 0.05, 0.4))

    cx_, cy_ = hx + hw / 2, hy + hh / 2
    inner_builtin = (
        f'<g stroke="{BUILTIN}" stroke-width="3.2" fill="none" stroke-linecap="round" stroke-linejoin="round">'
        f'<path d="M{cx_ - 30} {cy_ - 15} L{cx_ - 10} {cy_} L{cx_ - 30} {cy_ + 15}"/>'
        f'<rect x="{cx_ + 2}" y="{cy_ - 14}" width="28" height="28" rx="4"/></g>'
    )
    inner_yours = (
        '<g stroke="#ffffff" stroke-width="3.6" fill="none" stroke-linecap="round" stroke-linejoin="round">'
        f'<path d="M{cx_ - 17} {cy_ - 16} L{cx_ - 32} {cy_} L{cx_ - 17} {cy_ + 16}"/>'
        f'<path d="M{cx_ + 17} {cy_ - 16} L{cx_ + 32} {cy_} L{cx_ + 17} {cy_ + 16}"/>'
        f'<path d="M{cx_ + 6} {cy_ - 19} L{cx_ - 6} {cy_ + 19}"/></g>'
    )

    c0, c1, c2 = ex + 130, ex + 250, ex + 370
    r_top, r_bot, s_top, s_bot = MID_Y - 84, MID_Y + 84, MID_Y - 30, MID_Y + 30
    box = (c1 - 34, MID_Y - 58, c2 + 34, MID_Y + 58)
    layout_a = {  # built-in handler and nodes; the middle branch is a nested behavior
        "tiles": {
            (0, "a"): (c0, MID_Y),
            (2, "a"): (c1, r_top),
            (3, "a"): (c1, MID_Y),
            (1, "b"): (c1, r_bot),
            (1, "a"): (c2, s_top),
            (0, "b"): (c2, s_bot),
        },
        "edges": [
            ((0, "a"), (2, "a")),
            ((0, "a"), (3, "a")),
            ((0, "a"), (1, "b")),
            ((3, "a"), (1, "a")),
            ((3, "a"), (0, "b")),
        ],
        "order": [(0, "a"), (2, "a"), (3, "a"), (1, "a"), (0, "b"), (1, "b")],
        "boxes": [(*box, [(3, "a"), (1, "a"), (0, "b")])],
    }
    layout_b = {  # your build handler composes your nodes together with built-in ones
        "tiles": {
            (1, "a"): (c0, MID_Y),
            (4, "a"): (c1, r_top),
            (2, "a"): (c1, MID_Y),
            (5, "b"): (c1, r_bot),
            (5, "a"): (c2, s_top),
            (4, "b"): (c2, s_bot),
        },
        "edges": [
            ((1, "a"), (4, "a")),
            ((1, "a"), (2, "a")),
            ((1, "a"), (5, "b")),
            ((2, "a"), (5, "a")),
            ((2, "a"), (4, "b")),
        ],
        "order": [(1, "a"), (4, "a"), (2, "a"), (5, "a"), (4, "b"), (5, "b")],
        "boxes": [],
        "block": (*box, [(2, "a"), (5, "a"), (4, "b")]),  # your nested behavior, composed as one block
    }
    run_cycle(0.0, BUILTIN, inner_builtin, layout_a)
    run_cycle(CYCLE, YOURS, inner_yours, layout_b)

    add("</svg>")
    svg = "\n".join(out) + "\n"
    (args.output / "autoapms_demo_stage.svg").write_text(svg)
    for dark, light in LIGHT.items():
        svg = svg.replace(dark, light)
    (args.output / "autoapms_demo_stage_light.svg").write_text(svg)


if __name__ == "__main__":
    main()
