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
"""Generate the release flow figure of the guide: release_flow.svg for dark and release_flow_light.svg for light pages.

Three lanes (maintainer, GitHub Actions, outside the repository) show the steps of release-prepare.yaml and
release.yaml. The maintainer's decisions are highlighted. Usage: make_release_flow.py <guide>/src/public/images
"""
import pathlib
import sys

W, H = 200, 56
mx, gx, ox = 140, 384, 628
rows = {i: 128 + 88 * (i - 1) for i in range(1, 9)}
height = rows[8] + H // 2 + 28
edge, grid, ink, quiet, accent = "#6b7685", "#263040", "#e6edf3", "#9aa4b2", "#2fcce0"
# Replacements for the version on light pages
LIGHT = {
    grid: "#d5dbe6",
    ink: "#1b2434",
    quiet: "#5d6a80",
    accent: "#06859b",
    "#161e2b": "#f6f6f7",  # boxes
    "#3b4656": "#c9d1de",
}
font = "Inter, -apple-system, 'Segoe UI', Roboto, Helvetica, Arial, sans-serif"
out = []
a = out.append
a(
    f'<svg xmlns="http://www.w3.org/2000/svg" width="760" height="{height}" viewBox="0 0 760 {height}" role="img" '
    f'aria-label="Release flow of AutoAPMS: the maintainer starts the release, merges the release pull request and optionally approves '
    f'the rosdistro step; GitHub Actions prepares, tags, publishes, notifies the integrations and runs bloom">'
)
a(
    f'<defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">'
    f'<path d="M0 0L10 5L0 10z" fill="{edge}"/></marker></defs>'
)
a(f'<g font-family="{font}">')
# lanes
a(
    f'<g stroke="{grid}"><line x1="260" y1="28" x2="260" y2="{height - 20}"/><line x1="504" y1="28" x2="504" y2="{height - 20}"/>'
    f'<line x1="24" y1="70" x2="736" y2="70"/></g>'
)
for x, t in ((mx, "Maintainer"), (gx, "GitHub Actions in auto-apms"), (ox, "Outside the repository")):
    a(f'<text x="{x}" y="52" text-anchor="middle" font-size="13" font-weight="600" fill="{quiet}">{t}</text>')
# connectors
r = rows
paths = [
    f"M{mx} {r[1] + H/2}V{r[2]}H{gx - W/2}",
    f"M{gx} {r[2] + H/2}V{r[3]}H{mx + W/2}",
    f"M{mx} {r[3] + H/2}V{r[4]}H{gx - W/2}",
    f"M{gx + W/2} {r[4]}H{ox - W/2}",
    f"M{gx} {r[4] + H/2}V{r[5] - H/2}",
    f"M{gx + W/2} {r[5]}H{ox - W/2}",
    f"M{gx - W/2 + 24} {r[4] + H/2}V{(r[4] + r[5]) / 2}H{mx}V{r[6] - H/2}",
    f"M{mx} {r[6] + H/2}V{r[7]}H{gx - W/2}",
    f"M{gx + W/2} {r[7]}H{ox - W/2}",
    f"M{ox} {r[7] + H/2}V{r[8] - H/2}",
]
a(
    f'<g fill="none" stroke="{edge}" stroke-width="1.25">'
    + "".join(f'<path d="{p}" marker-end="url(#arrow)"/>' for p in paths)
    + "</g>"
)


def box(cx, cy, name, body, main=False):
    fill = (
        f'fill="{accent}" fill-opacity="0.12" stroke="{accent}" stroke-width="2"'
        if main
        else f'fill="#161e2b" stroke="#3b4656" stroke-width="1.25"'
    )
    a(f'<rect x="{cx - W/2}" y="{cy - H/2}" width="{W}" height="{H}" rx="8" {fill}/>')
    a(f'<text x="{cx}" y="{cy - 4}" text-anchor="middle" font-size="13" font-weight="600" fill="{ink}">{name}</text>')
    a(f'<text x="{cx}" y="{cy + 14}" text-anchor="middle" font-size="11.5" fill="{quiet}">{body}</text>')


box(mx, r[1], "Start the release", "picks patch, minor or major", True)
box(gx, r[2], "Prepare", "changelogs, version, PR")
box(mx, r[3], "Edit notes, merge PR", "the release decision", True)
box(gx, r[4], "Tag and release", "tag X.Y.Z, GitHub release")
box(ox, r[4], "Zenodo", "archives it with a DOI")
box(gx, r[5], "Notify integrations", "repository_dispatch event")
box(ox, r[5], "Integration repos", "build from source at the tag")
box(mx, r[6], "Approve rosdistro", "optional: label rosdistro", True)
box(gx, r[7], "bloom-release", "one distro after another")
box(ox, r[7], "Release repo and PRs", "ros2-gbp push, rosdistro PRs")
box(ox, r[8], "ROS maintainers merge", "build farm, apt sync")
a("</g></svg>")
svg = "\n".join(out) + "\n"
target = pathlib.Path(sys.argv[1])
(target / "release_flow.svg").write_text(svg, encoding="utf-8")
for dark, light in LIGHT.items():
    svg = svg.replace(dark, light)
(target / "release_flow_light.svg").write_text(svg, encoding="utf-8")
