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
"""Helpers for the release workflows of AutoAPMS.

Subcommands:
  version                         Print the version shared by all packages (fails if they disagree)
  next (--bump B | --version V)   Print the next version and check that it is higher than the current one
  changelog --since TAG           Write a 'Forthcoming' section into every CHANGELOG.rst from the commit subjects
  notes --since TAG               Print a draft of the release notes in Markdown
  ci-workflows                    Print the names of the CI workflows that must pass before a release, one per line:
                                  every workflow that builds a ROS 2 distribution with build-and-test-reusable.yaml,
                                  and Lint. A workflow added for a new distribution is included automatically.

Commit subjects follow Conventional Commits (type(scope)!: subject). Commits of the types in SKIPPED_TYPES are left out
of changelogs and release notes. Subjects that do not follow the convention are kept and listed under 'Other changes'
in the release notes, for the maintainer to sort.
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parents[2]
SETUP_PY_FILES = [ROOT / "auto_apms_ros2behavior" / "setup.py"]
SKIPPED_TYPES = {"docs", "ci", "test", "style", "chore", "build"}
NOTE_SECTIONS = [("feat", "Features"), ("fix", "Fixes"), ("perf", "Performance"), ("refactor", "Refactoring")]
CONVENTIONAL = re.compile(r"^(?P<type>[a-z]+)(\((?P<scope>[^)]+)\))?(?P<breaking>!)?:\s*(?P<subject>.+)$")
VERSION = re.compile(r"^(\d+)\.(\d+)\.(\d+)$")


def packages():
    """Return the directories of all packages in the repository, sorted by name."""
    return sorted(p.parent for p in ROOT.glob("*/package.xml"))


def package_version(pkg_dir):
    return ElementTree.parse(pkg_dir / "package.xml").getroot().findtext("version").strip()


def current_version():
    versions = {str(p.name): package_version(p) for p in packages()}
    for setup_py in SETUP_PY_FILES:
        match = re.search(r'version\s*=\s*["\']([^"\']+)["\']', setup_py.read_text())
        versions[str(setup_py.relative_to(ROOT))] = match.group(1) if match else "?"
    if len(set(versions.values())) != 1:
        details = ", ".join(f"{k}: {v}" for k, v in sorted(versions.items()))
        sys.exit(f"Versions disagree: {details}")
    return next(iter(versions.values()))


def parse_version(text):
    match = VERSION.match(text)
    if not match:
        sys.exit(f"'{text}' is not a version of the form MAJOR.MINOR.PATCH")
    return tuple(int(x) for x in match.groups())


def next_version(current, bump=None, explicit=None):
    major, minor, patch = parse_version(current)
    if explicit:
        target = explicit
    elif bump == "major":
        target = f"{major + 1}.0.0"
    elif bump == "minor":
        target = f"{major}.{minor + 1}.0"
    else:
        target = f"{major}.{minor}.{patch + 1}"
    if parse_version(target) <= (major, minor, patch):
        sys.exit(f"Version {target} is not higher than the current version {current}")
    return target


def commits(since, path=None):
    """Return the commits after `since` (oldest first), optionally only those touching `path`."""
    cmd = ["git", "-C", str(ROOT), "log", "--no-merges", "--reverse", "--format=%an%x1f%s%x1f%b%x1e", f"{since}..HEAD"]
    if path is not None:
        cmd += ["--", str(path)]
    out = subprocess.run(cmd, check=True, capture_output=True, text=True).stdout
    result = []
    for record in out.split("\x1e"):
        record = record.strip("\n")
        if not record:
            continue
        author, subject, body = (record.split("\x1f") + ["", ""])[:3]
        match = CONVENTIONAL.match(subject.strip())
        result.append(
            {
                "author": author,
                "subject": subject.strip(),
                "type": match.group("type") if match else None,
                "scope": match.group("scope") if match else None,
                "text": match.group("subject") if match else subject.strip(),
                "breaking": bool(match and match.group("breaking")) or "BREAKING CHANGE:" in body,
                "breaking_note": body.split("BREAKING CHANGE:", 1)[1].strip() if "BREAKING CHANGE:" in body else "",
            }
        )
    return result


def user_facing(commit):
    return commit["type"] not in SKIPPED_TYPES


def write_changelogs(since):
    for pkg_dir in packages():
        changelog = pkg_dir / "CHANGELOG.rst"
        if not changelog.exists():
            continue
        entries = [c for c in commits(since, pkg_dir) if user_facing(c)]
        if not entries:
            continue
        authors = sorted({c["author"] for c in entries})
        section = ["Forthcoming", "-----------"]
        section += [f"* {c['subject']}" for c in entries]
        section += [f"* Contributors: {', '.join(authors)}", "", ""]
        lines = changelog.read_text().split("\n")
        # Insert after the title block (three lines of '^' markup and a blank line), replacing an old Forthcoming section
        start = next(i for i, line in enumerate(lines) if i > 2 and line.strip() == "") + 1
        end = start
        if lines[start].strip() == "Forthcoming":
            end = start + 2
            while end < len(lines) and not (
                end + 1 < len(lines) and lines[end + 1].startswith("---") and lines[end].strip()
            ):
                end += 1
        changelog.write_text("\n".join(lines[:start] + section + lines[end:]))
        print(f"{pkg_dir.name}: {len(entries)} entries")


def draft_notes(since):
    entries = [c for c in commits(since) if user_facing(c)]
    out = [f"## Changes since {since}", ""]

    def item(c):
        lead = f"**{c['scope']}**: " if c["scope"] else ""
        return f"- {lead}{c['text']}"

    for type_name, title in NOTE_SECTIONS:
        selected = [c for c in entries if c["type"] == type_name]
        if selected:
            out += [f"### {title}", ""] + [item(c) for c in selected] + [""]
    other = [c for c in entries if c["type"] is None or c["type"] not in dict(NOTE_SECTIONS)]
    if other:
        out += ["### Other changes", "", "<!-- Sort these into the sections above or drop them -->", ""]
        out += [f"- {c['subject']}" for c in other] + [""]
    breaking = [c for c in entries if c["breaking"]]
    if breaking:
        out += ["## Breaking changes", ""]
        out += [f"{item(c)}{': ' + c['breaking_note'] if c['breaking_note'] else ''}" for c in breaking] + [""]
    out += ["## Upgrade notes", "", "<!-- Delete this section if there is nothing to note -->", ""]
    return "\n".join(out)


def ci_workflows():
    names = []
    for path in sorted((ROOT / ".github" / "workflows").glob("*.y*ml")):
        text = path.read_text()
        builds = "build-and-test-reusable.yaml" in text and "workflow_call" not in text
        if builds or path.stem == "lint":
            match = re.search(r"^name:\s*(.+?)\s*$", text, re.MULTILINE)
            names.append(match.group(1).strip("'\"") if match else path.name)
    if not names:
        sys.exit("No CI workflows found")
    return names


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("version")
    p_next = sub.add_parser("next")
    group = p_next.add_mutually_exclusive_group(required=True)
    group.add_argument("--bump", choices=["patch", "minor", "major"])
    group.add_argument("--version")
    sub.add_parser("changelog").add_argument("--since", required=True)
    sub.add_parser("notes").add_argument("--since", required=True)
    sub.add_parser("ci-workflows")
    args = parser.parse_args()

    if args.command == "version":
        print(current_version())
    elif args.command == "next":
        print(next_version(current_version(), args.bump, args.version))
    elif args.command == "changelog":
        write_changelogs(args.since)
    elif args.command == "notes":
        print(draft_notes(args.since))
    elif args.command == "ci-workflows":
        print("\n".join(ci_workflows()))


if __name__ == "__main__":
    main()
