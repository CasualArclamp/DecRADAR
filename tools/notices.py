#!/usr/bin/env python3
"""Make docs/THIRD-PARTY.txt: the licences of the crates and fonts in the Windows program.

    python tools/notices.py

Run it again after a change of Cargo.lock. It reads the crates from the local cargo registry.
"""
import json
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TARGET = "x86_64-pc-windows-msvc"
RULE = "=" * 100


def cargo(*args):
    return subprocess.run(["cargo", *args], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", check=True).stdout


def texts(crate):
    """The licence files of a crate, also those of its fonts."""
    found = [f for f in sorted(crate.iterdir()) if f.is_file() and re.search(r"licen[cs]e|copying|notice", f.name, re.I)]
    fonts = crate / "fonts"
    return found + (sorted(fonts.glob("*.txt")) if fonts.is_dir() else [])


def main():
    used = {tuple(line.split()[:2]) for line in
            cargo("tree", "--target", TARGET, "-e", "normal", "--prefix", "none", "--format", "{p}").splitlines() if line}
    packages = json.loads(cargo("metadata", "--format-version", "1", "--filter-platform", TARGET))["packages"]
    rows, bodies = [], {}
    for p in sorted(packages, key=lambda p: p["name"]):
        if (p["name"], "v" + p["version"]) not in used or p["name"] == "decradar":
            continue
        name = f"{p['name']} {p['version']}"
        files = texts(Path(p["manifest_path"]).parent)
        rows.append(f"{name:36} {p['license']}{'' if files else ' (no licence file in the crate)'}\n{'':36} {p['repository'] or ''}")
        for f in files:
            body = "\n".join(line.rstrip() for line in f.read_text(encoding="utf-8", errors="replace").strip().splitlines())
            body = re.sub(r" ?<[^<>\s]+@[^<>\s]+>", "", body)  # The names stay, without mail addresses.
            bodies.setdefault(body, []).append(f"{name}: {f.name}")
    out = ["Third-party software in the DecRADAR program", "",
           "The Windows program contains these Rust crates and the fonts of epaint_default_fonts. Their licences",
           "permit their use in a GPL-3.0 program. Where a crate gives a choice of licences and has no licence",
           "file, DecRADAR uses it under Apache-2.0. tools/notices.py makes this file.", "", *rows]
    for body, names in sorted(bodies.items(), key=lambda b: b[1][0]):
        out += ["", RULE, *names, RULE, "", body]
    (ROOT / "docs" / "THIRD-PARTY.txt").write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")
    print(len(rows), "crates,", len(bodies), "licence texts")


main()
