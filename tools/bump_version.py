#!/usr/bin/env python3
"""Unified ISDC 2027 version manager & checker (single source of truth: VERSION)."""

import argparse
import os
import re
import subprocess
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
VERSION_FILE = os.path.join(REPO_ROOT, "VERSION")
CARGO_TOML = os.path.join(REPO_ROOT, "gcs", "Cargo.toml")
CHANGELOG = os.path.join(REPO_ROOT, "CHANGELOG.md")
ANDROID_GRADLE = os.path.join(REPO_ROOT, "android-gcs", "app", "build.gradle.kts")
PACKAGE_XMLS = [
    os.path.join(REPO_ROOT, "ros2_ws", "src", "drone_interfaces", "package.xml"),
    os.path.join(REPO_ROOT, "ros2_ws", "src", "mars_autonomy", "package.xml"),
    os.path.join(REPO_ROOT, "ros2_ws", "src", "sim_testbed", "package.xml"),
]


def read_version() -> str:
    return open(VERSION_FILE, "r", encoding="utf-8").read().strip()


def parse_semver(ver: str):
    m = re.fullmatch(r"(\d+)\.(\d+)\.(\d+)", ver.strip())
    if not m:
        raise ValueError(f"Expected X.Y.Z semver, got {ver!r}")
    return int(m.group(1)), int(m.group(2)), int(m.group(3))


def version_code_from_semver(ver: str) -> int:
    maj, min_, pat = parse_semver(ver)
    return maj * 10000 + min_ * 100 + pat


def check_sync() -> int:
    ver = read_version()
    parse_semver(ver)
    mismatches = []

    cargo_txt = open(CARGO_TOML, "r", encoding="utf-8").read()
    m = re.search(r'(?ms)^\[workspace\.package\].*?^version\s*=\s*"([^"]+)"', cargo_txt)
    if not m or m.group(1) != ver:
        mismatches.append((CARGO_TOML, ver, m.group(1) if m else None))

    for p in PACKAGE_XMLS:
        if os.path.exists(p):
            txt = open(p, "r", encoding="utf-8").read()
            m2 = re.search(r"<version>([^<]+)</version>", txt)
            if not m2 or m2.group(1) != ver:
                mismatches.append((p, ver, m2.group(1) if m2 else None))

    if os.path.exists(ANDROID_GRADLE):
        gtxt = open(ANDROID_GRADLE, "r", encoding="utf-8").read()
        mn = re.search(r'versionName\s*=\s*"([^"]+)"', gtxt)
        mc = re.search(r'versionCode\s*=\s*(\d+)', gtxt)
        exp_code = str(version_code_from_semver(ver))
        if not mn or mn.group(1) != ver:
            mismatches.append((ANDROID_GRADLE + " (versionName)", ver, mn.group(1) if mn else None))
        if not mc or mc.group(1) != exp_code:
            mismatches.append((ANDROID_GRADLE + " (versionCode)", exp_code, mc.group(1) if mc else None))

    if mismatches:
        for path, exp, got in mismatches:
            print(f"[MISMATCH] {path}: expected {exp!r}, got {got!r}", file=sys.stderr)
        return 1
    print(f"[OK] All manifests synchronized at v{ver} (Android versionCode={version_code_from_semver(ver)})")
    return 0


def bump_all(target: str, commit: bool = False, tag: bool = False) -> None:
    cur = read_version()
    maj, min_, pat = parse_semver(cur)
    if target == "patch":
        new_ver = f"{maj}.{min_}.{pat + 1}"
    elif target == "minor":
        new_ver = f"{maj}.{min_ + 1}.0"
    elif target == "major":
        new_ver = f"{maj + 1}.0.0"
    else:
        parse_semver(target)
        new_ver = target.strip()

    with open(VERSION_FILE, "w", encoding="utf-8") as f:
        f.write(new_ver + "\n")

    cargo_txt = open(CARGO_TOML, "r", encoding="utf-8").read()
    cargo_txt = re.sub(
        r'(?ms)(^\[workspace\.package\].*?^version\s*=\s*")([^"]+)(")',
        rf'\g<1>{new_ver}\g<3>',
        cargo_txt,
        count=1,
    )
    open(CARGO_TOML, "w", encoding="utf-8").write(cargo_txt)

    for p in PACKAGE_XMLS:
        if os.path.exists(p):
            txt = open(p, "r", encoding="utf-8").read()
            txt = re.sub(r"(<version>)([^<]+)(</version>)", rf"\g<1>{new_ver}\g<3>", txt, count=1)
            open(p, "w", encoding="utf-8").write(txt)

    if os.path.exists(ANDROID_GRADLE):
        gtxt = open(ANDROID_GRADLE, "r", encoding="utf-8").read()
        gtxt = re.sub(r'(versionName\s*=\s*")([^"]+)(")', rf'\g<1>{new_ver}\g<3>', gtxt, count=1)
        gtxt = re.sub(r'(versionCode\s*=\s*)(\d+)', rf'\g<1>{version_code_from_semver(new_ver)}', gtxt, count=1)
        open(ANDROID_GRADLE, "w", encoding="utf-8").write(gtxt)

    if os.path.exists(CHANGELOG):
        cl = open(CHANGELOG, "r", encoding="utf-8").read()
        header = f"## [{new_ver}]"
        if header not in cl:
            from datetime import datetime, timezone
            today = datetime.now(timezone.utc).strftime("%Y-%m-%d")
            marker = "## ["
            idx = cl.find(marker)
            entry = f"## [{new_ver}] - {today}\n### Changed\n- Update release bundle to v{new_ver}.\n\n"
            if idx >= 0:
                cl = cl[:idx] + entry + cl[idx:]
            else:
                cl = cl.rstrip() + "\n\n" + entry
            open(CHANGELOG, "w", encoding="utf-8").write(cl)

    print(f"[BUMPED] {cur} -> {new_ver}")
    check_sync()

    if commit or tag:
        subprocess.run(["git", "-C", REPO_ROOT, "add", "VERSION", "CHANGELOG.md", "gcs/Cargo.toml"] + PACKAGE_XMLS + ([ANDROID_GRADLE] if os.path.exists(ANDROID_GRADLE) else []), check=True)
        subprocess.run(["git", "-C", REPO_ROOT, "commit", "-m", f"Release v{new_ver}"], check=True)
    if tag:
        subprocess.run(["git", "-C", REPO_ROOT, "tag", "-a", f"v{new_ver}", "-m", f"ISDC 2027 v{new_ver}"], check=True)
        print(f"[TAGGED] v{new_ver} -> push with: git push origin main v{new_ver}")


def main() -> int:
    ap = argparse.ArgumentParser(description="ISDC 2027 version manager")
    ap.add_argument("target", nargs="?", help="patch | minor | major | X.Y.Z")
    ap.add_argument("--check", action="store_true", help="Verify all files match VERSION")
    ap.add_argument("--commit", action="store_true", help="Git commit bumped files")
    ap.add_argument("--tag", action="store_true", help="Git commit and create annotated tag vX.Y.Z")
    args = ap.parse_args()

    if args.check or not args.target:
        return check_sync()
    bump_all(args.target, commit=args.commit, tag=args.tag)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
