#!/usr/bin/env python3
"""Run the self-tests and write a JUnit XML report.

The suites print one line per assertion and exit non-zero on the first
failure, which is fine for a person reading a terminal but invisible to
anything else. SonarQube counts tests from an execution report, so without
this it shows "-" under Unit Tests however many assertions actually ran.

This runs each suite, reads the PASS/FAIL lines it prints, and writes the
report. It deliberately does not change the suites: their output is already
the record of what was checked, and parsing it keeps one source of truth
rather than two.

    ./test/junit_report.py            # writes test-report.xml
    ./test/junit_report.py --quiet
"""
from __future__ import annotations

import re
import subprocess
import sys
import time
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parent.parent
SUITES = [
    ("stream-api", ROOT / "test" / "commander_selftest.py", 300),
    ("vehicle-agent", ROOT / "test" / "agent_selftest.py", 200),
]
# "  PASS  a repeat start leaves the running session alone {...}"
LINE = re.compile(r"^\s{2}(PASS|FAIL)\s{2}(.+?)\s*$")
# "1. provision — once per vehicle"
SECTION = re.compile(r"^\s*(\d+)\.\s+(.*\S)\s*$")


def run(name: str, path: Path, timeout: int):
    """One suite. Returns (cases, duration, crashed, tail)."""
    started = time.time()
    crashed = None
    try:
        proc = subprocess.run([sys.executable, str(path)], cwd=ROOT,
                              capture_output=True, text=True, timeout=timeout)
        out = proc.stdout + proc.stderr
        if proc.returncode != 0 and "FAIL" not in out:
            # Exited without a failed assertion — an import error or a crash,
            # which would otherwise be reported as a suite with no tests.
            crashed = f"exit {proc.returncode}"
    except subprocess.TimeoutExpired as exc:
        out = (exc.stdout or b"").decode() if isinstance(exc.stdout, bytes) else (exc.stdout or "")
        crashed = f"timed out after {timeout}s"

    cases, section = [], name
    for line in out.splitlines():
        m = SECTION.match(line)
        if m:
            section = m.group(2)
            continue
        m = LINE.match(line)
        if m:
            status, label = m.group(1), m.group(2)
            # Assertions append the value they checked, which is useful in a
            # terminal and noise in a report — and occasionally a whole token
            # or URL, which should not end up in a dashboard at all.
            label = re.sub(r"\s*[\{\[].*$", "", label).strip() or label
            label = re.split(r"\s+(?:https?://|eyJ)", label)[0].strip() or label
            if len(label) > 80:
                label = label[:77].rstrip() + "..."
            cases.append((section, label, status == "PASS"))

    return cases, time.time() - started, crashed, out[-2000:]


def main() -> int:
    quiet = "--quiet" in sys.argv
    suites = ET.Element("testsuites")
    total = failures = 0

    for name, path, timeout in SUITES:
        if not path.exists():
            if not quiet:
                print(f"  {name}: not present, skipped")
            continue
        cases, secs, crashed, tail = run(name, path, timeout)
        ts = ET.SubElement(suites, "testsuite", name=name,
                           tests=str(len(cases) or 1),
                           failures=str(sum(1 for *_, ok in cases if not ok)),
                           errors="1" if crashed else "0",
                           time=f"{secs:.3f}")
        for section, label, ok in cases:
            tc = ET.SubElement(ts, "testcase", classname=f"{name}.{section}",
                               name=label, time="0")
            if not ok:
                ET.SubElement(tc, "failure", message="assertion failed").text = tail
            total += 1
            failures += 0 if ok else 1
        if crashed:
            tc = ET.SubElement(ts, "testcase", classname=name,
                               name="suite ran to completion", time=f"{secs:.3f}")
            ET.SubElement(tc, "error", message=crashed).text = tail
            failures += 1
        if not quiet:
            bad = sum(1 for *_, ok in cases if not ok)
            state = crashed or (f"{bad} failed" if bad else "all passed")
            print(f"  {name}: {len(cases)} assertions, {state} ({secs:.1f}s)")

    out = ROOT / "test-report.xml"
    ET.ElementTree(suites).write(out, encoding="utf-8", xml_declaration=True)
    if not quiet:
        print(f"  wrote {out.name}: {total} tests, {failures} failed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
