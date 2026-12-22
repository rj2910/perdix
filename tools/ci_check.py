#!/usr/bin/env python3
"""perdix's check: build the robot's CAD, look for clashes, rerun the bolt sums and a few stress cases.

    python3 tools/ci_check.py            # everything, about 2 min on a laptop
    python3 tools/ci_check.py build clash bolts      # pick steps: build, clash, bolts, fe

Needs the `cad` command (PyPI `cad`, 0.11.30: `uv tool install cad==0.11.30`). Expected numbers are in
tests/baseline.json and tests/golden/; a change there must be deliberate.
"""
from __future__ import annotations

import difflib
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CHECKS = ROOT / "tools" / "streamlined_checks"
BASE = json.loads((ROOT / "tests" / "baseline.json").read_text())
FAILS: list[str] = []
STATE: dict[str, str] = {}


def run(cmd: list[str], cwd: Path = ROOT, env: dict | None = None) -> str:
    print("$", " ".join(cmd), flush=True)
    p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, env={**os.environ, **(env or {})})
    out = p.stdout + p.stderr
    if p.returncode:
        print(out[-4000:])
        raise SystemExit(f"FAILED ({p.returncode}): {' '.join(cmd)}")
    return out


def fail(msg: str) -> None:
    print("  FAIL", msg)
    FAILS.append(msg)


def build() -> None:
    """The whole robot builds; the build itself stops if a screw misses metal."""
    out = run(["cad", "run", "cad/templates/streamlined.py"])
    m = re.search(r"parts (\d+) .* joints (\d+)", out)
    i = re.search(r"^\s*id: (\S+)", out, re.M)
    if not (m and i):
        print(out[-3000:])
        raise SystemExit("FAILED: no part count or model id in the build output")
    parts, joints = int(m[1]), int(m[2])
    STATE["id"] = i[1]
    print(f"  built: {parts} parts, {joints} joints")
    want = BASE["build"]
    if (parts, joints) != (want["parts"], want["joints"]):
        fail(f"build: {parts} parts / {joints} joints, baseline {want['parts']} / {want['joints']}")


def clash() -> None:
    """No two parts share volume as built and in every pose of the clash list."""
    if "id" not in STATE:
        build()
    poses = [a for p in BASE["clash_poses"] for a in ("--pose", p)]
    out = run(["cad", "model", "interference", STATE["id"], *poses])
    line = out.strip().splitlines()[0] if out.strip() else ""
    print(" ", line[:300])
    if not line.startswith("OK"):
        print(out[:4000])
        fail("clash: parts overlap (see above)")


def bolts() -> None:
    """The bolt, pin and bearing sums still give the recorded numbers."""
    out = run([sys.executable, str(CHECKS / "bolts.py")])
    gold = (ROOT / "tests" / "golden" / "bolts.txt").read_text()
    if out != gold:
        print("".join(difflib.unified_diff(gold.splitlines(True), out.splitlines(True), "golden/bolts.txt", "bolts.py now")))
        fail("bolts: output differs from tests/golden/bolts.txt")
    else:
        print("  bolts: same as tests/golden/bolts.txt")


def fe() -> None:
    """Stress: a few motor-mount test pieces at twice body weight or full motor stall."""
    spec = BASE["fe"]
    shutil.rmtree(CHECKS / "out_mounts", ignore_errors=True)
    # call the bare function: `cad run mountparts.py` can answer from cad's build cache and then writes no STEP files
    run(["cad", "run", "-c", "import mountparts as m; m.mountparts.function()"], cwd=CHECKS)
    if not (CHECKS / "out_mounts" / "cases.json").exists():
        raise SystemExit("FAILED: mountparts.py wrote no out_mounts/cases.json")
    out = run([sys.executable, "fe.py", ",".join(spec["cases"])], cwd=CHECKS, env={"CASES": "out_mounts", "W": "100000"})
    got: dict[tuple[str, str], float | None] = {}
    for line in out.splitlines():
        m = re.match(r"## (\S+) (\S+) \| (.*)", line)
        if not m:
            continue
        sf = re.search(r"safety factor ([\d.]+)", m[3])
        got[(m[1], m[2])] = float(sf[1]) if sf and "FAILED" not in m[3] else None
    for part, cases in spec["cases"].items():
        for case, want in cases.items():
            sf = got.get((part, case))
            if sf is None:
                fail(f"fe: {part} {case} did not solve")
                continue
            low = max(spec.get("floors", {}).get(f"{part} {case}", spec["floor"]), spec["tolerance"] * want)
            flag = "ok" if sf >= low else "LOW"
            print(f"  {part:21} {case:11} {sf:5.1f}x  (recorded {want}x, needs {low:.2f}x)  {flag}")
            if sf < low:
                fail(f"fe: {part} {case} at {sf}x, needs {low:.2f}x")
    extra = sorted(set(f"{p} {c}" for p, c in got) - set(f"{p} {c}" for p, cs in spec["cases"].items() for c in cs))
    if extra:
        fail(f"fe: cases not in the baseline: {extra}")


STEPS = {"build": build, "clash": clash, "bolts": bolts, "fe": fe}

if __name__ == "__main__":
    for name in sys.argv[1:] or list(STEPS):
        print(f"\n== {name}: {STEPS[name].__doc__}", flush=True)
        STEPS[name]()
    print("\nperdix check:", "FAILED\n  " + "\n  ".join(FAILS) if FAILS else "passed")
    sys.exit(1 if FAILS else 0)
