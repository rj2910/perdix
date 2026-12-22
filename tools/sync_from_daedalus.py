#!/usr/bin/env python3
# requires-python = ">=3.12" (tarfile filter); run with: uv run --python 3.12 tools/sync_from_daedalus.py ...
"""Re-import perdix's files from a Daedalus commit (snapshot + sync while the CAD still moves there).

Usage:  python3 tools/sync_from_daedalus.py /path/to/Daedalus [REV]
REV defaults to fork/claude/streamlined-strength-pages-256158. Copies every path in PROVENANCE.json
(own_paths + pinned_inputs) as they are at REV, deletes files gone upstream, updates source_commit.
Review with `git diff --stat`, run the checks, then commit.
"""
import io, json, shutil, subprocess, sys, tarfile
from datetime import date
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    repo, rev = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else "fork/claude/streamlined-strength-pages-256158")
    prov = json.loads((ROOT / "PROVENANCE.json").read_text())
    paths = prov["own_paths"] + list(prov["pinned_inputs"])
    sha = subprocess.run(["git", "-C", repo, "rev-parse", rev], check=True, capture_output=True, text=True).stdout.strip()
    for p in paths:                                   # clear, so files deleted upstream go too
        t = ROOT / p.rstrip("/")
        if p.endswith("/") and t.is_dir(): shutil.rmtree(t)
        elif t.exists(): t.unlink()
    tar = subprocess.run(["git", "-C", repo, "archive", sha, *paths], check=True, capture_output=True).stdout
    tarfile.open(fileobj=io.BytesIO(tar)).extractall(ROOT, filter="data")
    prov.update(source_commit=sha, imported_on=date.today().isoformat(),
                source_commit_subject=subprocess.run(["git", "-C", repo, "log", "-1", "--format=%s", sha],
                                                     check=True, capture_output=True, text=True).stdout.strip())
    (ROOT / "PROVENANCE.json").write_text(json.dumps(prov, indent=2) + "\n")
    print("synced", sha)

if __name__ == "__main__":
    main()
