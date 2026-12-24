# perdix: parametric CAD, strength checks and the print and machining kit

> **Think of it as Perdix, Daedalus's nephew, who invented the saw and the compass.** He draws the bones and cuts them
> to size.

perdix is layer 3 (design tools) of the Daedalus repo family; [ariadne](https://github.com/rj2910/ariadne) is the
index. It holds the build123d code that draws the `humanoid_streamlined` robot (1320 mm, 46.5 kg, a 7075-T6 frame with
carbon tubes and printed PA12-CF parts), the scripts that check it for clashes and strength, and the assembly-guide
tools.

> [!NOTE]
> **Iteration 1, and a snapshot.** `humanoid_streamlined` is designed and checked in simulation only; nothing has been
> built. The CAD is still edited in [Daedalus](https://github.com/rj2910/Daedalus) for now. This repo is a copy of
> Daedalus main at `9506555` (see `PROVENANCE.json`), and `tools/sync_from_daedalus.py` brings it up to date. Don't use
> these numbers to make safety decisions about a real robot.

## What is in it

Paths are the same as in Daedalus, so the scripts work unchanged and a sync is a plain copy.

| Path | What it is |
|---|---|
| `cad/templates/streamlined.py` | The robot: 307 parts in the build (motors included), 73 joints. Every motor body is screwed to a ring; **the build stops if a screw misses metal** |
| `cad/templates/streamlined_bolts.py`, `.json` | Motor screw patterns, read from the makers' 3D files (`handoff/streamlined/maker_holes/`) |
| `cad/templates/streamlined_concept.py` | The finished look with covers (concept only) |
| `cad/templates/streamlined_cables.py` | The cable routes, clips and ties (the Build page's wiring plan) |
| `cad/modules/converter_bracket.py`, `relay_mount.py` | The printed shelf for the 5 V converter and the hanger for the motor relay, in the chest |
| `tools/streamlined_checks/` | Test pieces and the stress run (`mountparts.py`, `bearingparts.py`, … then `fe.py`), the bolt sums (`bolts.py`), clash poses (`clashes.sh`) |
| `handoff/streamlined/` | `HANDOFF.md` (state and measured results), `ASSEMBLY.md`, `STRENGTH_AND_PAGES.md`, older check scripts (`checks/`, set up by `setup.sh`), screw holes read from the motors (`maker_holes/`) |
| `tools/assembly/` | The assembly guide: steps, screws, fit and access checks, renders |

**Pinned inputs**, owned elsewhere and needed to build: `cad/templates/humanoid.py` and `biped.py` (Daedalus's shared
templates: the hand, rig and legs code; never edited here), `cad/modules/expressive_head.py`, `engine/ankle/rsu.py`
(RSU ankle kinematics) and `actuators/catalog.json` (motor sizes, to move to
[iapyx](https://github.com/rj2910/ariadne/tree/main/projects/iapyx)). The sync script refreshes them too.

History is kept: `git log -- cad/templates/streamlined.py` shows how the robot was drawn, from the first commit in
Daedalus.

## Running it

The CAD kernel is the PyPI package [`cad`](https://pypi.org/project/cad/) 0.11.30 (build123d 0.13, OCP, netgen,
CalculiX). `cad run` works like `uv run` with that pinned.

```bash
uv tool install cad==0.11.30 && cad server start   # the build and solve commands talk to the cad server
cad run cad/templates/streamlined.py                 # the whole robot, about 30 s; prints a viewer link
python3 tools/ci_check.py                            # everything CI checks, about 70 s
python3 tools/ci_check.py build clash                # or a few steps: build, clash, bolts, fe
```

More checks (slower, or they need the makers' files, which their terms don't let us share):

```bash
handoff/streamlined/setup.sh                         # downloads the motor STEP files into vendor/ (ignored by git)
cd tools/streamlined_checks && cad run bearingparts.py && CASES=out_bearing python3 fe.py
```

## Checks (CI)

`.github/workflows/check.yml` runs `tools/ci_check.py` on every push:

| Step | What fails it |
|---|---|
| build | The robot does not build (a screw misses metal, a part fails), or the part or joint count changes |
| clash | Any two parts share volume as built or in any of 24 poses (squat, stride, lean, wrists, …) |
| bolts | `bolts.py` (motor flange screws, housing pins, rings, bearings) gives other numbers than `tests/golden/bolts.txt` |
| fe | 10 stress cases on the waist yaw cup, hip yaw cup, hip pitch bracket and shoulder bracket fall below 2x at yield, or more than 10 % below the recorded value (`tests/baseline.json`). The hip pitch bracket with twice body weight on the toe is at 3.3x, with the gussets Daedalus 4ec40af added after d2fe5a2 had opened it to 2.0x |

The full simulation-model rebuild (about 1 h) stays in Daedalus and icarus; perdix CI does not mesh the robot for
MuJoCo. A weekly job (`upstream`) syncs from Daedalus's deploy branch and reruns the checks, to show when perdix has
fallen behind. When a CAD change moves a number on purpose, update `tests/baseline.json` or the golden file in the same
commit and say why.

## Keeping up with Daedalus

```bash
uv run --python 3.12 tools/sync_from_daedalus.py ../Daedalus fork/main
git diff --stat && python3 tools/ci_check.py
```

It copies every path in `PROVENANCE.json` as it is at that commit, removes files deleted there, and records the new
source commit. The CAD open items of Daedalus PR #18 (`handoff/streamlined/CAD_OPEN_ITEMS.md`: covers above the knee left
off, the maker's horn on 8 servo outputs, the finger drive, gussets on the hip pitch bracket) arrived this way at `6bc34b4`.
When a sync changes a number in `tests/baseline.json`, change it in the same commit and say why there.

## Licence

MIT, as Daedalus (`LICENSE`).
