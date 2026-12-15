"""Daedalus biped: a pelvis and two 6-joint legs (hip yaw, hip roll, hip pitch, knee, ankle pitch, ankle roll) with feet.

Every joint is a MyActuator proxy cylinder (catalog diameter and length, `cad_fidelity: "proxy"` in the spec)
whose case is bolted to the parent link; the child link is a U-yoke straddling the actuator's two faces, so
each joint turns on its actuator's axis. Brackets are pocketed plates (machined 6061 or printed PA-CF); thigh
and shank are box beams with lightening windows (printed PA-CF).

Frame: +X forward, +Y left, +Z up, sole on z = 0, built standing straight (every joint at 0). Joint signs
(right-hand rule about the axis): hip/knee/ankle pitch about +Y, so knee + flexes, hip - swings the leg
forward, ankle - lifts the toe; roll about +X, so + moves the foot towards +Y; yaw about +Z.
Units: millimetres, degrees.

    cad run cad/templates/biped.py
    cad model export <id> portal/public/models/biped.glb

Per-joint actuator overrides (e.g. a heavier robot on the same legs):

    biped_parts(actuators={"hip_roll": "myactuator-rh-25", "ankle_pitch": "myactuator-x10-200"})

Any catalog id works: diameters and lengths come from actuators/catalog.json, and every bracket, yoke, clearance and
axis height is derived from them (`geometry()`). Joints not named keep `ACTUATOR`'s choice. A larger ankle raises the
whole leg (thigh and shank lengths stay fixed), so read heights from `geometry(...)` rather than the module constants,
which describe the default legs only.
"""
import json
from pathlib import Path
from types import SimpleNamespace

import build123d as bd
from cad import model
from cad.build123d import configuration_sequence, free, mechanism_state

# ---- Proportions (mm) -------------------------------------------------------------------------
HIP_Y = 110.0        # half the distance between the two legs' centre planes
L_THIGH = 200.0      # hip pitch axis -> knee axis
L_SHANK = 200.0      # knee axis -> ankle pitch axis
FOOT_L, FOOT_W, FOOT_T = 220.0, 110.0, 12.0
FOOT_X = -25.0       # foot centre relative to the ankle axis: under the centre of mass (x = -30 mm standing)
GAP = 1.0            # running clearance between a yoke and the actuator it straddles
PLATE = 8.0          # yoke / bracket plate thickness
BEAM_X = 50.0        # thigh / shank beam depth (fore-aft)

# ---- Actuators: catalog id -> (diameter, length) from actuators/catalog.json ------------------
_CATALOG_PATH = Path(__file__).resolve().parents[2] / "actuators" / "catalog.json"
CATALOG = {a["id"]: (float(a["size_mm"]["diameter"]), float(a["size_mm"]["length"]))
           for a in json.loads(_CATALOG_PATH.read_text())["actuators"] if "size_mm" in a}
ACTUATOR = {  # default choice per joint (the plain biped)
    "hip_yaw": "myactuator-x10-200",
    "hip_roll": "myactuator-x10-200",
    "hip_pitch": "myactuator-x10-200",
    "knee": "myactuator-x10-200",
    "ankle_pitch": "myactuator-x8-120",
    "ankle_roll": "myactuator-x6-60",
}

# Joint limits (deg) for the LEFT leg; the right leg mirrors roll and yaw.
LIMITS = {
    "hip_yaw": (-30, 30),
    "hip_roll": (-25, 45),
    "hip_pitch": (-110, 30),
    "knee": (0, 135),
    "ankle_pitch": (-40, 40),
    "ankle_roll": (-25, 25),
}

C_STRUCT = "#1C2429"
C_LINK = "#DCE6EA"
C_MOTOR = "#2BA9BF"


HIP_ROLL_SETBACK = 8.0  # extra room so the thigh can swing back 30 deg under the roll bridge


def actuators_for(overrides=None):
    """The joint -> catalog id map: ACTUATOR with `overrides` (joint -> id) applied. Unknown joints or ids raise."""
    ids = dict(ACTUATOR)
    for joint, aid in (overrides or {}).items():
        if joint not in ids:
            raise KeyError(f"unknown joint {joint!r}; joints are {sorted(ids)}")
        if aid not in CATALOG:
            raise KeyError(f"actuator {aid!r} is not in {_CATALOG_PATH.name} (or has no size_mm)")
        ids[joint] = aid
    return ids


def geometry(actuators=None):
    """Every actuator-dependent size and axis position, for a joint -> catalog id map (overrides of ACTUATOR)."""
    ids = actuators_for(actuators)
    g = SimpleNamespace(ids=ids)
    g.r = lambda joint: CATALOG[ids[joint]][0] / 2
    g.len = lambda joint: CATALOG[ids[joint]][1]
    _r, _len = g.r, g.len
    # Heights of each axis (sole at z = 0). Each stack leaves GAP+ between moving parts.
    g.Z_ANKLE_ROLL = FOOT_T + 3.0 + _r("ankle_roll")
    g.Z_ANKLE = g.Z_ANKLE_ROLL + _r("ankle_roll") + PLATE + 2.0 + _r("ankle_pitch")
    g.Z_KNEE = g.Z_ANKLE + L_SHANK
    g.Z_HIP = g.Z_KNEE + L_THIGH
    # Spherical hip: the roll actuator sits behind the pitch actuator at the pitch axis's height, so the roll axis
    # (along X) crosses the pitch axis. The yaw bracket's arm reaches back over the roll actuator.
    g.Z_HIP_ROLL = g.Z_HIP
    g.THIGH_DISC = _r("hip_pitch") + 4            # thigh yoke disc radius round the pitch axis
    g.X_HIP_ROLL = -(g.THIGH_DISC + 2 + HIP_ROLL_SETBACK + PLATE + GAP + _len("hip_roll") / 2)   # roll actuator centre
    g.ROLL_SWEEP = ((_len("hip_pitch") / 2) ** 2 + (_r("hip_pitch") + PLATE) ** 2) ** 0.5   # saddle corner radius as it rolls
    g.Z_YAW_ARM = g.Z_HIP + g.ROLL_SWEEP + 3      # underside of the yaw bracket's arm
    g.Z_HIP_YAW = g.Z_YAW_ARM + PLATE + _len("hip_yaw") / 2
    # Yaw axis over the middle of the hip, so the hip swings less when it yaws. A roll actuator longer than the default
    # moves the axis back by 1.5x the extra half-length, keeping the rear overhang (and toes-out clearance) as built.
    extra = max(0.0, _len("hip_roll") / 2 - CATALOG[ACTUATOR["hip_roll"]][1] / 2)
    g.X_HIP_YAW = g.X_HIP_ROLL / 2 - 1.5 * extra
    g.PELVIS_TOP = g.Z_HIP_YAW + _len("hip_yaw") / 2 + 20.0
    return g


# Module constants: the default legs (ACTUATOR). Kept for importers; use geometry(overrides) for other actuators.
_G = geometry()
_r, _len = _G.r, _G.len
Z_ANKLE_ROLL, Z_ANKLE, Z_KNEE, Z_HIP = _G.Z_ANKLE_ROLL, _G.Z_ANKLE, _G.Z_KNEE, _G.Z_HIP
Z_HIP_ROLL, THIGH_DISC, X_HIP_ROLL, ROLL_SWEEP = _G.Z_HIP_ROLL, _G.THIGH_DISC, _G.X_HIP_ROLL, _G.ROLL_SWEEP
Z_YAW_ARM, Z_HIP_YAW, X_HIP_YAW, PELVIS_TOP = _G.Z_YAW_ARM, _G.Z_HIP_YAW, _G.X_HIP_YAW, _G.PELVIS_TOP
SQUAT = {"hip_pitch": -95, "knee": 130, "ankle_pitch": -35}


def _tag(shape, label, color):
    shape.label = label
    shape.color = color
    return shape


def _box(x0, x1, y0, y1, z0, z1):
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def _cyl(r, length, at, axis):
    """Cylinder centred at `at` with its axis along 'x', 'y' or 'z'."""
    rot = {"x": bd.Rot(0, 90, 0), "y": bd.Rot(90, 0, 0), "z": bd.Rot(0, 0, 0)}[axis]
    return bd.Pos(*at) * rot * bd.Cylinder(r, length)


def _round_z(shape, r):
    """Round the vertical edges of a box-like solid."""
    try:
        return bd.fillet(shape.edges().filter_by(bd.Axis.Z), r)
    except Exception:
        return shape


def _yoke_plates(axis, at, half_gap, disc_r, rect_w, rect_down):
    """Two plates either side of an actuator: each a disc round the axis plus a strip running down.

    axis 'y': plates normal to Y at +/- half_gap from `at`; axis 'x': normal to X.
    """
    x, y, z = at
    plates = []
    for s in (1, -1):
        off = half_gap + PLATE / 2
        if axis == "y":
            c = (x, y + s * off, z)
            disc = _cyl(disc_r, PLATE, c, "y")
            strip = _box(x - rect_w / 2, x + rect_w / 2, c[1] - PLATE / 2, c[1] + PLATE / 2, z - rect_down, z)
        else:
            c = (x + s * off, y, z)
            disc = _cyl(disc_r, PLATE, c, "x")
            strip = _box(c[0] - PLATE / 2, c[0] + PLATE / 2, y - rect_w / 2, y + rect_w / 2, z - rect_down, z)
        plates.append(disc + strip)
    return plates[0] + plates[1]


def _beam(y0, z_bot, z_top, width):
    """A printed box beam with rounded corners and two lightening windows through X."""
    beam = _round_z(_box(-BEAM_X / 2, BEAM_X / 2, y0 - width / 2, y0 + width / 2, z_bot, z_top), 8)
    h = z_top - z_bot
    if h > 90:
        win_h = (h - 3 * 14) / 2
        for k in range(2):
            zc = z_bot + 14 + win_h / 2 + k * (win_h + 14)
            beam -= bd.extrude(bd.Pos(-BEAM_X, y0, zc) * bd.Plane.YZ * bd.SlotCenterToCenter(win_h - 24, 24, rotation=90),
                               amount=2 * BEAM_X)
    return beam


def _actuator(g, joint, side, at, axis):
    a = _cyl(g.r(joint), g.len(joint), at, axis)
    return _tag(a, f"actuator_{joint}_{side}", C_MOTOR)


def leg(side, g=None):
    """One leg's parts and the world placement of each joint axis, standing straight. `g`: geometry() (default legs)."""
    g = g or _G
    _r, _len = g.r, g.len
    Z_ANKLE_ROLL, Z_ANKLE, Z_KNEE, Z_HIP = g.Z_ANKLE_ROLL, g.Z_ANKLE, g.Z_KNEE, g.Z_HIP
    Z_HIP_ROLL, X_HIP_ROLL, Z_YAW_ARM = g.Z_HIP_ROLL, g.X_HIP_ROLL, g.Z_YAW_ARM
    Z_HIP_YAW, X_HIP_YAW = g.Z_HIP_YAW, g.X_HIP_YAW
    s = 1 if side == "left" else -1
    y0 = s * HIP_Y
    p = {}

    # Actuators (cases fixed to the parent link of their joint).
    at = {
        "hip_yaw": ((X_HIP_YAW, y0, Z_HIP_YAW), "z"),
        "hip_roll": ((X_HIP_ROLL, y0, Z_HIP_ROLL), "x"),
        "hip_pitch": ((0, y0, Z_HIP), "y"),
        "knee": ((0, y0, Z_KNEE), "y"),
        "ankle_pitch": ((0, y0, Z_ANKLE), "y"),
        "ankle_roll": ((0, y0, Z_ANKLE_ROLL), "x"),
    }
    act = {j: _actuator(g, j, side, *at[j]) for j in at}
    cut = {j: _cyl(_r(j) + 0.0, _len(j) + 0.0, *at[j]) for j in at}          # exact fit: bolted case
    clear = {j: _cyl(_r(j) + GAP, _len(j) + 2 * GAP, *at[j]) for j in at}   # running clearance

    # Hip yaw bracket: disc on the yaw output, an arm back to a cradle hugging the top of the hip roll actuator.
    hr_r, hr_half = _r("hip_roll"), _len("hip_roll") / 2
    xr = X_HIP_ROLL
    yb = _cyl(_r("hip_yaw"), PLATE, (X_HIP_YAW, y0, Z_YAW_ARM + PLATE / 2), "z")
    yb += _round_z(_box(xr - (hr_half - 1), X_HIP_YAW, y0 - 30, y0 + 30, Z_YAW_ARM, Z_YAW_ARM + PLATE), 6)
    cradle = _round_z(_box(xr - (hr_half - 1), xr + hr_half - 1, y0 - (hr_r - 2), y0 + (hr_r - 2), Z_HIP_ROLL, Z_YAW_ARM + PLATE), 6)
    yb = yb + cradle - cut["hip_roll"]
    p["hip_yaw_bracket"] = _tag(yb, f"hip_yaw_bracket_{side}", C_STRUCT)

    # Hip roll bracket: yoke plates fore and aft of the roll actuator joined by a bridge under it, and a saddle
    # from the front plate over the hip pitch actuator.
    hp_r, hp_half = _r("hip_pitch"), _len("hip_pitch") / 2
    x_out = hr_half + GAP + PLATE
    bridge_top = Z_HIP_ROLL - hr_r - GAP
    rb = _yoke_plates("x", (xr, y0, Z_HIP_ROLL), hr_half + GAP, hr_r + 4, 70, Z_HIP_ROLL - (bridge_top - PLATE))
    rb += _box(xr - x_out, xr + x_out, y0 - 35, y0 + 35, bridge_top - PLATE, bridge_top)
    saddle = _box(xr + hr_half + GAP, hp_r - 12, y0 - hp_half, y0 + hp_half, Z_HIP, Z_HIP + hp_r + PLATE)
    rb = (rb + saddle) - cut["hip_pitch"]
    p["hip_roll_bracket"] = _tag(rb, f"hip_roll_bracket_{side}", C_STRUCT)

    # Thigh: yoke round the hip pitch actuator, beam, collar on the knee actuator (front and top).
    kn_r, kn_half = _r("knee"), _len("knee") / 2
    yoke_half = hp_half + GAP
    full_w = 2 * (yoke_half + PLATE)
    th = _yoke_plates("y", (0, y0, Z_HIP), yoke_half, hp_r + 4, BEAM_X, hp_r + 4)
    th += _beam(y0, Z_KNEE + kn_r + PLATE, Z_HIP - hp_r - 2, full_w)
    collar = _box(-BEAM_X / 2, kn_r + 4, y0 - kn_half, y0 + kn_half, Z_KNEE, Z_KNEE + kn_r + PLATE)
    th = th + collar - cut["knee"]
    p["thigh"] = _tag(th, f"link_thigh_{side}", C_LINK)

    # Shank: yoke round the knee actuator, beam, collar on the ankle pitch actuator.
    ap_r, ap_half = _r("ankle_pitch"), _len("ankle_pitch") / 2
    yoke_half = kn_half + GAP
    full_w = 2 * (yoke_half + PLATE)
    sh = _yoke_plates("y", (0, y0, Z_KNEE), yoke_half, kn_r + 4, BEAM_X, kn_r + 4)
    sh += _beam(y0, Z_ANKLE + ap_r + PLATE, Z_KNEE - kn_r - 2, full_w)
    collar = _box(-(ap_r + 4), ap_r + 4, y0 - ap_half, y0 + ap_half, Z_ANKLE, Z_ANKLE + ap_r + PLATE)
    sh = sh + collar - cut["ankle_pitch"]
    p["shank"] = _tag(sh, f"link_shank_{side}", C_LINK)

    # Ankle bracket: yoke round the ankle pitch actuator, cradle over the ankle roll actuator.
    ar_r, ar_half = _r("ankle_roll"), _len("ankle_roll") / 2
    ab_half = ap_half + GAP
    ab_bot = Z_ANKLE_ROLL + ar_r
    ab = _yoke_plates("y", (0, y0, Z_ANKLE), ab_half, ap_r + 4, 2 * (ar_half - 0.5), Z_ANKLE - ab_bot)
    ab += _box(-(ar_half - 0.5), ar_half - 0.5, y0 - ab_half - PLATE, y0 + ab_half + PLATE, ab_bot, ab_bot + PLATE)
    ab += _box(-(ar_half - 0.5), ar_half - 0.5, y0 - ab_half - PLATE, y0 + ab_half + PLATE, Z_ANKLE_ROLL, ab_bot)
    ab = ab - cut["ankle_roll"]
    p["ankle_bracket"] = _tag(ab, f"ankle_bracket_{side}", C_STRUCT)

    # Foot: sole plate plus a yoke fore and aft of the ankle roll actuator.
    sole = _round_z(_box(FOOT_X - FOOT_L / 2, FOOT_X + FOOT_L / 2, y0 - FOOT_W / 2, y0 + FOOT_W / 2, 0, FOOT_T), 20)
    fy = _yoke_plates("x", (0, y0, Z_ANKLE_ROLL), ar_half + GAP, ar_r + 6, 52, Z_ANKLE_ROLL - FOOT_T + 0.01)
    p["foot"] = _tag(sole + fy, f"foot_{side}", C_LINK)

    axes = {
        "hip_yaw": bd.Axis((X_HIP_YAW, y0, Z_HIP_YAW), (0, 0, 1)),
        "hip_roll": bd.Axis((X_HIP_ROLL, y0, Z_HIP_ROLL), (1, 0, 0)),
        "hip_pitch": bd.Axis((0, y0, Z_HIP), (0, 1, 0)),
        "knee": bd.Axis((0, y0, Z_KNEE), (0, 1, 0)),
        "ankle_pitch": bd.Axis((0, y0, Z_ANKLE), (0, 1, 0)),
        "ankle_roll": bd.Axis((0, y0, Z_ANKLE_ROLL), (1, 0, 0)),
    }
    return p, act, axes, cut


# Kinematic chain: joint -> (parent key, child key); actuator case fixed to the parent.
CHAIN = [
    ("hip_yaw", "pelvis", "hip_yaw_bracket"),
    ("hip_roll", "hip_yaw_bracket", "hip_roll_bracket"),
    ("hip_pitch", "hip_roll_bracket", "thigh"),
    ("knee", "thigh", "shank"),
    ("ankle_pitch", "shank", "ankle_bracket"),
    ("ankle_roll", "ankle_bracket", "foot"),
]


# Exploded view (spec `explode_dir` / `explode_mm`): each part's own move, relative to its parent in the joint chain
# (the portal adds the parent's move). Directions are for the left leg; the right leg mirrors Y. Keys as in leg().
EXPLODE = {
    "pelvis": ((0, 0, 1), 60),
    "actuator_hip_yaw": ((0, 0, -1), 30),       # slides down out of the pelvis
    "hip_yaw_bracket": ((0, 0, -1), 60),
    "actuator_hip_roll": ((-1, 0, 0), 70),      # slides back out of its cradle
    "hip_roll_bracket": ((0, 0.3, -1), 60),
    "actuator_hip_pitch": ((0, 1, 0), 80),      # slides outboard along its axis
    "thigh": ((0, 0.2, -1), 70),
    "actuator_knee": ((0, 1, 0), 80),
    "shank": ((0, 0.2, -1), 70),
    "actuator_ankle_pitch": ((0, 1, 0), 70),
    "ankle_bracket": ((0, 0, -1), 60),
    "actuator_ankle_roll": ((1, 0, 0), 70),     # slides forward out of its cradle
    "foot": ((0, 0, -1), 60),
}


def explode(key, side="left"):
    """(unit direction, mm) of a part's exploded-view move; key as in EXPLODE (no side suffix)."""
    (x, y, z), mm = EXPLODE[key]
    if side == "right":
        y = -y
    n = (x * x + y * y + z * z) ** 0.5
    return (round(x / n, 3), round(y / n, 3), round(z / n, 3)), mm


def limits(joint, side):
    lo, hi = LIMITS[joint]
    if side == "right" and joint in ("hip_roll", "hip_yaw", "ankle_roll"):
        lo, hi = -hi, -lo
    return lo, hi


def pelvis_part(cuts, g=None):
    g = g or _G
    w = HIP_Y + g.r("hip_yaw") + 12
    z0 = g.Z_HIP_YAW - g.len("hip_yaw") / 2 + 2
    x0 = g.X_HIP_YAW
    body = _round_z(_box(x0 - 80, x0 + 80, -w, w, z0, g.PELVIS_TOP), 24)
    body -= _round_z(_box(x0 - 55, x0 + 55, -38, 38, z0, g.PELVIS_TOP - 10), 10)     # centre pocket (battery / electronics bay)
    for c in cuts:
        body -= c
    return _tag(body, "pelvis", C_STRUCT)


def biped_parts(actuators=None):
    """Pelvis and both legs with their joints, standing as built.

    actuators: optional joint -> catalog id overrides, e.g. {"hip_roll": "myactuator-rh-25"}; joints are the keys of
    ACTUATOR. Labels and joint names do not change; the actuator bodies, brackets and axis heights follow the ids.
    """
    g = geometry(actuators)
    legs = {side: leg(side, g) for side in ("left", "right")}
    pelvis = pelvis_part([legs[s][3]["hip_yaw"] for s in legs], g)
    parts = [pelvis]
    for side, (p, act, axes, _) in legs.items():
        p["pelvis"] = pelvis
        for joint, parent, child in CHAIN:
            # Actuator case bolted to the parent link.
            fix = f"mount_{joint}_{side}"
            bd.RigidJoint(fix, p[parent], bd.Location())
            bd.RigidJoint(fix, act[joint], bd.Location())
            p[parent].joints[fix].connect_to(act[joint].joints[fix])
            # The joint itself.
            name = f"{joint}_{side}"
            j = bd.RevoluteJoint(name, p[parent], axis=axes[joint], angular_range=limits(joint, side))
            bd.RigidJoint(name, p[child], j.location)
            j.connect_to(p[child].joints[name], angle=0)
        parts += [p[k] for k in ("hip_yaw_bracket", "hip_roll_bracket", "thigh", "shank", "ankle_bracket", "foot")]
        parts += list(act.values())
    return parts


def _both(**v):
    out = {}
    for side in ("left", "right"):
        for j, a in v.items():
            out[f"{j}_{side}"] = a
    return out


def biped_assembly(actuators=None, label="daedalus_biped"):
    """biped_parts() as a free-floating assembly with the named poses and the squat motion."""
    parts = biped_parts(actuators)
    assembly = bd.Compound(children=parts, label=label)
    bb = assembly.bounding_box()
    assert abs(bb.min.Z) < 0.05, f"soles must sit on z = 0, got {bb.min.Z}"
    free(assembly)
    mechanism_state(assembly, "standing")
    mechanism_state(assembly, "squat", **_both(**SQUAT))
    mechanism_state(assembly, "swing", hip_pitch_left=-60, knee_left=70, ankle_pitch_left=-10,
                    hip_pitch_right=20, ankle_pitch_right=-20)
    mechanism_state(assembly, "splay", hip_roll_left=30, hip_roll_right=-30, hip_yaw_left=30, hip_yaw_right=-30,
                    ankle_roll_left=-25, ankle_roll_right=25)
    configuration_sequence(assembly, "squat_cycle", [(0, "standing"), (2, "squat"), (4, "standing")])
    return assembly


# The humanoid's leg actuators (user-approved upgrades for a 36 kg humanoid carrying 2 kg).
HUMANOID_ACTUATORS = {
    "hip_roll": "myactuator-rh-25",
    "ankle_pitch": "myactuator-x10-200",
    "ankle_roll": "myactuator-x8-120",
}


@model
def biped():
    return biped_assembly()


@model
def biped_humanoid_legs():
    """The same legs with HUMANOID_ACTUATORS: a check model for the overrides (no spec or GLB of its own)."""
    return biped_assembly(HUMANOID_ACTUATORS)


if __name__ == "__main__":
    biped()
    biped_humanoid_legs()
