"""Daedalus expressive head: an Eva-inspired mechanical face that replaces the humanoid's head.

Inspired by "Facially expressive humanoid robotic face" (Eva), Z. Faraj, M. Selamet, C. Morales, P. Torres,
M. Hossain, B. Chen, H. Lipson, Columbia University, HardwareX 8 (2020) e00117, design files
doi:10.5281/zenodo.3539723, released under the BSD-3-Clause licence. Nothing from Eva's files is used here: this
module is drawn from the paper's published description only (servo-driven face muscles pulling steel wires in Bowden
tubes, a ~2 mm Ecoflex 00-30 mask over a skull matched to the mask profile, a two-servo jaw, eyes with a shared
vertical drive, per-eye horizontal drives and eyelid drives, a Raspberry Pi with two 16-channel PWM boards). Eva's
expression set (FACS action units) is reproduced as data in the spec. Credit for the concept belongs to the Eva
authors; any errors in this adaptation are ours.

What differs from Eva: scaled to the 1.28 m Daedalus humanoid (a child-proportioned head, 148 x 186 x 216 mm instead
of adult size); cameras inside both eyeballs, two microphones and a speaker (Eva had none); the humanoid's existing
neck yaw + pitch (two STS3250) replaces Eva's 6-servo Stewart neck; the jaw uses two catalog XL330 servos instead of
micro servos for more opening torque; eyelids are upper + lower per eye, the lower lid coupled to the upper (mimic).

Module frame: origin on the humanoid's neck-pitch axis, +X forward (the face), +Y left, +Z up. On the humanoid,
translate by the neck_pitch origin (`HUMANOID_NECK_PITCH`) and make `neck_adapter` the child of `neck_pitch` in
place of `head` (the adapter's yoke plates straddle the STS3250 exactly where the humanoid head's plates do).

Parts (labels = GLB node names):
  skull sections  skull_base, skull_back, skull_crown, skull_face, jaw (printed PETG, 2.5 mm, matched to the mask)
  skin            mask (face, forehead, nose), mask_chin (moves with the jaw)
  face muscles    12 micro servos: upper bank (brow inner, brow outer, cheek; x2) on bank_upper_bracket, lower bank
                  (lip corner up, lip corner down; x2, upper lip, lower lip) on the skull base; each pulls a steel wire
                  in a Bowden tube (bowden_<muscle>) to a wire anchor bonded into the mask (anchor_<muscle>), which
                  slides in a pocket of the skull (prismatic joint, +travel = the skin moves along the joint axis).
  jaw             two XL330 servos on the jaw hinge (actuator_jaw_left/right both drive `jaw`)
  eyes            eye_frame; eye_gimbal_<side> (eye_pitch, one shared servo; the right gimbal mimics through a link);
                  eyeball_<side> (eye_yaw_<side>) with camera_eye_<side> inside; eyelid_upper_<side> driven,
                  eyelid_lower_<side> coupled (mimic, -0.4)
  sound           mic_left / mic_right in the skull sides (ears), speaker behind a grille in the back
  electronics     pi (Raspberry Pi 5, two CSI ports for the eye cameras), servo_hat_1/2 (16-ch PCA9685), fan,
                  psu_5v (48 V -> 5 V buck from the humanoid bus)
  neck            neck_adapter

Signs: revolute + by the right-hand rule about the joint axis (jaw + opens; eyelid_upper + closes; eye_pitch + looks
down; eye_yaw + looks left).

    cad run cad/modules/expressive_head.py              # build (document id printed)
    cad model export <id> portal/public/models/expressive_head.glb
    cad run cad/modules/expressive_head.py --spec       # writes spec/examples/expressive_head.robot.json
    cad run cad/modules/expressive_head.py --check      # mass, CoM, neck torque, humanoid neck/torso clearance
"""
import json
import math
import sys
from pathlib import Path

import build123d as bd
from cad import model
from cad.build123d import configuration_sequence, free, mechanism_state

REPO = Path(__file__).resolve().parent.parent.parent

# ---- Interface to the humanoid ---------------------------------------------------------------------------------
HUMANOID_NECK_PITCH = (-58.4, 0.0, 1127.4)   # neck_pitch origin in spec/examples/humanoid.robot.json
NECK_SERVO = dict(r=17.5, length=45.2)       # STS3250 proxy on the humanoid (catalog feetech-sts3250)
YOKE_Y = NECK_SERVO["length"] / 2 + 1.0      # inner face of the yoke plates (humanoid: l_np / 2 + GAP)
PLATE = 8.0
TORSO_TOP_Z = -34.5                          # humanoid torso top, relative to the neck-pitch axis
TORSO_HALF_X = 80.0                          # torso is 160 deep, centred on the neck axis

# ---- Head profile (mask outer surface): z, front x, back x, half width; superellipse sections ------------------
PROFILE = [
    (40, 75, -45, 50),
    (70, 95, -65, 62),
    (100, 103, -76, 70),
    (140, 106, -80, 74),
    (175, 104, -78, 74),
    (210, 88, -68, 66),
    (238, 58, -45, 46),
    (251, 34, -26, 28),
    (259, 9, -5, 7),
]
SUPER_N = 2.4
T_MASK = 2.0      # Ecoflex 00-30 mask
T_SKULL = 2.5     # printed skull wall
X_SEAM = 21.3     # mask / face section seam (just ahead of the ears; off-grid so no loft vertex lies on it)
Z_BASE = 52.0     # skull base plate bottom
Z_CROWN = 180.0   # back / crown split
# Jaw
Z_MOUTH = 85.0
JAW_HINGE = (35.0, 92.0)     # x, z (temporomandibular joint)
JAW_LIMITS = (0, 25)
JAW_SWEEP = 27.0             # skull is kept clear of the jaw over this angle
# Eyes
EYE = dict(x=90.0, y=29.0, z=150.0, r=12.0)
LID_R = (12.8, 13.8)
EYE_PITCH_LIMITS = (-20, 20)
EYE_YAW_LIMITS = (-30, 30)
LID_LIMITS = (-15, 45)
LID_LOWER_RATIO = -0.4

# Micro servo proxy (MG90S class: 22.8 x 12.2 x 28.5 mm body, 13.4 g, ~0.18 N.m @ 4.8 V); not in the catalog.
MICRO = (22.8, 12.2, 28.5)
MICRO_KG = 0.0134
JAW_ACT = "servo-6kgcm"      # Dynamixel XL330-M288-T, catalog
JAW_R, JAW_L = 13.0, 34.0

# Face muscles: name -> (y, z on the face, axis for the left side, travel limits mm, bank, slot y, parent)
MUSCLES = {
    "brow_inner": (14, 178, (-0.4, 0.25, 0.88), (-5, 8), "upper", 7.6, "skull_face"),
    "brow_outer": (40, 178, (-0.45, 0.25, 0.86), (0, 8), "upper", 22.8, "skull_face"),
    "cheek": (38, 118, (-0.3, 0.3, 0.905), (0, 8), "upper", 38.0, "skull_face"),
    "lip_corner_up": (25, 93, (-0.4, 0.55, 0.733), (0, 12), "lower", 22.8, "skull_face"),
    "lip_corner_down": (26, 76, (-0.55, 0.4, -0.73), (0, 10), "lower", 38.0, "jaw"),
    "upper_lip": (0, 96, (0, 0, 1), (0, 8), "lower", 7.6, "skull_face"),
    "lower_lip": (0, 74, (-0.5, 0, -0.866), (0, 10), "lower", -7.6, "jaw"),
}
CENTRE_MUSCLES = ("upper_lip", "lower_lip")
UPPER_BANK = dict(x=(20.0, 42.8), z0=183.0)       # servo bodies stand on bank_upper_bracket (z 180..183)
LOWER_BANK = dict(x=(-10.0, 12.8), z0=Z_BASE + 4)  # servo bodies stand on the skull base

# Electronics and sensors: label -> (box x0, x1, y0, y1, z0, z1), kg, layer, name
BOXES = {
    "pi": ((-60, -43, -42.5, 42.5, 112, 168), 0.046, "electronics", "Raspberry Pi 5 (2 x CSI for the eye cameras)"),
    "servo_hat_1": ((-42, -30, -32.5, 32.5, 112, 168), 0.022, "electronics", "16-ch PWM servo HAT (PCA9685) #1"),
    "servo_hat_2": ((-29, -17, -32.5, 32.5, 112, 168), 0.022, "electronics", "16-ch PWM servo HAT (PCA9685) #2"),
    "fan": ((-50, -20, -15, 15, 171, 181), 0.008, "electronics", "30 mm 5 V fan"),
    "psu_5v": ((-48, -12, -27.5, 27.5, 58, 78), 0.060, "electronics", "48 V -> 5 V 15 A buck converter"),
}
SPEAKER = dict(x=-52.0, z=95.0, r=14.0, t=8.0, kg=0.015)
MIC = dict(x=5.0, z=140.0, size=(12.0, 3.0, 12.0), kg=0.002)
CAMERA_KG = 0.003

C_SKULL = "#DCE6EA"
C_SKIN = "#E8C4A8"
C_MOTOR = "#2BA9BF"
C_STRUCT = "#1C2429"
C_ELEC = "#6E7F73"
C_SENSOR = "#B89A6A"
C_TUBE = "#F2F2F2"
C_EYE = "#F7F7F2"
C_ANCHOR = "#C0504D"

PETG = 1.27          # g/cm3
ECOFLEX = 1.07
PTFE = 2.2


# ---- Helpers -----------------------------------------------------------------------------------------------------
def _tag(shape, label, color):
    if isinstance(shape, list):
        shape = bd.Compound(children=shape) if len(shape) > 1 else shape[0]
    shape.label = label
    shape.color = color
    return shape


def _box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    z0, z1 = sorted((z0, z1))
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def _cyl(r, length, at, axis):
    rot = {"x": bd.Rot(0, 90, 0), "y": bd.Rot(90, 0, 0), "z": bd.Rot(0, 0, 0)}[axis]
    return bd.Pos(*at) * rot * bd.Cylinder(r, length)


def _rod(p, q, r):
    """Cylinder of radius r from p to q, with a ball at q (Bowden tube segment)."""
    p, q = bd.Vector(*p), bd.Vector(*q)
    d = q - p
    c = bd.Solid.make_cylinder(r, d.length, bd.Plane(origin=p, z_dir=d))
    return c + bd.Pos(q) * bd.Sphere(r)


def _unit(v):
    n = math.sqrt(sum(x * x for x in v)) or 1.0
    return tuple(round(x / n, 4) + 0.0 for x in v)


def _about(shape, centre, axis, deg):
    """Rotate shape about an axis through centre (axis 'x' | 'y' | 'z')."""
    rot = {"x": bd.Rot(deg, 0, 0), "y": bd.Rot(0, deg, 0), "z": bd.Rot(0, 0, deg)}[axis]
    return bd.Pos(*centre) * rot * bd.Pos(-centre[0], -centre[1], -centre[2]) * shape


def _solid(shape):
    """Largest solid of a boolean result (drops slivers)."""
    sols = shape.solids()
    return max(sols, key=lambda s: s.volume) if sols else shape


# ---- Head surfaces ---------------------------------------------------------------------------------------------
def _section(z, xf, xb, w, inset, n=36):
    a = (xf - xb) / 2 - inset
    b = w - inset
    cx = (xf + xb) / 2
    pts = []
    for i in range(n):
        t = 2 * math.pi * i / n + 1.15 * math.pi   # spline seam at the back-right, away from every cut
        c, s = math.cos(t), math.sin(t)
        x = cx + a * math.copysign(abs(c) ** (2 / SUPER_N), c)
        y = b * math.copysign(abs(s) ** (2 / SUPER_N), s)
        pts.append(bd.Vector(x, y, z))
    return bd.Wire([bd.Edge.make_spline(pts, periodic=True)])


_SURF = {}


def head_solid(inset):
    """The head volume inside the mask's outer surface, inset by `inset` mm (approximate normal offset)."""
    if inset not in _SURF:
        wires = []
        last = len(PROFILE) - 1
        for i, (z, xf, xb, w) in enumerate(PROFILE):
            dz = -inset if i == last else (-1.0 if i == 0 and inset else 0.0)   # inner bottoms open the shells
            wires.append(_section(z + dz, xf, xb, w, inset))
        _SURF[inset] = bd.Solid.make_loft(wires, ruled=False)
    return _SURF[inset]


def front_x(y, z, inset=0.0):
    """x of the head surface (inset) along a ray in +x at (y, z)."""
    probe = _box(-200, 300, y - 0.25, y + 0.25, z - 0.25, z + 0.25) & head_solid(inset)
    return probe.bounding_box().max.X


def inner_y(x, z, inset):
    probe = _box(x - 0.25, x + 0.25, 0, 200, z - 0.25, z + 0.25) & head_solid(inset)
    return probe.bounding_box().max.Y


def jaw_box():
    hx, hz = JAW_HINGE
    return _box(hx, 300, -200, 200, -100, Z_MOUTH)


def jaw_sweep():
    """Everything the jaw (and mask_chin) passes through from closed to JAW_SWEEP degrees, plus 1 mm."""
    hx, hz = JAW_HINGE
    b = _box(hx - 1, 300, -200, 200, -100, Z_MOUTH + 1)
    out = b
    for a in (7, 14, 21, JAW_SWEEP):
        out = out + _about(b, (hx, 0, hz), "y", a)
    return out


# ---- Rig: parts + joints -----------------------------------------------------------------------------------------
class Rig:
    def __init__(self):
        self.parts = {}
        self.joints = []
        self.meta = {}   # label -> dict(layer, kg, name, ...)

    def add(self, shape, label, color, layer, **meta):
        shape = _tag(shape, label, color)
        assert label not in self.parts, label
        self.parts[label] = shape
        self.meta[label] = dict(layer=layer, **meta)
        return shape

    def fasten(self, name, parent, child, origin=None):
        p, c = self.parts[parent], self.parts[child]
        bd.RigidJoint(name, p, bd.Location())
        bd.RigidJoint(name, c, bd.Location())
        p.joints[name].connect_to(c.joints[name])
        cc = c.center()
        self.joints.append(dict(name=name, type="fixed", parent=parent, child=child, axis=[0.0, 0.0, 1.0],
                                origin_mm=list(origin) if origin else [cc.X, cc.Y, cc.Z]))

    def revolute(self, name, parent, child, at, axis, rng, actuator=None, mimic=None):
        p, c = self.parts[parent], self.parts[child]
        j = bd.RevoluteJoint(name, p, axis=bd.Axis(at, axis), angular_range=rng)
        bd.RigidJoint(name, c, j.location)
        j.connect_to(c.joints[name], angle=0)
        rec = dict(name=name, type="revolute", parent=parent, child=child, axis=list(_unit(axis)),
                   origin_mm=list(at), limits_deg=list(rng))
        if actuator:
            rec["actuator"] = actuator
        if mimic:
            rec["mimic"] = mimic
        self.joints.append(rec)

    def slide(self, name, parent, child, at, direction, rng):
        p, c = self.parts[parent], self.parts[child]
        j = bd.LinearJoint(name, p, axis=bd.Axis(at, direction), linear_range=rng)
        bd.RigidJoint(name, c, bd.Location(at))
        j.connect_to(c.joints[name], position=0)
        self.joints.append(dict(name=name, type="prismatic", parent=parent, child=child,
                                axis=list(_unit(direction)), origin_mm=list(at), limits_mm=list(rng)))


def micro_servo(rig, joint, centre, dims, parent, out_dir):
    """MG90S-class proxy box (dims along x, y, z); returns the horn point (2 mm off the output face)."""
    cx, cy, cz = centre
    dx, dy, dz = dims
    rig.add(_box(cx - dx / 2, cx + dx / 2, cy - dy / 2, cy + dy / 2, cz - dz / 2, cz + dz / 2),
            f"actuator_{joint}", C_MOTOR, "actuators", kg=MICRO_KG, drives=joint, proxy=True,
            name=f"{joint.replace('_', ' ').capitalize()} micro servo (MG90S class)")
    rig.fasten(f"{joint}_mount", parent, f"actuator_{joint}", origin=centre)
    half = {0: dx, 1: dy, 2: dz}[[abs(v) for v in out_dir].index(1)] / 2
    return tuple(c + o * (half + 2) for c, o in zip(centre, out_dir))


# ---- Build ---------------------------------------------------------------------------------------------------------
def build():
    rig = Rig()
    S0, S2, S25, S45 = (head_solid(t) for t in (0.0, T_MASK, T_SKULL, T_MASK + T_SKULL))
    sweep = jaw_sweep()
    hx, hz = JAW_HINGE
    ex, ey, ez, er = EYE["x"], EYE["y"], EYE["z"], EYE["r"]
    sides = (("left", 1), ("right", -1))

    # Neck adapter: yoke plates straddling the humanoid's neck-pitch servo, a platform under the skull base.
    adapter = None
    for s in (1, -1):
        y0, y1 = s * YOKE_Y, s * (YOKE_Y + PLATE)
        disc = _cyl(NECK_SERVO["r"] + 4, PLATE, (0, (y0 + y1) / 2, 0), "y")
        strip = _box(-20, 5, y0, y1, 0, Z_BASE)
        adapter = disc + strip if adapter is None else adapter + disc + strip
    adapter += _box(-40, 5, -(YOKE_Y + PLATE), YOKE_Y + PLATE, Z_BASE - 6, Z_BASE)
    rig.add(adapter, "neck_adapter", C_STRUCT, "structure", density=PETG * 0.6,
            name="Neck adapter (to the humanoid neck pitch)")

    # Skull sections: printed shells matched to the mask (front: under the mask; back: the outer surface).
    front_shell = (S2 - S45) & _box(X_SEAM, 300, -200, 200, Z_BASE + 4, 400)
    back_shell = (S0 - S25) & _box(-300, X_SEAM, -200, 200, Z_BASE + 4, 400)
    base = (S25 & _box(-300, 300, -200, 200, Z_BASE, Z_BASE + 4)) - sweep
    rig.add(_solid(base), "skull_base", C_SKULL, "structure", density=PETG * 0.9, name="Skull base plate")
    rig.fasten("skull_base_mount", "neck_adapter", "skull_base")

    eye_cut = None
    for _, s in sides:
        c = _cyl(18, 60, (ex + 10, s * ey, ez), "x")
        eye_cut = c if eye_cut is None else eye_cut + c

    # Muscle anchors and the pockets they slide in.
    anchors = {}
    pockets_face, pockets_jaw = [], []
    for m, (y, z, ax, lim, bank, slot, parent) in MUSCLES.items():
        for side, s in (sides if m not in CENTRE_MUSCLES else (("center", 1),)):
            name = m if side == "center" else f"{m}_{side}"
            yy = s * y
            axis = _unit((ax[0], s * ax[1], ax[2]))
            fx = front_x(yy, z, T_MASK)
            p = (fx - 2.2, yy, z)     # recessed 1 mm into the skull pocket
            a = _box(p[0] - 1.2, p[0] + 1.2, yy - 3.5, yy + 3.5, z - 3.5, z + 3.5) & S2
            anchors[name] = (p, axis, lim, parent, bank, slot * (1 if side != "right" else -1), m)
            rig.add(a, f"anchor_{name}", C_ANCHOR, "skin", density=PETG,
                    name=f"Wire anchor, {m.replace('_', ' ')}" + ("" if side == "center" else f" ({side})"))
            sweep_box = None
            for t in lim:
                q = [p[i] + axis[i] * t for i in range(3)]
                bb = _box(q[0] - 2.5, q[0] + 2.5, q[1] - 4.5, q[1] + 4.5, q[2] - 4.5, q[2] + 4.5)
                sweep_box = bb if sweep_box is None else sweep_box + bb
            hull = _box(*(v for i in range(3) for v in (
                min(p[i] + axis[i] * t for t in lim) - (2.5 if i == 0 else 4.5),
                max(p[i] + axis[i] * t for t in lim) + (2.5 if i == 0 else 4.5))))
            (pockets_jaw if parent == "jaw" else pockets_face).append(hull)

    face = front_shell - sweep - eye_cut
    for pk in pockets_face:
        face = face - pk
    rig.add(_solid(face), "skull_face", C_SKULL, "structure", density=PETG * 0.9, name="Skull, face section")
    rig.fasten("skull_face_mount", "skull_base", "skull_face")

    mic_holes = _cyl(1.5, 300, (MIC["x"], 0, MIC["z"]), "y")
    grille = None
    for dy in (-8, 0, 8):
        for dz in (-8, 0, 8):
            g = _cyl(2, 40, (SPEAKER["x"] - 30, dy, SPEAKER["z"] + dz), "x")
            grille = g if grille is None else grille + g
    back = back_shell - sweep - mic_holes - grille
    rig.add(_solid(back & _box(-300, 300, -200, 200, 0, Z_CROWN)), "skull_back", C_SKULL, "structure",
            density=PETG * 0.9, name="Skull, back section (service cover)")
    rig.fasten("skull_back_mount", "skull_base", "skull_back")
    vent = None
    for dy in (-8, 0, 8):
        v = _box(-48, -22, dy - 1.5, dy + 1.5, 150, 300)
        vent = v if vent is None else vent + v
    crown = (back & _box(-300, 300, -200, 200, Z_CROWN, 400)) - vent
    rig.add(_solid(crown), "skull_crown", C_SKULL, "structure", density=PETG * 0.9,
            name="Skull, crown section (fan exhaust)")
    rig.fasten("skull_crown_mount", "skull_back", "skull_crown")

    # Mask (skin): face + forehead ahead of the seam, with a nose; the chin part moves with the jaw.
    shell_skin = S0 - S2
    fx_n = front_x(0, 104, T_MASK)
    nose = bd.Solid.make_loft([
        bd.Wire.make_polygon([(fx_n - 3, 15, 104), (fx_n + 17, 0, 104), (fx_n - 3, -15, 104)], close=True),
        bd.Wire.make_polygon([(fx_n - 3, 6, 140), (fx_n + 2, 0, 140), (fx_n - 3, -6, 140)], close=True)])
    mask = ((shell_skin & _box(X_SEAM, 300, -200, 200, Z_BASE + 4, 400)) - sweep) + (nose - S2)
    mask = mask - _cyl(16, 60, (ex + 10, ey, ez), "x") - _cyl(16, 60, (ex + 10, -ey, ez), "x")
    rig.add(_solid(mask), "mask", C_SKIN, "skin", density=ECOFLEX,
            name="Silicone mask (Ecoflex 00-30, 2 mm)")
    rig.fasten("mask_mount", "skull_face", "mask")

    # Jaw: shell section ahead of the hinge plane, floor, hinge lugs on both servos.
    jaw = ((S2 - S45) & jaw_box()) + (S45 & _box(hx, 300, -200, 200, 40, 43) & jaw_box())
    for s in (1, -1):
        lug = _cyl(9, 3, (hx, s * 58.5, hz), "y") + (_box(hx, hx + 14, s * 57, s * 70, Z_MOUTH - 25, Z_MOUTH) & S2)
        jaw = jaw + lug
    for pk in pockets_jaw:
        jaw = jaw - pk
    rig.add(jaw, "jaw", C_SKULL, "links", density=PETG * 0.9, name="Jaw")
    rig.add(_solid(shell_skin & jaw_box()), "mask_chin", C_SKIN, "skin", density=ECOFLEX,
            name="Silicone mask, chin and lower lip")

    # Jaw servos on the hinge axis, cases on the skull base via the face section.
    for side, s in sides:
        at = (hx, s * (22.5 + JAW_L / 2), hz)
        rig.add(_cyl(JAW_R, JAW_L, at, "y"), f"actuator_jaw_{side}", C_MOTOR, "actuators",
                actuator=JAW_ACT, drives="jaw", proxy=True, name=f"Jaw actuator ({side})")
        rig.fasten(f"jaw_{side}_mount", "skull_face", f"actuator_jaw_{side}", origin=at)
    rig.revolute("jaw", "skull_face", "jaw", (hx, 0, hz), (0, 1, 0), JAW_LIMITS, JAW_ACT)
    rig.fasten("mask_chin_mount", "jaw", "mask_chin")

    # Eyes: frame (back plate + bridge), gimbals, eyeballs with cameras, lids.
    frame = (_box(ex - 32, ex - 28, -90, 90, ez - 10, ez + 10) & S45) + _box(ex - 28, ex + 2, -11.5, 11.5,
                                                                              ez - 5, ez + 5)
    rig.add(frame, "eye_frame", C_STRUCT, "structure", density=PETG * 0.6, name="Eye frame")
    rig.fasten("eye_frame_mount", "skull_face", "eye_frame")
    for side, s in sides:
        yc = s * ey
        c = (ex, yc, ez)
        g = _box(ex - 17, ex - 14, yc - 4, yc + 4, ez - 17.5, ez + 17.5)
        for sz in (1, -1):
            g += _box(ex - 17, ex - 1, yc - 4, yc + 4, ez + sz * 15, ez + sz * 17.5)
        g += _box(ex - 17, ex - 1, yc - s * 14.5, yc - s * 16.5, ez - 4, ez + 4)   # inner pitch lug
        g += _box(ex - 17, ex - 14, yc - s * 4, yc - s * 16.5, ez - 4, ez + 4)
        rig.add(g, f"eye_gimbal_{side}", C_STRUCT, "links", density=PETG, name=f"Eye gimbal ({side})")
        seam_back = bd.Pos(*c) * bd.Rot(0, 0, 180)    # sphere seam to the back: booleans across it fail
        ball = seam_back * (bd.Sphere(er) - bd.Sphere(er - 1.5)) - _cyl(4, 10, (ex + er, yc, ez), "x")
        rig.add(ball, f"eyeball_{side}", C_EYE, "links", density=PETG, name=f"Eyeball ({side})")
        cam = _box(ex - 5, ex + 5, yc - 4.25, yc + 4.25, ez - 4.25, ez + 4.25) + \
            _cyl(3.5, 6.5, (ex + 8.25, yc, ez), "x")
        rig.add(cam, f"camera_eye_{side}", C_SENSOR, "sensors", kg=CAMERA_KG, proxy=True,
                name=f"Eye camera ({side}, 8.5 mm module, lens = pupil)")
        shell_l = seam_back * (bd.Sphere(LID_R[1]) - bd.Sphere(LID_R[0]))
        upper = shell_l & _box(ex + 3, ex + 30, yc - 30, yc + 30, ez + 5, ez + 30)
        shell_lo = seam_back * (bd.Sphere(LID_R[1] + 1.1) - bd.Sphere(LID_R[0] + 1.1))   # closes over the upper
        lower = shell_lo & _box(ex + 3, ex + 30, yc - 30, yc + 30, ez - 30, ez - 7)
        assert upper.volume > 50 and lower.volume > 30, "eyelid boolean failed"
        rig.add(upper, f"eyelid_upper_{side}", C_SKIN, "links", density=PETG, name=f"Upper eyelid ({side})")
        rig.add(lower, f"eyelid_lower_{side}", C_SKIN, "links", density=PETG, name=f"Lower eyelid ({side})")

    # Eye servos behind the frame plate: shared pitch (centre), yaw per eye; eyelid servos above.
    xs = ex - 32 - MICRO[2] / 2
    micro_servo(rig, "eye_pitch", (xs, 0, ez), (MICRO[2], MICRO[1], MICRO[0]), "eye_frame", (1, 0, 0))
    for side, s in sides:
        micro_servo(rig, f"eye_yaw_{side}", (xs, s * ey, ez), (MICRO[2], MICRO[1], MICRO[0]), "eye_frame", (1, 0, 0))
        micro_servo(rig, f"eyelid_upper_{side}", (xs, s * 25.4, ez + 19.1), (MICRO[2], MICRO[0], MICRO[1]),
                    "eye_frame", (1, 0, 0))
    rig.revolute("eye_pitch", "eye_frame", "eye_gimbal_left", (ex, ey, ez), (0, 1, 0), EYE_PITCH_LIMITS)
    rig.revolute("eye_pitch_right", "eye_frame", "eye_gimbal_right", (ex, -ey, ez), (0, 1, 0), EYE_PITCH_LIMITS,
                 mimic={"joint": "eye_pitch", "ratio": 1.0})
    for side, s in sides:
        c = (ex, s * ey, ez)
        rig.revolute(f"eye_yaw_{side}", f"eye_gimbal_{side}", f"eyeball_{side}", c, (0, 0, 1), EYE_YAW_LIMITS)
        rig.fasten(f"camera_eye_{side}_mount", f"eyeball_{side}", f"camera_eye_{side}")
        rig.revolute(f"eyelid_upper_{side}", "eye_frame", f"eyelid_upper_{side}", c, (0, 1, 0), LID_LIMITS)
        lo = sorted((LID_LOWER_RATIO * LID_LIMITS[0], LID_LOWER_RATIO * LID_LIMITS[1]))
        rig.revolute(f"eyelid_lower_{side}", "eye_frame", f"eyelid_lower_{side}", c, (0, 1, 0), lo,
                     mimic={"joint": f"eyelid_upper_{side}", "ratio": LID_LOWER_RATIO})

    # Muscle banks.
    ux0, ux1 = UPPER_BANK["x"]
    br = _box(ux0 - 2, ux1 + 2, -90, 90, UPPER_BANK["z0"] - 3, UPPER_BANK["z0"]) & S45
    rig.add(br, "bank_upper_bracket", C_STRUCT, "structure", density=PETG * 0.6, name="Upper muscle bank bracket")
    rig.fasten("bank_upper_bracket_mount", "skull_face", "bank_upper_bracket")
    horns = {}
    for name, (p, axis, lim, parent, bank, slot, m) in anchors.items():
        if bank == "upper":
            x0, x1, z0, mount = ux0, ux1, UPPER_BANK["z0"], "bank_upper_bracket"
        else:
            (x0, x1), z0, mount = LOWER_BANK["x"], LOWER_BANK["z0"], "skull_base"
        centre = ((x0 + x1) / 2, slot, z0 + MICRO[2] / 2)
        horns[name] = micro_servo(rig, name, centre, (MICRO[0], MICRO[1], MICRO[2]), mount, (0, 0, 1))

    # Muscle joints and Bowden tubes (simple polylines: servo horn -> waypoints -> exit through the skull).
    for name, (p, axis, lim, parent, bank, slot, m) in anchors.items():
        axis = _unit(axis)
        rig.slide(name, parent, f"anchor_{name}", p, axis, lim)
        s = 1 if p[1] >= 0 else -1
        h = horns[name]
        far = [p[i] + axis[i] * (lim[1] + 9) for i in range(3)]
        exit_ = (front_x(far[1], far[2], T_MASK + T_SKULL) - 4, far[1], far[2])
        if m in ("brow_inner", "brow_outer"):
            path, jaw_path = [h, (h[0], h[1], 214), (62, h[1] * 1.15, 212), exit_], None
        elif m == "cheek":
            path, jaw_path = [h, (h[0], h[1], 216), (48, s * 41, 216), (56, s * 53, 200), (68, s * 55, 140),
                              exit_], None
        elif m == "lip_corner_up":
            path, jaw_path = [h, (h[0], h[1], 112), (22, s * 22, 114), (60, s * 28, 110), exit_], None
        elif m == "upper_lip":
            path, jaw_path = [h, (h[0], h[1], 110), (40, 4, 112), exit_], None
        else:   # lower lip, lip corner down: two pieces, the second fixed in the jaw
            zj = 76 if m == "lower_lip" else 70
            yj = h[1]
            path = [h, (16, yj, h[2]), (16, yj, zj), (21, yj, zj)]
            jaw_path = [(37, yj, zj), (55, yj, zj - 4), exit_]
        tube = None
        for a, b in zip(path, path[1:]):
            seg = _rod(a, b, 1.5)
            tube = seg if tube is None else tube + seg
        rig.add(tube, f"bowden_{name}", C_TUBE, "structure", density=PTFE * 0.75,
                name=f"Bowden tube, {m.replace('_', ' ')}" + ("" if s == 0 else ""))
        rig.fasten(f"bowden_{name}_mount", "skull_base" if bank == "lower" else "bank_upper_bracket",
                   f"bowden_{name}")
        if jaw_path:
            tube = None
            for a, b in zip(jaw_path, jaw_path[1:]):
                seg = _rod(a, b, 1.5)
                tube = seg if tube is None else tube + seg
            rig.add(tube, f"bowden_{name}_jaw", C_TUBE, "structure", density=PTFE * 0.75,
                    name=f"Bowden tube, {m.replace('_', ' ')} (jaw side)")
            rig.fasten(f"bowden_{name}_jaw_mount", "jaw", f"bowden_{name}_jaw")

    # Electronics, speaker, microphones.
    for lab, (b, kg, layer, nm) in BOXES.items():
        rig.add(_box(*b), lab, C_ELEC, layer, kg=kg, proxy=True, name=nm)
        rig.fasten(f"{lab}_mount", "skull_back" if lab != "psu_5v" else "skull_base", lab)
    rig.add(_cyl(SPEAKER["r"], SPEAKER["t"], (SPEAKER["x"], 0, SPEAKER["z"]), "x"), "speaker", C_ELEC,
            "electronics", kg=SPEAKER["kg"], proxy=True, name="Speaker, 28 mm (I2S amplifier on the Pi)")
    rig.fasten("speaker_mount", "skull_back", "speaker")
    for side, s in sides:
        yi = inner_y(MIC["x"], MIC["z"], T_SKULL)
        mx, my, mz = MIC["size"]
        rig.add(_box(MIC["x"] - mx / 2, MIC["x"] + mx / 2, s * (yi - 1.5), s * (yi - 1.5 - my),
                     MIC["z"] - mz / 2, MIC["z"] + mz / 2), f"mic_{side}", C_SENSOR, "sensors", kg=MIC["kg"],
                proxy=True, name=f"Microphone ({side} ear, I2S MEMS)")
        rig.fasten(f"mic_{side}_mount", "skull_back", f"mic_{side}")
    return rig


# ---- Expressions (FACS, after Eva's table) ------------------------------------------------------------------------
def _lr(m, v):
    return [(f"{m}_left", v), (f"{m}_right", v)]


ACTION_UNITS = [
    (1, "Inner brow raiser", _lr("brow_inner", 6)),
    (2, "Outer brow raiser", _lr("brow_outer", 7)),
    (4, "Brow lowerer", _lr("brow_inner", -5)),
    (5, "Upper lid raiser", _lr("eyelid_upper", -15)),
    (6, "Cheek raiser", _lr("cheek", 6)),
    (7, "Lid tightener", _lr("eyelid_upper", 20)),
    (9, "Nose wrinkler", [("upper_lip", 5)] + _lr("cheek", 4)),
    (10, "Upper lip raiser", [("upper_lip", 8)]),
    (11, "Nasolabial deepener", _lr("cheek", 3) + _lr("lip_corner_up", 3)),
    (12, "Lip corner puller", _lr("lip_corner_up", 12)),
    (15, "Lip corner depressor", _lr("lip_corner_down", 9)),
    (16, "Lower lip depressor", [("lower_lip", 9)]),
    (20, "Lip stretcher", _lr("lip_corner_up", 5) + _lr("lip_corner_down", 5)),
    (26, "Jaw drop", [("jaw", 15)]),
]
EMOTIONS = {
    "neutral": {},
    "joy": {"6": 1, "12": 1},
    "surprise": {"1": 1, "2": 1, "5": 1, "26": 1},
    "fear": {"1": 1, "2": 1, "4": 0.6, "5": 1, "20": 1, "26": 0.6},
    "sadness": {"1": 1, "4": 0.6, "11": 1, "15": 1},
    "disgust": {"9": 1, "15": 1, "16": 1, "26": 0.4},
    "anger": {"4": 1, "5": 0.7, "7": 1, "10": 1, "26": 0.4},
}


def pose_values(rig, aus):
    """Joint values for an AU mix, clamped to the limits; mimic joints follow their leaders."""
    table = {au: drives for au, _, drives in ACTION_UNITS}
    v = {}
    for k, w in aus.items():
        for j, full in table[int(k)]:
            v[j] = v.get(j, 0.0) + w * full
    return complete(rig, v)


def complete(rig, v):
    lim = {j["name"]: j.get("limits_deg") or j.get("limits_mm") for j in rig.joints if j["type"] != "fixed"}
    out = {j: max(lim[j][0], min(lim[j][1], x)) for j, x in v.items()}
    for j in rig.joints:
        if "mimic" in j:
            out[j["name"]] = j["mimic"]["ratio"] * out.get(j["mimic"]["joint"], 0.0)
    return out


def limit_poses(rig):
    muscles_max = {j["name"]: j["limits_mm"][1] for j in rig.joints if j["type"] == "prismatic"}
    muscles_min = {j["name"]: j["limits_mm"][0] for j in rig.joints if j["type"] == "prismatic"}
    return {
        "jaw_open": complete(rig, {"jaw": JAW_LIMITS[1]}),
        "eyes_up_left": complete(rig, {"eye_pitch": EYE_PITCH_LIMITS[0], "eye_yaw_left": 30, "eye_yaw_right": 30}),
        "eyes_down_right": complete(rig, {"eye_pitch": EYE_PITCH_LIMITS[1], "eye_yaw_left": -30,
                                          "eye_yaw_right": -30}),
        "blink": complete(rig, {"eyelid_upper_left": LID_LIMITS[1], "eyelid_upper_right": LID_LIMITS[1]}),
        "lids_wide": complete(rig, {"eyelid_upper_left": LID_LIMITS[0], "eyelid_upper_right": LID_LIMITS[0]}),
        "all_max": complete(rig, {"jaw": JAW_LIMITS[1], "eye_pitch": 20, "eye_yaw_left": 30, "eye_yaw_right": -30,
                                  "eyelid_upper_left": LID_LIMITS[1], "eyelid_upper_right": LID_LIMITS[0],
                                  **muscles_max}),
        "all_min": complete(rig, {"eye_pitch": -20, "eye_yaw_left": -30, "eye_yaw_right": 30,
                                  "eyelid_upper_left": LID_LIMITS[0], "eyelid_upper_right": LID_LIMITS[1],
                                  **muscles_min}),
    }


@model
def expressive_head():
    rig = build()
    labels = list(rig.parts)
    assembly = bd.Compound(children=list(rig.parts.values()), label="daedalus_expressive_head")
    free(assembly)
    mechanism_state(assembly, "neutral")
    for emo, aus in EMOTIONS.items():
        if aus:
            mechanism_state(assembly, emo, **pose_values(rig, aus))
    for name, vals in limit_poses(rig).items():
        mechanism_state(assembly, name, **vals)
    seq = [(0, "neutral")]
    for i, emo in enumerate(["joy", "surprise", "fear", "sadness", "disgust", "anger"]):
        seq += [(1.5 + 2.5 * i, emo), (2.5 + 2.5 * i, emo)]
    seq.append((seq[-1][0] + 1.5, "neutral"))
    configuration_sequence(assembly, "emotion_cycle", seq)
    assert len(labels) == len(set(labels))
    return assembly


# ---- Mass, checks, spec ---------------------------------------------------------------------------------------------
def mass_rows(rig):
    cat = {a["id"]: a for a in json.loads((REPO / "actuators" / "catalog.json").read_text())["actuators"]}
    rows = []
    for lab, p in rig.parts.items():
        m = rig.meta[lab]
        if "actuator" in m:
            kg = cat[m["actuator"]]["mass_kg"]
        elif "kg" in m:
            kg = m["kg"]
        else:
            kg = p.volume / 1000.0 * m["density"] / 1000.0
        c = p.center(bd.CenterOf.MASS) if p.volume > 0 else p.center()
        rows.append(dict(label=lab, kg=kg, layer=m["layer"], c=(c.X, c.Y, c.Z)))
    return rows


MISC_FRACTION = 0.10   # fasteners, wiring, steel wires, bearings
PEAK_A = dict(micro=0.45, jaw=1.0, pi=3.0, fan=0.1, audio=0.6)   # 5 V peak currents (assumed)


def summary(rig):
    rows = mass_rows(rig)
    m = sum(r["kg"] for r in rows)
    com = tuple(sum(r["kg"] * r["c"][i] for r in rows) / m for i in range(3))
    by = {}
    for r in rows:
        by[r["layer"]] = by.get(r["layer"], 0) + r["kg"]
    n_micro = sum(1 for l in rig.meta if l.startswith("actuator_") and "actuator" not in rig.meta[l])
    n_jaw = sum(1 for l in rig.meta if "actuator" in rig.meta[l])
    peak = n_micro * PEAK_A["micro"] + n_jaw * PEAK_A["jaw"] + PEAK_A["pi"] + PEAK_A["fan"] + PEAK_A["audio"]
    total = m * (1 + MISC_FRACTION)
    # Static neck-pitch torque: head CoM about the pitch axis, worst case over the humanoid's +-30 deg.
    worst = max(abs(com[0] * math.cos(math.radians(a)) + com[2] * math.sin(math.radians(a)))
                for a in range(-30, 31))
    torque = total * 9.81 * worst / 1000.0
    return dict(total_kg=total, parts_kg=m, by_layer=by, com=com, n_micro=n_micro, n_jaw=n_jaw, peak_a=peak,
                neck_pitch_torque_nm=torque, rows=rows)


def humanoid_clearance(rig):
    """Head parts vs the humanoid's neck servo, neck bracket and torso top, at neck pitch -30..30 with jaw 0 / 25."""
    servo = _cyl(NECK_SERVO["r"], NECK_SERVO["length"], (0, 0, 0), "y")
    bracket = _box(-20.5, 20.5, -21.6, 21.6, TORSO_TOP_Z + 1, 0) - servo
    torso = _box(-TORSO_HALF_X, TORSO_HALF_X, -120, 120, TORSO_TOP_Z - 300, TORSO_TOP_Z)
    hx, hz = JAW_HINGE
    out = []
    for pitch in (-30, 0, 30):
        for jaw in (0, JAW_LIMITS[1]):
            worst = None
            for lab, p in rig.parts.items():
                if lab == "neck_adapter":
                    continue
                q = p
                if lab in ("jaw", "mask_chin") or lab.endswith("_jaw") or rig_parent_is_jaw(rig, lab):
                    q = _about(q, (hx, 0, hz), "y", jaw)
                q = _about(q, (0, 0, 0), "y", pitch)
                for other, oname in ((servo, "neck servo"), (bracket, "neck bracket"), (torso, "torso")):
                    d = q.distance_to(other)
                    if worst is None or d < worst[0]:
                        worst = (d, lab, oname)
            out.append(dict(pitch=pitch, jaw=jaw, min_mm=round(worst[0], 1), part=worst[1], against=worst[2]))
    return out


def rig_parent_is_jaw(rig, lab):
    return any(j["child"] == lab and j["parent"] == "jaw" for j in rig.joints)


def explode(lab, c):
    if lab == "neck_adapter":
        return [0.0, 0.0, -1.0], 120
    if lab == "skull_base":
        return [0.0, 0.0, -1.0], 60
    if lab in ("skull_crown", "fan"):
        return [0.0, 0.0, 1.0], 160 if lab == "skull_crown" else 110
    if lab == "skull_back":
        return [-1.0, 0.0, 0.0], 160
    if lab in ("mask", "mask_chin"):
        return [1.0, 0.0, 0.0], 200
    if lab == "skull_face":
        return [1.0, 0.0, 0.0], 120
    if lab == "jaw" or lab.endswith("_jaw"):
        return list(_unit((1, 0, -1))), 120
    if lab.startswith(("eyeball", "camera_eye", "eyelid", "eye_gimbal")):
        return [1.0, 0.0, 0.0], 60 if not lab.startswith("eyelid") else 90
    if lab.startswith("anchor_"):
        return [1.0, 0.0, 0.0], 150
    cx, cy, cz = c
    d = _unit((cx - 15, cy, cz - 140))
    return list(d), 70


def spec(rig):
    summ = summary(rig)
    rows = {r["label"]: r for r in summ["rows"]}
    parts = []
    for lab, p in rig.parts.items():
        m = rig.meta[lab]
        side = "left" if lab.endswith("_left") else "right" if lab.endswith("_right") else "center"
        e = {"label": lab, "name": m["name"], "layer": m["layer"], "side": side}
        if m["layer"] == "actuators":
            e["drives"] = m["drives"]
            if "actuator" in m:
                e["actuator"] = m["actuator"]
            e["mass_kg"] = round(rows[lab]["kg"], 4)
            e["cad_fidelity"] = "proxy"
        elif m.get("proxy"):
            e["cad_fidelity"] = "proxy"
            e["mass_kg"] = round(rows[lab]["kg"], 4)
        elif m["layer"] == "skin" and lab.startswith("mask"):
            e["mass_kg"] = round(rows[lab]["kg"], 4)
        else:
            g = round(rows[lab]["kg"] * 1000, 1)
            mat = "PTFE tube + 0.5 mm steel wire" if lab.startswith("bowden") else "PETG"
            e["printed" if not lab.startswith("bowden") else "printed"] = {"material": mat, "grams": g}
            if not lab.startswith("bowden"):
                e["printed"]["hours"] = round(g / 12.0, 1)
        d, mm = explode(lab, rows[lab]["c"])
        e["explode_dir"] = d
        e["explode_mm"] = mm
        parts.append(e)
    joints = []
    for j in rig.joints:
        j = dict(j)
        j["origin_mm"] = [round(x, 1) + 0.0 for x in j["origin_mm"]]
        for k in ("limits_deg", "limits_mm"):
            if k in j:
                j[k] = [round(x, 1) + 0.0 for x in j[k]]
        joints.append(j)
    dof = sum(1 for j in joints if j["type"] != "fixed" and "mimic" not in j)
    bb = bd.Compound(children=list(rig.parts.values())).bounding_box()
    com = summ["com"]
    act_kg = summ["by_layer"].get("actuators", 0)
    aus = [{"au": au, "name": nm, "drives": [{"joint": j, "at_full": v} for j, v in drv]} for au, nm, drv in ACTION_UNITS]
    n_act = summ["n_micro"] + summ["n_jaw"]
    out = {
        "spec_version": "0.2",
        "id": "expressive_head",
        "name": "Daedalus expressive head (Eva-inspired)",
        "summary": f"A silicone-skinned robot face with {n_act} small motors that pulls its skin into six emotions, "
                   f"with cameras in its eyes; it fits the humanoid's neck.",
        "morphology": "head",
        "description": (
            "Inspired by Eva (Faraj, Selamet, Morales, Torres, Hossain, Chen, Lipson, 'Facially expressive humanoid "
            "robotic face', HardwareX 8 (2020) e00117, Columbia University; design files doi:10.5281/zenodo.3539723, "
            "BSD-3-Clause). Drawn from the paper's description only; no Eva files are used. "
            f"Child-proportioned head ({bb.size.X:.0f} x {bb.size.Y:.0f} x {bb.size.Z:.0f} mm) for the 1.28 m humanoid. "
            "Printed PETG skull in five sections (base, back, crown, face, jaw) whose outer surface is the mask's "
            "inner surface; a 2 mm Ecoflex 00-30 mask (mask, mask_chin). Twelve face muscles: micro servos (MG90S "
            "class) in an upper bank (brow inner, brow outer, cheek, per side) and a lower bank (lip corner up, lip "
            "corner down per side, upper lip, lower lip), each pulling a steel wire in a PTFE Bowden tube to an "
            "anchor bonded into the mask; anchors are prismatic joints (+ = the skin moves along the axis; brow inner "
            "is push-pull, - lowers it for AU4). Two wires per mouth corner (up-back and down-back) give AU12, AU15 "
            "and their sum AU20. Jaw: two XL330 servos on the hinge axis (jaw + opens). Eyes: shared pitch servo "
            "(eye_pitch_right mimics eye_pitch through a link), a yaw servo per eye, an upper-lid servo per eye with "
            "the lower lid coupled (mimic -0.4); an 8.5 mm camera module in each eyeball (lens = pupil). Two I2S MEMS "
            "microphones at the ears, a 28 mm speaker behind a grille in the back. Raspberry Pi 5 + two 16-ch "
            "PCA9685 servo HATs, fan through the crown, 48 V -> 5 V buck from the humanoid bus. "
            "Module frame: origin on the humanoid's neck-pitch axis, +X forward, +Y left, +Z up; to mount, translate "
            f"by the humanoid neck_pitch origin {list(HUMANOID_NECK_PITCH)} and make neck_adapter the child of "
            "neck_pitch in place of head. Signs: revolute + by the right-hand rule (jaw + opens, eyelid_upper + "
            "closes, eye_pitch + looks down, eye_yaw + looks left). Actuators and electronics are proxies. "
            f"Centre of mass ({com[0]:.0f}, {com[1]:.0f}, {com[2]:.0f}) mm from the neck-pitch axis."),
        "requirements": {
            "task": "Show the six basic emotions (FACS) and neutral on a silicone face, see through eye cameras, hear "
                    "through two microphones and speak; replaces the humanoid's head",
            "height_mm": round(bb.max.Z),
            "mass_budget_kg": 2.0,
            "budget_usd": 450,
        },
        "parts": parts,
        "joints": joints,
        "assets": {"cad_module": "cad/modules/expressive_head.py", "glb": "portal/public/models/expressive_head.glb"},
        "estimates": {
            "total_mass_kg": round(summ["total_kg"], 2),
            "actuator_mass_kg": round(act_kg, 3),
            "notes": (f"{dof} actuated DoF ({summ['n_micro']} micro servos + {summ['n_jaw']} jaw servos). Masses: "
                      f"actuators {act_kg:.3f} kg (MG90S 13.4 g each, catalog XL330 18 g), printed PETG and PTFE from "
                      f"modelled volume, mask Ecoflex 1.07 g/cm3, electronics assumed, +{MISC_FRACTION:.0%} "
                      f"fasteners and wiring. Peak 5 V current ~{summ['peak_a']:.0f} A (micro servos "
                      f"{PEAK_A['micro']} A each moving together, jaw {PEAK_A['jaw']} A each, Pi 5 with cameras "
                      f"{PEAK_A['pi']} A, fan and audio), typical ~3 A. Static neck-pitch load "
                      f"{summ['neck_pitch_torque_nm']:.2f} N.m worst case over +-30 deg (STS3250 rated 1.57, stall "
                      f"4.9). Computed by `cad run cad/modules/expressive_head.py --check`."),
        },
        "expressions": {
            "action_units": aus,
            "emotions": {k: {a: float(w) for a, w in v.items()} for k, v in EMOTIONS.items()},
        },
    }
    return out, summ, dof


if __name__ == "__main__":
    if "--spec" in sys.argv or "--check" in sys.argv:
        rig = build()
        data, summ, dof = spec(rig)
        if "--spec" in sys.argv:
            path = REPO / "spec" / "examples" / "expressive_head.robot.json"
            path.write_text(json.dumps(data, indent=2) + "\n")
            print(f"wrote {path.relative_to(REPO)}: {len(data['parts'])} parts, {len(data['joints'])} joints, "
                  f"{dof} DoF")
        print(json.dumps({k: v for k, v in summ.items() if k != "rows"}, indent=1, default=float))
        for r in sorted(summ["rows"], key=lambda r: -r["kg"])[:12]:
            print(f"  {r['label']:28s} {r['kg'] * 1000:7.1f} g  {r['layer']}")
        if "--check" in sys.argv:
            for row in humanoid_clearance(rig):
                print("humanoid clearance", row)
    else:
        expressive_head()
