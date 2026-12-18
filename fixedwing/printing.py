"""Parametric desktop prototypes. Model and STL coordinates are in millimetres."""

import struct
from dataclasses import dataclass
from math import isfinite

import numpy as np
from manifold3d import CrossSection as Section
from manifold3d import Error

BUILD = 256.0
WEB = 1.2  # Design guard for the included 0.4 mm nozzle, not a strength rating.


def field(label, default, lo, hi, unit="mm"):
    return {"label": label, "default": default, "min": lo, "max": hi, "unit": unit}


BASE = field("Base thickness", 3, 1.2, 20)
LENGTH = field("Length · X", 90, 20, 400)
WIDTH = field("Width · Y", 55, 20, 400)
BORE = field("Through-hole diameter", 3.4, 1.5, 15)
CATALOG = {
    "mount": {
        "name": "Sensor mount",
        "note": "Four raised posts and two base fixing holes. Measure the board hole centres before printing.",
        "fields": {
            "pitch_x": field("Board hole spacing · X", 30.5, 5, 350),
            "pitch_y": field("Board hole spacing · Y", 30.5, 5, 350),
            "bore": BORE,
            "post": field("Post diameter", 7, 4, 30),
            "rise": field("Post height above base", 6, 1.2, 80),
            "fix_pitch": field("Base hole spacing · X", 54, 15, 390),
            "fix_bore": field("Base hole diameter", 3.4, 1.5, 15),
            "base": BASE,
        },
    },
    "tray": {
        "name": "Avionics tray",
        "note": "Rounded plate with four corner holes and optional ventilation or tie slots. Set slots to zero for a solid plate.",
        "fields": {
            "length": LENGTH,
            "width": WIDTH,
            "base": BASE,
            "inset": field("Hole centre from edge", 6, 2, 50),
            "bore": BORE,
            "slots": field("Slot count", 6, 0, 20, "count"),
            "slot_width": field("Slot width", 5, 1.5, 30),
            "slot_length": field("Slot length · Y", 30, 4, 300),
        },
    },
    "spacer": {
        "name": "Tubular spacer",
        "note": "Straight cylindrical standoff with a through-hole. Enter the finished bore including any desired clearance.",
        "fields": {
            "outer": field("Outer diameter", 9, 4, 350),
            "bore": field("Bore diameter", 3.4, 1.5, 300),
            "height": field("Height", 12, 1.2, 350),
        },
    },
    "rib": {
        "name": "Wing rib",
        "note": "Symmetric four-digit NACA thickness profile with a printable blunt trailing edge and circular spar opening. Example chord is 190 mm.",
        "fields": {
            "chord": field("Chord", 190, 45, 400),
            "ratio": field("Thickness / chord", 12, 6, 24, "%"),
            "depth": field("Extrusion along span", 3, 1.2, 350),
            "spar": field("Spar hole diameter", 10, 1.5, 80),
            "station": field("Spar location from nose", 30, 10, 75, "%"),
            "edge": field("Trailing edge thickness", 1.2, 1.2, 6),
        },
    },
    "frame": {
        "name": "Fuselage frame",
        "note": "Elliptical former with an open centre and a constant-width rim. The outer dimensions set the fuselage cross-section.",
        "fields": {
            "width": field("Outer width · X", 95, 15, 400),
            "height": field("Outer height · Y", 125, 15, 400),
            "rim": field("Rim width", 6, 1.2, 100),
            "depth": field("Frame depth", 4, 1.2, 100),
        },
    },
}


def parameters(part, values):
    if not isinstance(part, str) or part not in CATALOG or not isinstance(values, dict):
        raise ValueError("Choose a part and provide a dimensions object")
    fields = CATALOG[part]["fields"]
    if values.keys() - fields.keys():
        raise ValueError("Unexpected dimension for this part")
    result = {}
    for key, f in fields.items():
        v = values.get(key, f["default"])
        if (
            type(v) not in (int, float)
            or not f["min"] <= v <= f["max"]
            or not isfinite(v)
        ):
            raise ValueError(f"{f['label']} must be {f['min']}–{f['max']} {f['unit']}")
        if f["unit"] == "count":
            if int(v) != v:
                raise ValueError("Use a whole number of slots")
            v = int(v)
        result[key] = v
    return result


def disk(diameter):
    return Section.circle(diameter / 2, 96)


def rounded(x, y, radius=3):
    return Section.square((x - 2 * radius, y - 2 * radius), center=True).offset(
        radius, circular_segments=48
    )


def four(dx, dy):
    for x in (-dx / 2, dx / 2):
        for y in (-dy / 2, dy / 2):
            yield x, y


def mount(pitch_x, pitch_y, bore, post, rise, fix_pitch, fix_bore, base):
    if post - bore < 2 * WEB - 1e-8:
        raise ValueError("Increase post diameter for at least 1.2 mm around the bore")
    if min(pitch_x, pitch_y) < post + WEB:
        raise ValueError("Increase board spacing to separate the posts")
    if fix_pitch < pitch_x + post + fix_bore + 2 * WEB:
        raise ValueError(
            "Move the two base fixing holes farther outside the post pattern"
        )
    footprint = rounded(fix_pitch + fix_bore + 6, pitch_y + post + 6)
    for x in (-fix_pitch / 2, fix_pitch / 2):
        footprint -= disk(fix_bore).translate((x, 0))
    solid = footprint.extrude(base)
    for x, y in four(pitch_x, pitch_y):
        solid += disk(post).extrude(base + rise).translate((x, y, 0))
        solid -= disk(bore).extrude(base + rise + 2).translate((x, y, -1))
    return solid


def tray(length, width, base, inset, bore, slots, slot_width, slot_length):
    if inset < bore / 2 + WEB or min(length, width) - 2 * inset < bore + WEB:
        raise ValueError(
            "Adjust the hole inset to leave material around each corner hole"
        )
    outline = rounded(length, width)
    for xy in four(length - 2 * inset, width - 2 * inset):
        outline -= disk(bore).translate(xy)
    if slots:
        available = length - 2 * inset - bore
        gap = (available - slots * slot_width) / (slots + 1)
        if gap < WEB or slot_length > width - 2 * WEB or slot_length < slot_width:
            raise ValueError(
                "Reduce slots or change dimensions to fit with 1.2 mm webs and length ≥ width"
            )
        slot = disk(slot_width)
        dy = (slot_length - slot_width) / 2
        if dy:
            slot = (slot.translate((0, dy)) + slot.translate((0, -dy))).hull()
        for i in range(slots):
            outline -= slot.translate(((i - (slots - 1) / 2) * (gap + slot_width), 0))
    return outline.extrude(base)


def spacer(outer, bore, height):
    if outer - bore < 2 * WEB - 1e-8:
        raise ValueError("Leave a spacer wall of at least 1.2 mm")
    return (disk(outer) - disk(bore)).extrude(height)


def frame(width, height, rim, depth):
    if min(width, height) - 2 * rim < 4:
        raise ValueError("Reduce the rim to leave an opening of at least 4 mm")
    outline = Section.circle(1, 192).scale((width / 2, height / 2))
    return (outline - outline.offset(-rim)).extrude(depth)


def rib(chord, ratio, depth, spar, station, edge):
    # Symmetric NACA four-digit distribution with a floor on the aft thickness.
    x = 0.5 * (1 - np.cos(np.linspace(0, np.pi, 161)))
    thickness = chord * ratio / 100
    if edge > thickness * 0.5:
        raise ValueError(
            "Reduce trailing edge thickness below half the profile thickness"
        )
    y = thickness * (
        1.4845 * np.sqrt(x) - 0.630 * x - 1.758 * x**2 + 1.4215 * x**3 - 0.5075 * x**4
    )
    y[x > 0.5] = np.maximum(y[x > 0.5], edge / 2)
    xx = chord * x
    contour = np.column_stack((np.r_[xx, xx[:0:-1]], np.r_[-y, y[:0:-1]]))
    outline = Section([contour])
    centre = (chord * station / 100, 0)
    if (disk(spar + 2 * WEB).translate(centre) - outline).area() > 1e-7:
        raise ValueError("Reduce or move the spar opening to retain a 1.2 mm wall")
    return (outline - disk(spar).translate(centre)).extrude(depth)


BUILDERS = {"mount": mount, "tray": tray, "spacer": spacer, "rib": rib, "frame": frame}


@dataclass
class PrintModel:
    part: str
    dimensions: dict
    stl: bytes
    info: dict


def encode_stl(solid, part):
    if (
        solid.status() != Error.NoError
        or solid.is_empty()
        or len(solid.decompose()) != 1
    ):
        raise ValueError("Geometry must form one connected solid")
    mesh = solid.to_mesh()
    # Check the final single-precision coordinates actually written to binary STL.
    points, index = np.unique(mesh.vert_properties[:, :3], axis=0, return_inverse=True)
    faces = index.reshape(-1)[mesh.tri_verts]
    xyz = points[faces].astype(float)
    edges = np.vstack((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]))
    directed, counts = np.unique(edges, axis=0, return_counts=True)
    if np.any(counts != 1) or not np.array_equal(
        directed, np.unique(edges[:, ::-1], axis=0)
    ):
        raise ValueError("STL edge closure failed. Adjust the dimensions")
    a, b, c = xyz.transpose(1, 0, 2)
    cross = np.cross(b - a, c - a)
    lengths = np.linalg.norm(cross, axis=1)
    volume = np.einsum("ij,ij->", a, cross) / 6
    if not np.all(np.isfinite(xyz)) or np.any(lengths <= 1e-10) or not volume > 0:
        raise ValueError("STL contains a degenerate face or invalid volume")
    records = np.zeros(
        len(faces),
        dtype=[("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")],
    )
    records["normal"] = cross / lengths[:, None]
    records["vertices"] = xyz
    header = f"pyUAV {part} | units mm".encode("ascii")
    body = struct.pack("<80sI", header, len(records)) + records.tobytes()
    size = np.ptp(points, axis=0)
    if np.any(size > BUILD + 1e-5):
        raise ValueError(
            "Part exceeds the 256 × 256 × 256 mm A1 volume in this orientation"
        )
    return body, {
        "size_mm": size.tolist(),
        "volume_cm3": volume / 1000,
        "triangles": len(faces),
        "near_edge": bool(max(size[:2]) > BUILD - 10),
        "bed_mm": BUILD,
    }


def design_part(part, dimensions=None):
    values = parameters(part, {} if dimensions is None else dimensions)
    solid = BUILDERS[part](**values)
    x0, y0, z0, x1, y1, _ = solid.bounding_box()
    stl, info = encode_stl(solid.translate((-(x0 + x1) / 2, -(y0 + y1) / 2, -z0)), part)
    return PrintModel(part, values, stl, info)
