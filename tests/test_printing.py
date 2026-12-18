"""Independently load the binary STL files like a slicer would."""

import struct
from io import BytesIO
from math import pi

import numpy as np
import pytest
import trimesh

from app import app
from fixedwing.printing import CATALOG, design_part


@pytest.mark.parametrize(
    "part,holes", [("mount", 6), ("tray", 10), ("spacer", 1), ("rib", 1), ("frame", 1)]
)
def test_binary_stl(part, holes):
    part_model = design_part(part)
    stl = part_model.stl
    triangles = struct.unpack_from("<I", stl, 80)[0]
    assert len(stl) == 84 + 50 * triangles
    mesh = trimesh.load_mesh(BytesIO(stl), file_type="stl")
    assert mesh.is_volume and mesh.is_watertight and mesh.is_winding_consistent
    assert mesh.body_count == 1 and mesh.euler_number == 2 - 2 * holes
    assert mesh.extents.max() <= 256
    assert mesh.bounds[0, 2] == 0
    np.testing.assert_allclose(mesh.extents, part_model.info["size_mm"], atol=1e-4)
    assert mesh.volume / 1000 == pytest.approx(part_model.info["volume_cm3"], rel=1e-6)


def test_dimensions():
    p = design_part("spacer", {"outer": 15, "bore": 8, "height": 25})
    assert p.info["size_mm"] == [15, 15, 25]
    assert p.info["volume_cm3"] == pytest.approx(
        pi * (15**2 - 8**2) / 4 * 25 / 1000, rel=0.001
    )
    tray = design_part("tray", {"slots": 0, "length": 256})
    assert tray.info["near_edge"]
    assert design_part("mount", {"rise": 12}).info["size_mm"][2] == 15
    assert design_part("rib", {"depth": 45}).info["size_mm"][2] == 45


@pytest.mark.parametrize(
    "part,params",
    [
        ("spacer", {"outer": 4, "bore": 3}),
        ("spacer", {"height": 257}),
        ("tray", {"length": 257}),
        ("tray", {"slots": 0.5}),
        ("tray", {"inset": 2}),
        ("tray", {"slot_length": 97}),
        ("tray", {"slots": 20}),
        ("frame", {"rim": 51}),
        ("rib", {"spar": 27}),
        ("mount", {"fix_pitch": 25}),
        ("mount", {"post": 4}),
        ("mount", {"pitch_x": False}),
        ("mount", {"pitch_y": float("inf")}),
        ("spacer", {"bogus": 15}),
        ("unknown", {}),
    ],
)
def test_bad_input(part, params):
    with pytest.raises(ValueError):
        design_part(part, params)


def test_part_api():
    with app.test_client() as client:
        assert client.get("/designer").status_code == 200
        assert set(client.get("/api/parts").get_json()["catalog"]) == set(CATALOG)
        url = "/api/parts/stl"
        resp = client.post(url, json={"part": "tray", "dimensions": {"slots": 3}})
        assert resp.mimetype == "model/stl"
        assert resp.data == design_part("tray", {"slots": 3}).stl
        assert "pyuav-tray.stl" in resp.headers["Content-Disposition"]
        for invalid in [
            [],
            {},
            {"part": "unknown"},
            {"part": "tray", "dimensions": None},
            {"part": "spacer", "dimensions": {"outer": 300}},
        ]:
            assert client.post(url, json=invalid).status_code == 422
