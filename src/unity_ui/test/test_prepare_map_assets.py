import importlib.util
from pathlib import Path
import struct

import numpy as np
from PIL import Image
import pytest


SCRIPT = Path(__file__).parents[1] / "tools" / "prepare_map_assets.py"
SPEC = importlib.util.spec_from_file_location("prepare_map_assets", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def write_pcd(path):
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
        "FIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F F\n"
        "COUNT 1 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA binary\n"
    ).encode()
    rgb_red = struct.unpack("<f", struct.pack("<I", 0x00FF0000))[0]
    rgb_green = struct.unpack("<f", struct.pack("<I", 0x0000FF00))[0]
    records = b"".join(
        struct.pack("<ffff", *row)
        for row in (
            (0.01, 0.01, 0.01, rgb_red),
            (0.02, 0.02, 0.02, rgb_green),
            (0.11, 0.01, 0.01, rgb_green),
        )
    )
    path.write_bytes(header + records)


def test_convert_pcd_downsamples_and_writes_rgba(tmp_path):
    source, output = tmp_path / "map.pcd", tmp_path / "map.bin"
    write_pcd(source)
    assert MODULE.convert_pcd(source, output, voxel_size=0.05) == 2
    data = output.read_bytes()
    assert len(data) == 32
    assert struct.unpack_from("<fff", data, 0) == pytest.approx((0.01, 0.01, 0.01))
    assert list(data[12:16]) == [255, 0, 0, 255]
    assert list(data[28:32]) == [0, 255, 0, 255]


def test_convert_pgm_preserves_dimensions(tmp_path):
    source, output = tmp_path / "map.pgm", tmp_path / "map.png"
    Image.fromarray(np.array([[0, 255], [205, 254]], dtype=np.uint8)).save(source)
    assert MODULE.convert_pgm(source, output) == (2, 2)
    with Image.open(output) as image:
        assert image.size == (2, 2)
