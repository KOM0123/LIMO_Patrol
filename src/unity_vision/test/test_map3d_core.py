import pytest

from unity_vision.map3d_core import VoxelCloud


def test_voxel_dedup_nonfinite_and_capacity():
    cloud = VoxelCloud(0.1, 2)
    assert (
        cloud.add(
            [
                (0.0, 0.0, 0.0),
                (0.01, 0.0, 0.0),
                (float("nan"), 0.0, 0.0),
                (1.0, 0.0, 0.0),
                (2.0, 0.0, 0.0),
            ]
        )
        == 2
    )
    assert cloud.full
    assert len(cloud.points) == 2


def test_save_is_versioned_and_preserves_previous(tmp_path):
    cloud = VoxelCloud(0.1, 10)
    cloud.add([(1.0, 2.0, 3.0)])
    first = cloud.save(tmp_path)
    data = first.read_bytes()
    cloud.add([(4.0, 5.0, 6.0)])
    second = cloud.save(tmp_path)
    assert first != second
    assert first.read_bytes() == data
    assert "element vertex 2" in second.read_text()
    assert not list(tmp_path.glob(".cloud-*"))


def test_reject_symlink_directory(tmp_path):
    link = tmp_path / "link"
    link.symlink_to(tmp_path, target_is_directory=True)
    with pytest.raises(ValueError):
        VoxelCloud(0.1, 1).save(link)
