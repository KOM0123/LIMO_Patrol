"""Exercise the file-system startup checks with temporary files."""

from unity_utils.startup_monitor import check_assets, check_storage


def test_assets_require_nonempty_readable_regular_files(tmp_path):
    """Configured assets cannot be absent, empty or symbolic links."""
    good = tmp_path / 'map.yaml'
    good.write_text('image: map.pgm\n')
    assert check_assets([str(good)])[0]
    assert not check_assets([])[0]
    assert not check_assets([str(tmp_path / 'missing')])[0]
    empty = tmp_path / 'empty'
    empty.touch()
    assert not check_assets([str(empty)])[0]
    link = tmp_path / 'link'
    link.symlink_to(good)
    assert not check_assets([str(link)])[0]


def test_storage_probe_is_removed_after_durable_check(tmp_path):
    """The durable probe leaves the configured directory unchanged."""
    before = tuple(tmp_path.iterdir())
    ready, reason, _ = check_storage(tmp_path)
    assert ready and reason == 'OK'
    assert tuple(tmp_path.iterdir()) == before


def test_storage_rejects_missing_path_and_regular_file(tmp_path):
    """Storage must already be an explicit directory."""
    assert not check_storage(tmp_path / 'missing')[0]
    file_path = tmp_path / 'file'
    file_path.write_text('not a directory')
    assert not check_storage(file_path)[0]
