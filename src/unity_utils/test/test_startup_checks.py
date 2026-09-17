from unity_utils.startup_monitor import check_assets, check_storage


def test_assets_require_nonempty_readable_regular_files(tmp_path):
    good = tmp_path / "map.yaml"
    good.write_text("image: map.pgm\n")
    assert check_assets([str(good)])[0]
    assert not check_assets([])[0]
    assert not check_assets([str(tmp_path / "missing")])[0]
    empty = tmp_path / "empty"
    empty.touch()
    assert not check_assets([str(empty)])[0]
    link = tmp_path / "link"
    link.symlink_to(good)
    assert check_assets([str(link)])[0]


def test_storage_probe_is_removed_after_durable_check(tmp_path):
    before = tuple(tmp_path.iterdir())
    ready, reason, _ = check_storage(tmp_path)
    assert ready and reason == "OK"
    assert tuple(tmp_path.iterdir()) == before


def test_storage_rejects_missing_path_and_regular_file(tmp_path):
    assert not check_storage(tmp_path / "missing")[0]
    file_path = tmp_path / "file"
    file_path.write_text("not a directory")
    assert not check_storage(file_path)[0]


def test_navigation_success_expires_without_lifecycle_response(monkeypatch):
    import time
    from types import SimpleNamespace
    from unity_utils.startup_monitor import StartupMonitor

    clock = [10.0]
    observed = []
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    node = SimpleNamespace(
        _request_lifecycle=lambda: None,
        _lifecycle_state={"controller": True},
        _lifecycle_received={"controller": 10.0},
        _lifecycle_timeout=2.0,
        _navigate=SimpleNamespace(server_is_ready=lambda: True),
        _observe=lambda *args: observed.append(args),
    )
    StartupMonitor._check_navigation(node)
    assert observed[-1][1] is True
    clock[0] = 12.1
    StartupMonitor._check_navigation(node)
    assert observed[-1][1] is False


def test_perception_requires_every_stage_and_expires_stopped_stage():
    from types import SimpleNamespace
    from unity_utils.startup_monitor import StartupMonitor
    from unity_utils.startup_core import StartupReadinessModel

    clock = [1_000_000_000]
    node = SimpleNamespace(
        _perception_seen=dict.fromkeys(("liquid", "yolo", "image", "localized", "confirmed")),
        _now=lambda: clock[0],
        _model=StartupReadinessModel(("perception",), 2.0),
    )
    for stage in ("liquid", "image", "localized", "confirmed"):
        StartupMonitor._perception(node, stage)
    assert not node._model.evaluate(clock[0])[0].ready
    StartupMonitor._perception(node, "yolo")
    assert node._model.evaluate(clock[0])[0].ready
    clock[0] += 2_100_000_000
    for stage in ("liquid", "image", "localized", "confirmed"):
        StartupMonitor._perception(node, stage)
    assert not node._model.evaluate(clock[0])[0].ready


def test_tf_rejects_stale_dynamic_transform_but_accepts_static_links():
    from types import SimpleNamespace
    from unity_utils.startup_monitor import StartupMonitor

    observed = []
    clock = [10_500_000_000]
    node = SimpleNamespace(
        _tf_buffer=SimpleNamespace(
            lookup_transform=lambda target, *_: SimpleNamespace(
                header=SimpleNamespace(
                    stamp=SimpleNamespace(sec=10 if target == "map" else 0, nanosec=0)
                )
            )
        ),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=clock[0])),
        _lifecycle_timeout=2.0,
        _observe=lambda *args: observed.append(args),
    )
    StartupMonitor._check_tf(node)
    assert observed[-1][1] is True
    clock[0] = 12_100_000_000
    StartupMonitor._check_tf(node)
    assert observed[-1][1] is False
