from unity_audio.audio_notifier import AudioQueue


def test_priority_and_dedup():
    queue = AudioQueue(2, 5.0, 10.0)
    assert queue.add(4, "info", "i", 0.0)
    assert queue.add(3, "mission", "m", 0.0)
    assert queue.add(1, "danger", "d", 0.1)
    assert not queue.add(1, "danger", "d", 0.2)
    assert queue.pop(0.2)[3] == "d"
    assert queue.pop(0.2)[3] == "m"
    assert queue.pop(0.2) is None


def test_expiration_and_clock_reset():
    queue = AudioQueue(2, 5.0, 1.0)
    queue.add(1, "a", "a", 0.0)
    assert queue.pop(1.0) is None
    queue.add(1, "b", "b", 2.0)
    assert queue.pop(1.0) is None


def test_history_is_bounded():
    queue = AudioQueue(2, 100.0, 100.0)
    for i in range(100):
        queue.add(1, str(i), "a", float(i))
        queue.pop(float(i))
    assert len(queue.seen) <= 8
