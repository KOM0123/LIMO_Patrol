"""Unit tests for server.py's Drive.set_manual_enabled()/tick() gating -
the server-enforced manual-drive ON/OFF switch (2026-09-16) and the
0.4s deadman timeout. Fake self, no real rclpy Node/executor."""

import threading
from types import SimpleNamespace

from builtin_interfaces.msg import Time

import server


def make_drive():
    published = []
    return SimpleNamespace(
        lock=threading.Lock(), command=(0.0, 0.0), manual_enabled=False,
        deadline=0.0, active=False,
        publisher=SimpleNamespace(publish=published.append),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            to_msg=lambda: Time())),
    ), published


def test_manual_enabled_defaults_to_disabled_fail_closed():
    drive, _ = make_drive()
    assert server.Drive.is_manual_enabled(drive) is False


def test_set_manual_enabled_true_just_flips_the_flag():
    drive, published = make_drive()
    server.Drive.set_command(drive, 0.3, 0.1)
    server.Drive.set_manual_enabled(drive, True)
    assert server.Drive.is_manual_enabled(drive) is True
    # enabling must not touch an in-flight command by itself
    assert drive.command == (0.3, 0.1)


def test_set_manual_enabled_false_immediately_zeroes_the_command():
    drive, _ = make_drive()
    server.Drive.set_command(drive, 0.3, 0.1)
    server.Drive.set_manual_enabled(drive, False)
    assert drive.command == (0.0, 0.0)
    assert drive.active is True  # tick() must still fire once to publish the zero


def test_tick_publishes_the_active_command_before_the_deadline():
    drive, published = make_drive()
    server.Drive.set_command(drive, 0.2, 0.1)
    server.Drive.tick(drive)
    assert len(published) == 1
    assert published[0].twist.linear.x == 0.2
    assert published[0].twist.angular.z == 0.1
    assert drive.active is True


def test_tick_zeroes_and_deactivates_after_the_deadman_timeout():
    drive, published = make_drive()
    server.Drive.set_command(drive, 0.2, 0.1)
    drive.deadline = 0.0  # already expired
    server.Drive.tick(drive)
    assert len(published) == 1
    assert published[0].twist.linear.x == 0.0
    assert published[0].twist.angular.z == 0.0
    assert drive.active is False


def test_tick_does_nothing_while_inactive():
    drive, published = make_drive()
    drive.active = False
    server.Drive.tick(drive)
    assert published == []
