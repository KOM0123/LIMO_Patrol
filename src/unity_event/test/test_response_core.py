from dataclasses import asdict

import pytest

from unity_event.response_core import ResponseSequence


def result(request, **extra):
    fields = asdict(request)
    fields["component"] = fields.pop("owner")
    fields.update(state="SUCCEEDED")
    fields["result_code"] = {
        "STOP": "ODOMETRY_STOP_CONFIRMED",
        "DETOUR": "NAV2_DETOUR_CONFIRMED",
    }.get(request.step, "OK")
    fields.update(extra)
    return fields


@pytest.mark.parametrize("scenario", range(1, 7))
def test_all_scenario_orders(scenario):
    sequence = ResponseSequence("event", scenario, 2.0)
    seen = []
    now = 0.0
    while sequence.state != "SUCCEEDED":
        request = sequence.next_request(now)
        seen.append(request.step)
        assert sequence.complete(
            result(
                request,
                evidence_committed=True,
                original_image_path="a.jpg",
                annotated_image_path="b.jpg",
                keepout_zone_id="applied",
            ),
            now + 0.1,
        )
        now += 0.2
    assert tuple(seen) == sequence.steps
    assert ("STOP" in seen) is (scenario != 6)


def test_wrong_identity_and_acceptance_cannot_advance():
    sequence = ResponseSequence("event", 1, 2.0)
    request = sequence.next_request(0.0)
    for field in ("event_id", "response_id", "command_id", "component", "step"):
        assert not sequence.complete(result(request, **{field: "other"}), 0.1)
    assert not sequence.complete(result(request, state="RUNNING"), 0.1)
    assert sequence.index == 0
    assert sequence.complete(result(request), 0.2)
    assert not sequence.complete(result(request), 0.3)


def test_timeout_and_late_completion_remain_blocked():
    sequence = ResponseSequence("event", 1, 2.0)
    request = sequence.next_request(0.0)
    sequence.tick(2.0)
    assert not sequence.complete(result(request), 3.0)
    assert sequence.next_request(3.0) is None
    assert sequence.reason == "RESPONSE_TIMEOUT"


def test_uncommitted_photos_block_following_actions():
    sequence = ResponseSequence("event", 6, 2.0)
    assert sequence.complete(result(sequence.next_request(0.0)), 0.1)
    assert sequence.state == "BLOCKED"
    assert sequence.reason == "EVIDENCE_NOT_COMMITTED"


def test_clock_rollback_blocks():
    sequence = ResponseSequence("event", 1, 2.0)
    sequence.next_request(10.0)
    sequence.tick(9.0)
    assert sequence.reason == "CLOCK_ROLLBACK"


def test_detour_retry_rechecks_keepout_without_repeating_evidence():
    sequence = ResponseSequence("event", 1, 2.0)
    now = 0.0
    while sequence.next_request(now).step != "DETOUR":
        request = sequence.request
        assert sequence.complete(
            result(
                request,
                evidence_committed=True,
                original_image_path="a.jpg",
                annotated_image_path="b.jpg",
                keepout_zone_id="zone",
            ),
            now + 0.1,
        )
        now += 0.2
    old = sequence.request
    assert sequence.complete(result(old, state="BLOCKED", result_code="FAILED"), now)
    assert sequence.retry_detour(now + 0.1)
    retry = sequence.next_request(now + 0.2)
    assert retry.step == "REGISTER_KEEPOUT"
    assert retry.response_id == old.response_id
    assert retry.command_id != old.command_id


def test_retry_is_limited_to_failed_detour():
    sequence = ResponseSequence("event", 1, 2.0)
    sequence.next_request(0.0)
    sequence.tick(3.0)
    assert not sequence.retry_detour(3.1)


def record(request, **extra):
    return {"request": asdict(request), "state": result(request, **extra)}


@pytest.mark.parametrize("scenario", range(1, 7))
def test_reconstruct_returns_none_for_a_finished_sequence(scenario):
    sequence = ResponseSequence("event", scenario, 2.0)
    records, now = [], 0.0
    while sequence.state != "SUCCEEDED":
        request = sequence.next_request(now)
        entry = record(
            request,
            evidence_committed=True,
            original_image_path="a.jpg",
            annotated_image_path="b.jpg",
            keepout_zone_id="zone",
        )
        records.append(entry)
        assert sequence.complete(entry["state"], now + 0.1)
        now += 0.2
    assert ResponseSequence.reconstruct(2.0, records) is None


def test_reconstruct_blocks_mid_step_when_last_update_is_running():
    sequence = ResponseSequence("event", 1, 2.0)
    request = sequence.next_request(0.0)
    records = [record(request, state="RUNNING", result_code="")]
    restored = ResponseSequence.reconstruct(2.0, records)
    assert restored.state == "BLOCKED"
    assert restored.reason == "RESTART_RECOVERY_PENDING"
    assert restored.index == 0
    assert restored.steps[restored.index] == "STOP"
    assert restored.response_id == request.response_id


def test_reconstruct_blocks_when_next_step_never_dispatched():
    sequence = ResponseSequence("event", 1, 2.0)
    request = sequence.next_request(0.0)
    entry = record(request)
    records = [entry]
    assert sequence.complete(entry["state"], 0.1)
    assert sequence.state == "PENDING"
    restored = ResponseSequence.reconstruct(2.0, records)
    assert restored.state == "BLOCKED"
    assert restored.reason == "RESTART_RECOVERY_PENDING"
    assert restored.steps[restored.index] == "SAVE_EVIDENCE"


def test_reconstruct_preserves_an_existing_blocked_reason():
    sequence = ResponseSequence("event", 1, 2.0)
    request = sequence.next_request(0.0)
    stop_entry = record(request)
    records = [stop_entry]
    sequence.complete(stop_entry["state"], 0.1)
    request = sequence.next_request(0.2)
    evidence_entry = record(request, evidence_committed=False)
    records.append(evidence_entry)
    sequence.complete(evidence_entry["state"], 0.3)
    assert (sequence.state, sequence.reason) == ("BLOCKED", "EVIDENCE_NOT_COMMITTED")
    restored = ResponseSequence.reconstruct(2.0, records)
    assert (restored.state, restored.reason) == ("BLOCKED", "EVIDENCE_NOT_COMMITTED")
    assert restored.steps[restored.index] == "SAVE_EVIDENCE"


def _advance_to_detour(sequence, records, now):
    while True:
        request = sequence.next_request(now)
        if request.step == "DETOUR":
            return request, now
        entry = record(
            request,
            evidence_committed=True,
            original_image_path="a.jpg",
            annotated_image_path="b.jpg",
            keepout_zone_id="zone1",
        )
        records.append(entry)
        assert sequence.complete(entry["state"], now + 0.1)
        now += 0.2


def test_reconstruct_returns_none_after_a_completed_detour_retry():
    sequence = ResponseSequence("event", 1, 2.0)
    records = []
    request, now = _advance_to_detour(sequence, records, 0.0)
    failed = record(request, state="BLOCKED", result_code="NAV_FAILED")
    records.append(failed)
    assert sequence.complete(failed["state"], now + 0.1)
    assert sequence.retry_detour(now + 0.2)
    now += 0.3
    request = sequence.next_request(now)
    assert request.step == "REGISTER_KEEPOUT"
    retry_keepout = record(
        request,
        evidence_committed=True,
        original_image_path="a.jpg",
        annotated_image_path="b.jpg",
        keepout_zone_id="zone2",
    )
    records.append(retry_keepout)
    assert sequence.complete(retry_keepout["state"], now + 0.1)
    now += 0.2
    request = sequence.next_request(now)
    assert request.step == "DETOUR"
    succeeded = record(request)
    records.append(succeeded)
    assert sequence.complete(succeeded["state"], now + 0.1)
    assert sequence.state == "SUCCEEDED"
    assert ResponseSequence.reconstruct(2.0, records) is None


def test_reconstruct_blocks_mid_flight_retry_with_latest_keepout_zone():
    sequence = ResponseSequence("event", 1, 2.0)
    records = []
    request, now = _advance_to_detour(sequence, records, 0.0)
    failed = record(request, state="BLOCKED", result_code="NAV_FAILED")
    records.append(failed)
    assert sequence.complete(failed["state"], now + 0.1)
    assert sequence.retry_detour(now + 0.2)
    now += 0.3
    request = sequence.next_request(now)
    retry_keepout = record(
        request,
        evidence_committed=True,
        original_image_path="a.jpg",
        annotated_image_path="b.jpg",
        keepout_zone_id="zone2",
    )
    records.append(retry_keepout)
    assert sequence.complete(retry_keepout["state"], now + 0.1)
    now += 0.2
    request = sequence.next_request(now)
    records.append(record(request, state="RUNNING", result_code=""))
    restored = ResponseSequence.reconstruct(2.0, records)
    assert restored.state == "BLOCKED"
    assert restored.reason == "RESTART_RECOVERY_PENDING"
    assert restored.steps[restored.index] == "DETOUR"
    assert restored.keepout_zone_id == "zone2"


def test_reconstruct_rejects_empty_history():
    with pytest.raises(ValueError):
        ResponseSequence.reconstruct(2.0, [])


def test_reconstruct_rejects_inconsistent_identity():
    sequence = ResponseSequence("event", 1, 2.0)
    request = sequence.next_request(0.0)
    stop_entry = record(request)
    records = [stop_entry]
    sequence.complete(stop_entry["state"], 0.1)
    request = sequence.next_request(0.2)
    evidence_entry = record(request, evidence_committed=False)
    evidence_entry["request"] = dict(evidence_entry["request"], event_id="other")
    records.append(evidence_entry)
    with pytest.raises(ValueError):
        ResponseSequence.reconstruct(2.0, records)


def test_reconstruct_rejects_out_of_order_steps():
    sequence = ResponseSequence("event", 1, 2.0)
    request = sequence.next_request(0.0)
    entry = record(request)
    entry["request"] = dict(entry["request"], step="DETOUR")
    with pytest.raises(ValueError):
        ResponseSequence.reconstruct(2.0, [entry])


def test_reconstruct_rejects_continuation_past_a_terminal_step_without_retry():
    sequence = ResponseSequence("event", 1, 2.0)
    request = sequence.next_request(0.0)
    blocked = record(request, state="BLOCKED", result_code="EXECUTION_NOT_CONFIRMED")
    records = [blocked]
    assert sequence.complete(blocked["state"], 0.1)

    fake_next = record(
        type(request)(
            request.event_id,
            request.response_id,
            "other-cmd",
            request.scenario_id,
            "SAVE_EVIDENCE",
            "unity_event_manager",
        )
    )
    records.append(fake_next)
    with pytest.raises(ValueError):
        ResponseSequence.reconstruct(2.0, records)
