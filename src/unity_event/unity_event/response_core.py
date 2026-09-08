"""Fail-closed response sequencing, independent of ROS and motion execution.

Acceptance is never completion. Every completion must match the full request
identity and its owner. A timeout blocks progress; it does not release a stop.
"""

from dataclasses import dataclass
import math
from uuid import uuid4


OWNERS = {
    'STOP': 'unity_safety_supervisor',
    'SAVE_EVIDENCE': 'unity_event_manager',
    'MAP_MARKER': 'unity_event_manager',
    'ALERT': 'unity_event_manager',
    'REGISTER_KEEPOUT': 'unity_navigation_adapter',
    'DETOUR': 'unity_mission_manager',
    'CONTINUE': 'unity_mission_manager',
}
HAZARD_STEPS = ('STOP', 'SAVE_EVIDENCE', 'MAP_MARKER', 'ALERT',
                'REGISTER_KEEPOUT', 'DETOUR')
CABINET_STEPS = ('SAVE_EVIDENCE', 'MAP_MARKER', 'ALERT', 'CONTINUE')


@dataclass(frozen=True)
class StepRequest:
    event_id: str
    response_id: str
    command_id: str
    scenario_id: int
    step: str
    owner: str


def _step_outcome(step, result):
    """Pure gate logic for whether a result resolves ``step``.

    Shared by live ResponseSequence.complete() and history replay in
    reconstruct(), so a restart can never disagree with live behavior about
    what counts as success. Returns one of:
      ('FAILED' | 'BLOCKED', reason)  - terminal-for-this-attempt outcome
      ('ADVANCE', keepout_zone_id)    - step resolved; keepout_zone_id is ''
                                        unless step == 'REGISTER_KEEPOUT'
      ('IGNORE', None)                - result does not resolve this step
                                        (e.g. an intermediate RUNNING update)
    """
    state = result.get('state')
    if state in ('FAILED', 'BLOCKED'):
        return state, result.get('result_code', 'STEP_FAILED')
    if state != 'SUCCEEDED':
        return 'IGNORE', None
    required_proof = {'STOP': 'ODOMETRY_STOP_CONFIRMED',
                      'DETOUR': 'NAV2_DETOUR_CONFIRMED'}
    if step in required_proof and result.get('result_code') != required_proof[step]:
        return 'BLOCKED', 'EXECUTION_NOT_CONFIRMED'
    if step == 'SAVE_EVIDENCE' and not (
            result.get('evidence_committed') is True
            and result.get('original_image_path')
            and result.get('annotated_image_path')):
        return 'BLOCKED', 'EVIDENCE_NOT_COMMITTED'
    if step == 'REGISTER_KEEPOUT':
        if not result.get('keepout_zone_id'):
            return 'BLOCKED', 'KEEPOUT_NOT_APPLIED'
        return 'ADVANCE', result['keepout_zone_id']
    return 'ADVANCE', ''


class ResponseSequence:
    """One event response; callers persist requests before external dispatch."""

    def __init__(self, event_id, scenario_id, timeout_sec):
        if (not isinstance(event_id, str) or not event_id.strip()
                or type(scenario_id) is not int or scenario_id not in range(1, 7)
                or not math.isfinite(timeout_sec) or timeout_sec <= 0):
            raise ValueError('event ID, scenario 1..6 and finite timeout required')
        self.event_id = event_id
        self.scenario_id = scenario_id
        self.response_id = str(uuid4())
        self.steps = CABINET_STEPS if scenario_id == 6 else HAZARD_STEPS
        self.timeout = timeout_sec
        self.index = 0
        self.state = 'PENDING'
        self.reason = ''
        self.request = None
        self.started = None
        self.last_now = None
        self.keepout_zone_id = ''

    def _clock(self, now):
        if not math.isfinite(now):
            raise ValueError('finite steady clock required')
        if self.last_now is not None and now < self.last_now:
            self.state, self.reason = 'BLOCKED', 'CLOCK_ROLLBACK'
        self.last_now = now

    def next_request(self, now):
        self._clock(now)
        if self.state != 'PENDING':
            return None
        if self.request is None:
            step = self.steps[self.index]
            self.request = StepRequest(self.event_id, self.response_id,
                                       str(uuid4()), self.scenario_id,
                                       step, OWNERS[step])
            self.started = now
            self.state = 'RUNNING'
        return self.request

    def tick(self, now):
        self._clock(now)
        if self.state == 'RUNNING' and now - self.started >= self.timeout:
            self.state, self.reason = 'BLOCKED', 'RESPONSE_TIMEOUT'

    def complete(self, result, now):
        """Ignore duplicate, wrong-owner, stale-round and out-of-order results."""
        self.tick(now)
        request = self.request
        if request is None or self.state != 'RUNNING':
            return False
        expected = dict(event_id=request.event_id,
                        response_id=request.response_id,
                        command_id=request.command_id,
                        scenario_id=request.scenario_id, step=request.step,
                        component=request.owner)
        if any(result.get(key) != value for key, value in expected.items()):
            return False
        outcome, detail = _step_outcome(request.step, result)
        if outcome == 'IGNORE':
            return False
        if outcome in ('FAILED', 'BLOCKED'):
            self.state, self.reason = outcome, detail
            return True
        if request.step == 'REGISTER_KEEPOUT':
            self.keepout_zone_id = detail
        self.index += 1
        self.request = None
        self.state = 'SUCCEEDED' if self.index == len(self.steps) else 'PENDING'
        return True

    def retry_detour(self, now):
        """Re-run keepout proof and detour, preserving the response round."""
        self._clock(now)
        if (self.state not in ('BLOCKED', 'FAILED') or self.request is None
                or self.request.step != 'DETOUR'):
            return False
        self.index = self.steps.index('REGISTER_KEEPOUT')
        self.request = None
        self.started = None
        self.keepout_zone_id = ''
        self.reason = ''
        self.state = 'PENDING'
        return True

    @classmethod
    def reconstruct(cls, timeout_sec, records):
        """Rebuild a sequence's position from persisted response history for
        one response_id, after a process restart.

        ``records`` is every ``{'request': ..., 'state': ...}`` payload
        persisted for one response_id, in the order they were written
        (across retries too - response_id does not change on retry).
        Returns None if the history shows the sequence already reached
        SUCCEEDED, since there is nothing left to track.

        This never returns a sequence positioned to auto-dispatch: whether
        history shows a step still in flight (last update was RUNNING, no
        terminal result yet) or cleanly finished-but-not-yet-advanced (the
        process died between one step succeeding and the next being sent),
        the result is BLOCKED/RESTART_RECOVERY_PENDING. Only an explicit,
        authorized resume - not simply restarting this process - may turn
        that back into a live PENDING/RUNNING sequence.
        """
        if not records:
            raise ValueError('at least one persisted response record required')
        first = records[0]['request']
        event_id = first['event_id']
        response_id = first['response_id']
        scenario_id = first['scenario_id']
        for record in records:
            request = record['request']
            if (request['event_id'] != event_id
                    or request['response_id'] != response_id
                    or request['scenario_id'] != scenario_id):
                raise ValueError('persisted response history is inconsistent')
        order, by_command = [], {}
        for record in records:
            cid = record['request']['command_id']
            if cid not in by_command:
                order.append(cid)
            by_command[cid] = record
        self = cls(event_id, scenario_id, timeout_sec)
        self.response_id = response_id
        state, reason, keepout_zone_id = 'PENDING', '', ''
        for cid in order:
            record = by_command[cid]
            step = record['request']['step']
            if state in ('BLOCKED', 'FAILED'):
                if not (self.steps[self.index] == 'DETOUR'
                        and step == 'REGISTER_KEEPOUT'):
                    raise ValueError(
                        'persisted response history continues past a '
                        'terminal step without a valid DETOUR retry')
                self.index = self.steps.index('REGISTER_KEEPOUT')
                keepout_zone_id, state, reason = '', 'PENDING', ''
            if step != self.steps[self.index]:
                raise ValueError(
                    'persisted response history is out of step order')
            outcome, detail = _step_outcome(step, record['state'])
            if outcome == 'IGNORE':
                # Last known update for the current step was not terminal
                # (e.g. RUNNING) - the process died mid-step.
                state, reason = 'BLOCKED', 'RESTART_RECOVERY_PENDING'
                break
            if outcome in ('FAILED', 'BLOCKED'):
                state, reason = outcome, detail
                continue
            if step == 'REGISTER_KEEPOUT':
                keepout_zone_id = detail
            self.index += 1
            state = 'SUCCEEDED' if self.index == len(self.steps) else 'PENDING'
        self.keepout_zone_id = keepout_zone_id
        if state == 'SUCCEEDED':
            return None
        if state == 'PENDING':
            # Advanced past the last known step but died before the next
            # one was ever dispatched - still never auto-resumable.
            state, reason = 'BLOCKED', 'RESTART_RECOVERY_PENDING'
        self.state, self.reason = state, reason
        return self
