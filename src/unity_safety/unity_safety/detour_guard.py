"""Correlated, expiring permission to release one event hold for a detour."""

import copy
import math

from unity_interfaces.msg import EventResponseState


class DetourGuard:
    def __init__(self, owner, *, lease_sec, proof_timeout_sec):
        if not all(math.isfinite(v) and v > 0
                   for v in (lease_sec, proof_timeout_sec)):
            raise ValueError('positive finite detour guard timeouts required')
        self.owner, self.lease, self.proof_timeout = owner, lease_sec, proof_timeout_sec
        self.proofs, self.commands = {}, {}
        self.last_now = None
        self.last_ros = None

    def emit(self, entry, state, code):
        msg = copy.deepcopy(entry['request'])
        msg.component = 'unity_safety_supervisor'
        msg.stamp = self.owner.get_clock().now().to_msg()
        msg.state, msg.result_code = state, code
        entry['result'] = msg
        self.owner._response_pub.publish(msg)

    def revoke(self, entry, reason):
        if entry['state'] != 'GRANTED':
            return
        entry['state'] = 'BLOCKED'
        self.owner._event_holds.add(entry['key'][:2])
        self.owner._hazard_active = True
        self.emit(entry, 'BLOCKED', reason)

    def receive(self, msg):
        now = self.owner._now()
        self.tick()
        key = (msg.event_id, msg.response_id, msg.scenario_id)
        if (msg.component == 'unity_navigation_adapter'
                and msg.step == 'REGISTER_KEEPOUT' and msg.state == 'SUCCEEDED'
                and msg.result_code == 'GLOBAL_COSTMAP_OBSERVED'
                and msg.keepout_zone_id and msg.command_id):
            source_stamp = msg.stamp.sec * 1000000000 + msg.stamp.nanosec
            age = (self.owner.get_clock().now().nanoseconds - source_stamp) / 1e9
            if not 0 <= age < self.proof_timeout:
                return
            if len(self.proofs) < 1024 or key in self.proofs:
                self.proofs[key] = (msg.keepout_zone_id, now)
            return
        if (msg.component != 'unity_mission_manager' or msg.step != 'DETOUR'
                or not msg.command_id):
            return
        stamp = msg.stamp.sec * 1000000000 + msg.stamp.nanosec
        age = (self.owner.get_clock().now().nanoseconds - stamp) / 1e9
        if not 0 <= age < self.proof_timeout:
            return
        entry = self.commands.get(msg.command_id)
        if entry is not None:
            if entry['key'] != key or entry['request'].keepout_zone_id != msg.keepout_zone_id:
                return
            if msg.result_code == 'NAV2_DETOUR_READY':
                self.owner._response_pub.publish(entry['result'])
            elif entry['state'] == 'GRANTED':
                if msg.state in ('FAILED', 'BLOCKED'):
                    self.revoke(entry, 'DETOUR_EXECUTION_FAILED')
                elif msg.state == 'RUNNING' and msg.result_code == 'NAV2_DETOUR_EXECUTING':
                    if stamp > entry['last_stamp']:
                        entry['renewed'] = now
                        entry['last_stamp'] = stamp
                elif msg.state == 'SUCCEEDED' and msg.result_code == 'NAV2_DETOUR_CONFIRMED':
                    entry['state'] = 'DONE'  # No hold removal here.
            return
        if msg.state != 'RUNNING' or msg.result_code != 'NAV2_DETOUR_READY':
            return
        if len(self.commands) >= 1024:
            return  # No grant; caller times out with its STOP still held.
        entry = dict(key=key, request=copy.deepcopy(msg), state='BLOCKED',
                     renewed=now, last_stamp=stamp)
        self.commands[msg.command_id] = entry
        proof = self.proofs.get(key)
        matched = [item for item in self.owner._stop_commands.values()
                   if (item['request'].event_id, item['request'].response_id,
                       item['request'].scenario_id) == key]
        reason = None
        if (not matched or any(item['tracker'].state != 'SUCCEEDED' for item in matched)):
            reason = 'STOP_NOT_CONFIRMED'
        elif self.owner._event_holds != {key[:2]}:
            reason = 'OTHER_HOLD_OR_MISSING_EVENT_HOLD'
        elif (proof is None or proof[0] != msg.keepout_zone_id
              or now - proof[1] >= self.proof_timeout):
            reason = 'KEEPOUT_PROOF_UNAVAILABLE'
        else:
            reason = self.owner._prepare_detour_release()
        if reason is not None:
            self.emit(entry, 'BLOCKED', reason)
            return
        self.owner._event_holds.remove(key[:2])
        self.owner._hazard_active = bool(self.owner._event_holds)
        entry['state'] = 'GRANTED'
        self.emit(entry, 'RUNNING', 'DETOUR_RELEASE_GRANTED')

    def tick(self):
        now = self.owner._now()
        ros_now = self.owner.get_clock().now().nanoseconds
        rollback = ((self.last_now is not None and now < self.last_now)
                    or (self.last_ros is not None and ros_now < self.last_ros))
        self.last_now = now
        self.last_ros = ros_now
        for entry in self.commands.values():
            if rollback or now - entry['renewed'] >= self.lease:
                self.revoke(entry, 'DETOUR_LEASE_EXPIRED')
            if entry['state'] == 'GRANTED':
                reason = self.owner._detour_health_problem()
                if reason is not None:
                    self.revoke(entry, reason)
