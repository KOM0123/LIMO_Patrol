"""Verify the declared scenario contract, not a running event executor."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml


@pytest.fixture
def contract():
    share = Path(get_package_share_directory('unity_event'))
    path = share / 'config' / 'event_response_contract.yaml'
    source = Path(__file__).resolve().parents[1] / 'config' / path.name
    assert source.read_bytes() == path.read_bytes()
    return yaml.safe_load(path.read_text())


@pytest.mark.parametrize('scenario_id', [1, 2, 3, 4, 5])
def test_hazard_scenario_order_is_identical(contract, scenario_id):
    scenario = next(item for item in contract['scenarios']
                    if item['scenario_id'] == scenario_id)
    assert scenario['steps'] == [
        'STOP', 'SAVE_EVIDENCE', 'MAP_MARKER', 'ALERT',
        'REGISTER_KEEPOUT', 'DETOUR',
    ]


def test_open_cabinet_does_not_request_stop_keepout_or_detour(contract):
    scenario = contract['scenarios'][5]
    assert scenario['scenario_id'] == 6
    assert scenario['steps'] == [
        'SAVE_EVIDENCE', 'MAP_MARKER', 'ALERT', 'CONTINUE',
    ]
    assert scenario['keepout_release'] == 'not_applicable'


def test_maintenance_zone_requires_administrator_release(contract):
    assert contract['scenarios'][4]['scenario_id'] == 5
    assert contract['scenarios'][4]['keepout_release'] == 'administrator_only'


def test_contract_is_not_runtime_configuration_or_final_thresholds(contract):
    assert contract['kind'] == 'event_response_contract_not_runtime_config'
    assert contract['runtime_enabled'] is False
    assert all(value is None for value in contract['thresholds'].values())
    assert {item['scenario_id'] for item in contract['scenarios']} == {
        1, 2, 3, 4, 5, 6,
    }
    for scenario in contract['scenarios']:
        assert all(step in contract['step_owners']
                   for step in scenario['steps'])
