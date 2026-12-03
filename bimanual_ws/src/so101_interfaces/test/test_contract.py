"""The contract checker must reject ambiguous ROS ownership and TF trees."""

from copy import deepcopy
from pathlib import Path

from so101_interfaces.contract import load_contract, validate_contract


CONTRACT = Path(__file__).parents[1] / 'config' / 'contract.json'


def test_course_contract_is_valid():
    assert validate_contract(load_contract(CONTRACT)) == []


def test_duplicate_topic_is_rejected():
    contract = load_contract(CONTRACT)
    contract['topics'].append(deepcopy(contract['topics'][0]))
    assert any('duplicate topics name' in error for error in validate_contract(contract))


def test_tf_cycle_is_rejected():
    contract = load_contract(CONTRACT)
    contract['transforms'].append({'parent': 'gripper_frame_link', 'child': 'map', 'owner': 'invalid'})
    assert any('TF cycle' in error for error in validate_contract(contract))
