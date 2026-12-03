"""Dataset and action schema shared by recorder, trainer, and runner."""

import numpy as np

from so101_arm_control.model import ARM_JOINTS, GRIPPER_JOINT


JOINTS = (*ARM_JOINTS, GRIPPER_JOINT)
LOWER = np.array([-1.91986, -1.74533, -1.69, -1.65806, -2.74385, -0.174533])
UPPER = np.array([1.91986, 1.74533, 1.69, 1.65806, 2.84121, 1.74533])
SCHEMA_VERSION = 1


def ordered_positions(message):
    if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
        raise ValueError('Invalid JointState names or positions')
    lookup = dict(zip(message.name, message.position))
    try:
        values = np.array([lookup[name] for name in JOINTS], dtype=np.float64)
    except KeyError as error:
        raise ValueError(f'Missing joint {error}') from error
    if not np.all(np.isfinite(values)):
        raise ValueError('Joint positions must be finite')
    return values


def validate_target(values):
    values = np.asarray(values, dtype=np.float64)
    if values.shape != (6,) or not np.all(np.isfinite(values)):
        raise ValueError('Expected six finite target positions')
    if np.any(values < LOWER) or np.any(values > UPPER):
        raise ValueError('Target exceeds SO101 URDF joint limits')
    return values
