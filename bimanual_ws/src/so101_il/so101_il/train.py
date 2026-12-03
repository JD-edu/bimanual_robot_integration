"""Train a nearest-demonstration policy for the five-step teaching task."""

import argparse
from pathlib import Path

import numpy as np

from .schema import JOINTS, SCHEMA_VERSION, validate_target


def train(episodes, output: Path):
    observations, targets, steps = [], [], []
    for path in episodes:
        with np.load(path, allow_pickle=False) as data:
            if int(data['schema_version']) != SCHEMA_VERSION:
                raise ValueError(f'{path}: unsupported dataset schema')
            if tuple(data['joints'].tolist()) != JOINTS:
                raise ValueError(f'{path}: joint order mismatch')
            obs = np.asarray(data['observation'], dtype=np.float64)
            actions = np.asarray(data['target'], dtype=np.float64)
            phase = np.asarray(data['step'], dtype=np.int32)
            if obs.ndim != 2 or obs.shape[1] != 9 or actions.shape != (len(obs), 6):
                raise ValueError(f'{path}: invalid observation or target shape')
            if not np.all(np.isfinite(obs)) or not np.array_equal(phase, np.arange(len(obs))):
                raise ValueError(f'{path}: invalid observation or phase')
            for action in actions:
                validate_target(action)
            observations.append(obs)
            targets.append(actions)
            steps.append(phase)
    if not observations or len(set(len(x) for x in steps)) != 1:
        raise ValueError('Need episodes with the same positive number of steps')
    observations = np.concatenate(observations)
    targets = np.concatenate(targets)
    steps = np.concatenate(steps)
    if output.exists():
        raise ValueError(f'Output already exists: {output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output, schema_version=np.array(SCHEMA_VERSION),
                        joints=np.array(JOINTS), observation=observations,
                        target=targets, step=steps,
                        episode_count=np.array(len(episodes)))
    return len(steps)


class ExemplarPolicy:
    def __init__(self, path: Path):
        with np.load(path, allow_pickle=False) as data:
            if int(data['schema_version']) != SCHEMA_VERSION or tuple(data['joints'].tolist()) != JOINTS:
                raise ValueError('Policy schema or joint order mismatch')
            self.observation = np.asarray(data['observation'], dtype=np.float64)
            self.target = np.asarray(data['target'], dtype=np.float64)
            self.step = np.asarray(data['step'], dtype=np.int32)
        if self.observation.ndim != 2 or self.observation.shape[1] != 9 or self.target.shape != (len(self.step), 6):
            raise ValueError('Policy arrays have invalid shapes')
        if not np.all(np.isfinite(self.observation)):
            raise ValueError('Policy observations are not finite')
        for target in self.target:
            validate_target(target)
        self.steps = int(np.max(self.step)) + 1
        if set(self.step.tolist()) != set(range(self.steps)):
            raise ValueError('Policy steps are not contiguous')

    def predict(self, observation, step):
        observation = np.asarray(observation, dtype=np.float64)
        if observation.shape != (9,) or not np.all(np.isfinite(observation)):
            raise ValueError('Expected nine finite observation values')
        subset = np.flatnonzero(self.step == step)
        if len(subset) == 0:
            raise ValueError(f'Policy has no step {step}')
        scale = np.array([1.0] * 6 + [0.5] * 3)
        distances = np.linalg.norm((self.observation[subset] - observation) / scale, axis=1)
        best = int(np.argmin(distances))
        if distances[best] > 1.5:
            raise ValueError(f'Observation outside demonstrated range: {distances[best]:.2f}')
        return validate_target(self.target[subset[best]].copy())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episodes', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    try:
        count = train(args.episodes, args.output)
    except (OSError, KeyError, ValueError) as error:
        parser.error(str(error))
    print(f'Trained exemplar policy from {len(args.episodes)} episodes, {count} samples: {args.output}')


if __name__ == '__main__':
    main()
