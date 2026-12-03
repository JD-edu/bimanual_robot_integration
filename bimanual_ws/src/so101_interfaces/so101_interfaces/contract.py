"""Load and validate the interface contract before implementing each unit."""

import argparse
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def load_contract(path):
    with Path(path).open(encoding='utf-8') as stream:
        return json.load(stream)


def validate_contract(contract):
    """Return human-readable errors; an empty list means the contract is valid."""
    errors = []
    if contract.get('schema_version') != 1:
        errors.append('schema_version must be 1')
    for field in ('topics', 'actions', 'transforms'):
        if not isinstance(contract.get(field), list):
            errors.append(f'{field} must be a list')
    if errors:
        return errors

    for kind in ('topics', 'actions'):
        seen = set()
        for index, item in enumerate(contract[kind]):
            label = f'{kind}[{index}]'
            if not isinstance(item, dict):
                errors.append(f'{label} must be an object')
                continue
            name = item.get('name')
            if not isinstance(name, str) or not name.startswith('/') or name == '/':
                errors.append(f'{label}.name must be an absolute ROS name')
            elif name in seen:
                errors.append(f'duplicate {kind} name: {name}')
            else:
                seen.add(name)
            expected_separator = '/msg/' if kind == 'topics' else '/action/'
            interface_type = item.get('type')
            if (not isinstance(interface_type, str)
                    or interface_type.count(expected_separator) != 1
                    or not all(interface_type.split(expected_separator))):
                errors.append(f'{label}.type must be a ROS {kind[:-1]} type')
            if not isinstance(item.get('owner'), str) or not item['owner']:
                errors.append(f'{label}.owner is required')
            if not isinstance(item.get('unit'), int) or item['unit'] < 1:
                errors.append(f'{label}.unit must be a positive lesson number')

    parents = {}
    for index, transform in enumerate(contract['transforms']):
        label = f'transforms[{index}]'
        if not isinstance(transform, dict):
            errors.append(f'{label} must be an object')
            continue
        parent, child = transform.get('parent'), transform.get('child')
        if not isinstance(parent, str) or not parent or not isinstance(child, str) or not child:
            errors.append(f'{label} needs parent and child frame names')
            continue
        if parent == child or child in parents:
            errors.append(f'{label} repeats or self-parents frame {child}')
        parents[child] = parent
        if not isinstance(transform.get('owner'), str) or not transform['owner']:
            errors.append(f'{label}.owner is required')
    for child in parents:
        visited = set()
        frame = child
        while frame in parents:
            if frame in visited:
                errors.append(f'TF cycle contains {frame}')
                break
            visited.add(frame)
            frame = parents[frame]
    return errors


def main():
    parser = argparse.ArgumentParser(description='Inspect the SO101 course interface contract')
    parser.add_argument('--check', action='store_true', help='Validate without printing the full contract')
    parser.add_argument('--file', type=Path, help='Validate a contract JSON file in the source tree')
    args = parser.parse_args()
    path = args.file or Path(get_package_share_directory('so101_interfaces')) / 'config/contract.json'
    contract = load_contract(path)
    errors = validate_contract(contract)
    if errors:
        parser.exit(1, '\n'.join(errors) + '\n')
    print(f"Contract OK: {len(contract['topics'])} topics, "
          f"{len(contract['actions'])} actions, {len(contract['transforms'])} TF edges")
    if not args.check:
        print(json.dumps(contract, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
