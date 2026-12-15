"""actuator_check: validate actuators.yaml and actions.yaml before anything moves."""

from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path
import sys

from runtime_actuators.config import Config, ConfigError, resources


def _default_config_dir() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('robot_actuators')) / 'config'
    except Exception:  # not in a sourced ROS workspace: use the source tree
        return Path(__file__).resolve().parents[1] / 'config'


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--actuators', type=Path, help='path to actuators.yaml')
    parser.add_argument('--actions', type=Path, help='path to actions.yaml')
    parser.add_argument('--list', action='store_true', help='list each action and its actuators')
    args = parser.parse_args(argv)

    config_dir = _default_config_dir()
    actuators_path = args.actuators or config_dir / 'actuators.yaml'
    actions_path = args.actions or config_dir / 'actions.yaml'
    try:
        config = Config.load(actuators_path, actions_path)
    except ConfigError as exc:
        print(f'INVALID: {len(exc.issues)} problem(s)')
        for issue in exc.issues:
            print(f'  - {issue}')
        return 1

    drivers = Counter(a.driver for a in config.actuators.values())
    variants = sum(len(a.combinations()) for a in config.actions.values())
    print(f'OK: {len(config.actuators)} actuators ({dict(sorted(drivers.items()))}), '
          f'{len(config.actions)} actions ({variants} variants)')
    if args.list:
        for action in config.actions.values():
            used: set[str] = set()
            for combo in action.combinations():
                used |= resources(config.expand(action.name, **combo))
            print(f'  {action.name}: {len(used)} actuators, on_fail={action.on_fail}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
