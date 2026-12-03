#!/usr/bin/env python3
"""Separate the TurtleBot 4 joystick from V1's final velocity topic."""

import argparse
import ast
from pathlib import Path
import shutil
import tempfile


JOY_LAUNCH = Path('/opt/ros/jazzy/share/turtlebot4_bringup/launch/joy_teleop.launch.py')
JOY_REMAP = [('cmd_vel', 'cmd_vel_joystick')]


def remap_joystick(source):
    nodes = [
        node for node in ast.walk(ast.parse(source))
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == 'Node'
        and any(arg.arg == 'name' and isinstance(arg.value, ast.Constant)
                and arg.value.value == 'teleop_twist_joy_node' for arg in node.keywords)
    ]
    if len(nodes) != 1:
        raise ValueError('Could not identify the joystick node in the installed launch file.')
    node = nodes[0]
    for arg in node.keywords:
        if arg.arg == 'remappings':
            if ast.literal_eval(arg.value) == JOY_REMAP:
                return source
            raise ValueError('The joystick already has custom topic remappings.')
    name = next(arg for arg in node.keywords if arg.arg == 'name')
    lines = source.splitlines(keepends=True)
    line = lines[name.lineno - 1]
    indent = line[:len(line) - len(line.lstrip())]
    if not line.lstrip().startswith('name='):
        raise ValueError('The installed joystick launch uses a different layout.')
    lines.insert(name.lineno, f'{indent}remappings={JOY_REMAP!r},\n')
    updated = ''.join(lines)
    ast.parse(updated)
    return updated


def update_joystick(launch, mode):
    source = launch.read_text(encoding='utf-8')
    remapped = remap_joystick(source)
    backup = launch.with_name(launch.name + '.team7-original')
    if mode == 'check':
        print('Joystick launch topic is ' + ('cmd_vel_joystick' if source == remapped else 'cmd_vel'))
        return
    if mode == 'remap':
        if source == remapped:
            print('Joystick launch already remaps to cmd_vel_joystick.')
            return
        if backup.exists() and backup.read_text(encoding='utf-8') != source:
            raise ValueError(f'The installed launch file differs from its saved original at {backup}.')
        if not backup.exists():
            shutil.copy2(launch, backup)
        updated = remapped
    else:
        if not backup.exists():
            raise ValueError(f'Original launch file is missing at {backup}.')
        updated = backup.read_text(encoding='utf-8')
        if source == updated:
            print('Joystick launch already uses its original configuration.')
            return
        if source != remap_joystick(updated):
            raise ValueError('The installed launch file has changed since the remapping was applied.')

    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=launch.parent,
                                     prefix='.team7-joystick-', delete_on_close=False) as temp:
        temp.write(updated)
        temp.flush()
        shutil.copymode(launch, temp.name)
        Path(temp.name).replace(launch)
    print('Joystick launch updated. Restart turtlebot4.service to load the change.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('check', 'remap', 'restore'))
    args = parser.parse_args()
    try:
        update_joystick(JOY_LAUNCH, args.mode)
    except (OSError, ValueError, SyntaxError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
