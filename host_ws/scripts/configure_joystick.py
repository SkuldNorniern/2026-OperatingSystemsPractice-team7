#!/usr/bin/env python3
"""Disable or reconfigure the TurtleBot 4 joystick velocity publisher."""

import argparse
import ast
from pathlib import Path
import shutil
import tempfile


JOY_LAUNCH = Path('/opt/ros/jazzy/share/turtlebot4_bringup/launch/joy_teleop.launch.py')
JOY_REMAP = [('cmd_vel', 'cmd_vel_joystick')]
DISABLED_JOYSTICK = '# Team7 disabled the joystick velocity publisher.'


def find_joystick(tree):
    nodes = [
        node for node in ast.walk(tree)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == 'Node'
        and any(arg.arg == 'name' and isinstance(arg.value, ast.Constant)
                and arg.value.value == 'teleop_twist_joy_node' for arg in node.keywords)
    ]
    if len(nodes) != 1:
        raise ValueError('Could not identify the joystick node in the installed launch file.')
    return nodes[0]


def remap_joystick(source):
    node = find_joystick(ast.parse(source))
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


def disable_joystick(source):
    tree = ast.parse(source)
    joystick = find_joystick(tree)
    names = [node.targets[0].id for node in ast.walk(tree)
             if isinstance(node, ast.Assign) and node.value is joystick
             and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name)]
    registrations = [
        node for node in ast.walk(tree)
        if isinstance(node, ast.Expr) and isinstance(call := node.value, ast.Call)
        and isinstance(call.func, ast.Attribute) and call.func.attr == 'add_action'
        and len(call.args) == 1 and isinstance(call.args[0], ast.Name)
        and call.args[0].id in names
    ]
    if DISABLED_JOYSTICK in source and not registrations:
        return source
    if len(registrations) != 1:
        raise ValueError('Could not identify how the installed launch starts the joystick node.')
    action = registrations[0]
    lines = source.splitlines(keepends=True)
    first = lines[action.lineno - 1]
    if first[:action.col_offset].strip() or lines[action.end_lineno - 1][action.end_col_offset:].strip():
        raise ValueError('The joystick registration shares a line with other launch code.')
    lines[action.lineno - 1:action.end_lineno] = [f'{first[:action.col_offset]}{DISABLED_JOYSTICK}\n']
    updated = ''.join(lines)
    ast.parse(updated)
    return updated


def update_joystick(launch, mode):
    source = launch.read_text(encoding='utf-8')
    backup = launch.with_name(launch.name + '.team7-original')
    if mode == 'check':
        if DISABLED_JOYSTICK in source and source == disable_joystick(source):
            print('Joystick velocity publisher is disabled in the launch file.')
        else:
            topic = 'cmd_vel_joystick' if source == remap_joystick(source) else 'cmd_vel'
            print(f'Joystick launch topic is {topic}')
        return

    if backup.exists():
        original = backup.read_text(encoding='utf-8')
        if source != original:
            applied = disable_joystick if DISABLED_JOYSTICK in source else remap_joystick
            if source != applied(original):
                raise ValueError(f'The installed launch file differs from the Team7 changes based on {backup}.')
    elif mode == 'restore':
        raise ValueError(f'Original launch file is missing at {backup}.')
    elif DISABLED_JOYSTICK in source and mode == 'remap':
        raise ValueError(f'Original launch file is needed to re-enable the joystick at {backup}.')
    else:
        original = source

    transforms = {'disable': disable_joystick, 'remap': remap_joystick}
    updated = original if mode == 'restore' else transforms[mode](original)
    if source == updated:
        print('Joystick launch already uses the requested configuration.')
        return
    if not backup.exists():
        shutil.copy2(launch, backup)

    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=launch.parent,
                                     prefix='.team7-joystick-', delete_on_close=False) as temp:
        temp.write(updated)
        temp.flush()
        shutil.copymode(launch, temp.name)
        Path(temp.name).replace(launch)
    print('Joystick launch updated. Restart turtlebot4.service to load the change.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('check', 'disable', 'remap', 'restore'))
    args = parser.parse_args()
    try:
        update_joystick(JOY_LAUNCH, args.mode)
    except (OSError, ValueError, SyntaxError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
