"""Run the upstream rust_base demo with the V1 mission."""
import argparse
import fcntl
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import zipfile

from run_robot import ROOT, load_config, parser as mission_parser
from run_processes import RunProcesses, StopRequested
from visualization import VIEWER_PROFILE, find_native_viewer, prepare_viewer_profile

DEMO = Path('host_ws/scripts/run_demo.sh')
WORKSPACE = Path('host_ws/ros2_ws')
RUST_BASE_REF = 'refs/remotes/origin/rust_base'
RUST_BASE_COMMIT = 'f23a879beb1faad95346b41dfda189913227eaf8'
REQUIRED_NODES = ('velocity_guard', 'explorer', 'aruco_detector')
RUST_NAVIGATION_NODES = ('navigator', 'slam')


def has_rust_base_source(checkout):
    launch = checkout / WORKSPACE / 'src/team7_bringup/launch/team7.launch.py'
    return (checkout / DEMO).is_file() and launch.is_file()


def installed_node(checkout, name):
    install = checkout / WORKSPACE / 'install'
    for prefix in (install / 'team7_nodes', install):
        executable = prefix / 'lib/team7_nodes' / name
        if executable.is_file():
            return executable
    return None


def has_rust_base_build(checkout, required_nodes):
    return ((checkout / WORKSPACE / 'install/setup.bash').is_file()
            and all(installed_node(checkout, node) is not None for node in required_nodes))


def registered_worktrees(root):
    listing = subprocess.check_output(['git', 'worktree', 'list', '--porcelain', '-z'], cwd=root, text=True)
    return [Path(field.removeprefix('worktree ')) for field in listing.split('\0') if field.startswith('worktree ')]


def rust_base_candidates(root, default, override, worktrees):
    if override is not None:
        override = override.expanduser().resolve()
        if not has_rust_base_source(override):
            raise ValueError(f'{override} does not contain the rust_base demo.')
    candidates = [override] if override is not None else []
    candidates.extend((default, root.parent / 'rust_base'))
    candidates.extend(worktrees)
    for prefix in filter(None, os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep)):
        path = Path(prefix)
        install = path if path.name == 'install' else path.parent
        if install.parts[-3:] == ('host_ws', 'ros2_ws', 'install'):
            candidates.append(install.parents[2])
    candidates.extend(path for path in root.parent.iterdir() if root.name in path.name or 'rust_base' in path.name)
    return list(dict.fromkeys(candidates))


def prepare_rust_base(root, default, candidates, processes, worktrees, *, rust_backend=False):
    def matches_revision(path):
        if not has_rust_base_source(path):
            return False
        head = subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=path, text=True, capture_output=True)
        return head.returncode == 0 and head.stdout.strip() == RUST_BASE_COMMIT

    checkout = next((path for path in candidates if matches_revision(path)), None)
    if checkout is None:
        if default.exists() or default.is_symlink():
            raise ValueError(f'{default} exists but does not contain rust_base {RUST_BASE_COMMIT[:7]}.')
        if shutil.which('colcon') is None:
            raise ValueError('colcon is needed to build the updated rust_base workspace.')
        ref_exists = subprocess.run(['git', 'cat-file', '-e', f'{RUST_BASE_COMMIT}^{{commit}}'],
                                    cwd=root, stderr=subprocess.DEVNULL)
        if ref_exists.returncode != 0:
            processes.run(['git', 'fetch', 'origin', f'refs/heads/rust_base:{RUST_BASE_REF}'], cwd=root)
        checkout = default
        if default in worktrees:
            # A moved or missing checkout may still own this path in Git.
            suffix = 1
            while checkout in worktrees or os.path.lexists(checkout):
                checkout = default.with_name(f'{default.name}-{suffix}')
                suffix += 1
            print(f'Git still has {default} registered. Creating the checkout at {checkout}.', flush=True)
        processes.run(['git', 'worktree', 'add', '--detach', str(checkout), RUST_BASE_COMMIT], cwd=root)

    workspace = checkout / WORKSPACE
    required_nodes = REQUIRED_NODES + RUST_NAVIGATION_NODES if rust_backend else REQUIRED_NODES
    stamp = workspace / 'install/.team7_v1_rust_base_commit'
    print(f'Using rust_base {RUST_BASE_COMMIT[:7]} at {checkout}', flush=True)
    if has_rust_base_build(checkout, required_nodes) and stamp.is_file() and stamp.read_text().strip() == RUST_BASE_COMMIT:
        return checkout
    if shutil.which('colcon') is None:
        raise ValueError('colcon is needed to build rust_base. See the Ubuntu setup in host_ws/robot_runtime/README.md.')
    print(f'Building the rust_base ROS workspace at {workspace}', flush=True)
    processes.run(['colcon', 'build', '--symlink-install', '--packages-select', 'team7_nodes', 'team7_bringup'],
                  cwd=workspace)
    if not has_rust_base_build(checkout, required_nodes):
        raise ValueError(f'Build at {workspace} did not produce the ROS setup and {", ".join(required_nodes)}.')
    stamp.write_text(RUST_BASE_COMMIT + '\n')
    return checkout


def start_logged(processes, command, cwd, log_path, env):
    log = log_path.open('w', encoding='utf-8')
    try:
        process = processes.start(command, cwd=cwd, env=env, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True, errors='replace')
    except (OSError, StopRequested):
        log.close()
        raise

    def relay():
        with log, process.stdout:
            terminal = True
            for line in process.stdout:
                log.write(line)
                log.flush()
                if terminal:
                    try:
                        print(line, end='', flush=True)
                    except OSError:
                        terminal = False

    thread = threading.Thread(target=relay, daemon=True)
    thread.start()
    return process, thread


def sourced_command(install, command):
    return ['bash', '-ec', 'source "$1"; shift; exec "$@"', Path(command[0]).name, str(install), *command]


def prepare_live_demo(demo, folder):
    """Use the pinned launch sequence and keep recording errors local to rosbag."""
    source = demo.read_text()
    scripts_dir = next((line for line in source.splitlines() if line.startswith('HERE=')), None)
    optional_packages = ' aruco_opencv rosbag2_transport rosbag2_storage_mcap; do'
    recording_failure = "echo 'error: recording failed; robot preparation cancelled' >&2\n      exit 1"
    if (scripts_dir is None or source.count(optional_packages) != 1
            or source.count(recording_failure) != 1):
        raise ValueError('The pinned rust_base launcher has an unexpected layout.')
    source = source.replace(scripts_dir, f'HERE={shlex.quote(str(demo.parent))}', 1)
    source = source.replace(optional_packages, '; do', 1)
    source = source.replace(recording_failure, (
        "echo 'Warning: rosbag startup failed. See recorder.log.' >&2\n"
        '      wait "$RECORDER_PID" || true\n'
        '      RECORDER_PID=""'
    ), 1)
    launcher = folder / 'run_demo_live.sh'
    launcher.write_text(source)
    return launcher


def live_ros_environment(checkout):
    env = os.environ.copy()
    # Pass the V1 live default to run_demo.sh, even after a replay in this shell.
    env['TB4_DOMAIN'] = env.get('TB4_DOMAIN') or '7'
    env['ROS_DOMAIN_ID'] = env['TB4_DOMAIN']
    env['RMW_IMPLEMENTATION'] = env.get('RMW_IMPLEMENTATION') or 'rmw_fastrtps_cpp'
    # Match the DDS transport used by the demo when the robot cable is connected.
    addresses = subprocess.run(['ip', '-4', '-o', 'addr', 'show', 'scope', 'global'],
                               capture_output=True, text=True, check=True).stdout
    if any('inet 192.168.185.10/' in line for line in addresses.splitlines()):
        env['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(
            checkout / WORKSPACE / 'src/team7_bringup/config/fastdds_wired.xml')
    return env


def summarize_recording(demo, folder, env):
    if (folder / 'summary.json').is_file() or not any(folder.glob('rosbag_*/metadata.yaml')):
        return
    command = [sys.executable, str(demo.with_name('summarize_run.py')), str(folder)]
    try:
        with (folder / 'summary.log').open('w', encoding='utf-8') as log:
            subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                           check=True, timeout=30)
    except (OSError, subprocess.SubprocessError) as exc:
        print(f'Could not summarize rosbag ({exc}). See rust_base/summary.log.',
              file=sys.stderr, flush=True)


def desktop_directory():
    home = Path.home()
    desktop = home / 'Desktop'
    try:
        result = subprocess.run(['xdg-user-dir', 'DESKTOP'], capture_output=True, text=True,
                                check=True, timeout=2)
        location = Path(result.stdout.strip())
        if location.is_absolute() and location != home:
            desktop = location
    except (OSError, subprocess.SubprocessError):
        pass
    return desktop


def save_desktop_logs(*paths):
    logs = [path for path in paths if path.is_file()]
    if not logs:
        return
    desktop = desktop_directory()
    try:
        desktop.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f'Could not access the Desktop directory ({exc}).', file=sys.stderr, flush=True)
        return

    for path in logs:
        destination = desktop / path.name
        try:
            with tempfile.NamedTemporaryFile(dir=desktop, prefix='.team7-log-', delete_on_close=False) as log:
                with path.open('rb') as source:
                    shutil.copyfileobj(source, log)
                log.flush()
                Path(log.name).replace(destination)
        except OSError as exc:
            print(f'Could not save the Desktop copy of {path.name} ({exc}).',
                  file=sys.stderr, flush=True)
        else:
            print(f'Log saved to {destination}', flush=True)


def archive_recording(folder, stack_output):
    bags = sorted(path.parent for path in stack_output.glob('rosbag_*/metadata.yaml')
                  if any(path.parent.glob('*.mcap')))
    if not bags:
        return
    files = [path for bag in bags for path in sorted(bag.rglob('*')) if path.is_file()]
    diagnostics = (folder / 'mission.log', folder / 'stack.log',
                   stack_output / 'recorder.log', stack_output / 'summary.json')
    files.extend(path for path in diagnostics if path.is_file())

    desktop = desktop_directory()
    destination = desktop / f'{folder.name}-rosbag.zip'
    try:
        desktop.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=desktop, prefix='.team7-bag-', delete_on_close=False) as temp:
            with zipfile.ZipFile(temp, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=1) as archive:
                for path in files:
                    archive.write(path, path.relative_to(folder))
            temp.flush()
            Path(temp.name).replace(destination)
    except (OSError, zipfile.LargeZipFile) as exc:
        print(f'Could not create the rosbag ZIP ({exc}). Original recording is at {stack_output}.',
              file=sys.stderr, flush=True)
    else:
        print(f'Rosbag ZIP saved to {destination}', flush=True)


def start_rviz_fallback(processes, install, share, folder, env):
    command = sourced_command(install, ['ros2', 'run', 'rviz2', 'rviz2', '-d', str(share / 'rviz/stock.rviz')])
    print('Opening RViz after team7_viz failed. See team7_viz.log.', flush=True)
    rviz_env = dict(env, QT_QPA_PLATFORM='xcb') if env.get('WAYLAND_DISPLAY') else env
    try:
        _, log = start_logged(processes, command, ROOT, folder / 'rviz.log', rviz_env)
        return log
    except OSError as exc:
        print(f'Could not start RViz: {exc}', file=sys.stderr, flush=True)
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, add_help=False)
    ap.add_argument('--rust-base', type=Path, help='Use this rust_base checkout (overrides TEAM7_RUST_BASE)')
    ap.add_argument('--no-prepare', action='store_true', help='Skip undocking and odometry reset')
    ap.add_argument('--no-record', action='store_true', help='Run without rosbag recording')
    ap.add_argument('--no-rviz', action='store_true', help='Run without a map viewer')
    if '-h' in sys.argv[1:] or '--help' in sys.argv[1:]:
        ap.print_help()
        mission_parser().print_help()
        return 0
    stack_args, mission_args = ap.parse_known_args()
    # Nav2's first transform is allowed up to 60 seconds during bringup.
    mission_args = ['--timeout', '75', *mission_args]
    robot_parser = mission_parser()
    args = robot_parser.parse_args(mission_args)
    rust_backend = os.environ.get('TEAM7_V1_RUST_BACKEND') == '1'
    if rust_backend and (args.map_topic, args.map_frame, args.base_frame) != ('/map', 'map', 'base_link'):
        ap.error('The rust_base backend uses /map with map and base_link frames.')
    cfg = load_config(robot_parser, args, require_room_size=False)
    processes = RunProcesses()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, processes.request_stop)
    try:
        status = run_demo(args, cfg, stack_args, mission_args, processes, rust_backend=rust_backend)
    except StopRequested:
        status = 130
    finally:
        processes.close()
    if processes.interrupted is not None:
        return 128 + processes.interrupted
    return status or int(bool(processes.remaining))


def backend_settings(rust_backend):
    if rust_backend:
        return 'rust-base-v1-native', ['nav:=team7', 'slam_backend:=team7'], ['--rust-navigation']
    return 'rust-base-v1', ['nav:=nav2', 'slam_backend:=toolbox'], []


def run_demo(args, cfg, stack_args, mission_args, processes, *, rust_backend=False):
    checkout_env = os.environ.get('TEAM7_RUST_BASE')
    override = stack_args.rust_base or (Path(checkout_env) if checkout_env else None)
    default = ROOT.with_name(f'{ROOT.name}-rust_base-{RUST_BASE_COMMIT[:7]}')
    lock_dir = Path(os.environ.get('XDG_RUNTIME_DIR') or tempfile.gettempdir())
    try:
        with (lock_dir / f'team7_v1_build_{os.getuid()}.lock').open('a') as lock:
            while True:
                processes.check()
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    time.sleep(.1)
            worktrees = registered_worktrees(ROOT)
            candidates = rust_base_candidates(ROOT, default, override, worktrees)
            checkout = prepare_rust_base(ROOT, default, candidates, processes, worktrees, rust_backend=rust_backend)
            if args.execute and not (ROOT / 'target/release/libtb4_aruco_gazebo.so').is_file():
                processes.run(['bash', str(ROOT / 'host_ws/scripts/build_robot.sh')], cwd=ROOT)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        print(f'Could not prepare the robot workspace: {exc}\nSee host_ws/robot_runtime/README.md.', file=sys.stderr)
        return 2
    demo = checkout / DEMO
    install = checkout / WORKSPACE / 'install/setup.bash'
    # Validate dependencies before starting the upstream demo.
    import action_msgs.msg, cv2, nav2_msgs.action, nav2_msgs.msg, numpy, rclpy, tf2_ros, visualization_msgs.msg
    if args.execute:
        from rust_detector import RustDetector
        RustDetector(cfg['dictionary']).close()

    run_label, launch_backend, mission_backend = backend_settings(rust_backend)
    folder = args.output_dir.expanduser().resolve() / f"{time.strftime('%Y%m%d-%H%M%S')}-{run_label}"
    folder.mkdir(parents=True)
    show_map = args.execute and not stack_args.no_rviz
    viewer = None
    if show_map and (args.map_frame, args.base_frame) == ('map', 'base_link'):
        viewer = find_native_viewer(path / WORKSPACE / 'install' for path in [checkout, *candidates])
        if viewer is not None:
            try:
                prepare_viewer_profile(folder / 'viewer_config', map_topic=args.map_topic,
                                       scan_topic=args.scan_topic, image_topic=args.image_topic)
            except OSError as exc:
                print(f'Could not configure team7_viz: {exc}. Using RViz.', file=sys.stderr, flush=True)
                viewer = None
    try:
        launcher = prepare_live_demo(demo, folder)
    except (OSError, ValueError) as exc:
        print(f'Could not prepare the rust_base live launcher ({exc}).', file=sys.stderr)
        return 2
    prepare = args.execute and not stack_args.no_prepare
    record = args.execute and not stack_args.no_record
    command = ['bash', str(launcher)]
    if not prepare:
        command.append('--no-prepare')
    stack_output = folder / 'rust_base'
    recorder_log_path = stack_output / 'recorder.log'
    mission_log_path = folder / 'mission.log'
    # Start the optional native viewer separately so its absence cannot abort the ROS launch.
    command += ['explorer:=none', 'mission:=false', 'viewer:=false',
                *launch_backend, 'aruco:=team7',
                f'marker_dict:={cfg["dictionary"].removeprefix("DICT_")}',
                f'output_dir:={stack_output}',
                f'record:={str(record).lower()}',
                f'rviz:={str(show_map and viewer is None).lower()}']
    command.append(f'camera_topic:={args.image_topic.removesuffix("/compressed")}')
    if args.marker_size is not None:
        command.append(f'marker_size:={args.marker_size}')
    v1 = [sys.executable, '-u', str(Path(__file__).with_name('run_robot.py')),
          *mission_args, '--nav2', *mission_backend, '--marker-slowdown', '--output-dir', str(folder / 'mission')]
    env = live_ros_environment(checkout)
    if not args.execute:
        env['CAMERA_JPEG_QUALITY'] = '0'

    from bringup_config import prepare_bringup
    overlay = folder / 'bringup_overlay'
    share = prepare_bringup(
        checkout / 'host_ws/ros2_ws/src/team7_bringup', overlay,
        map_frame=args.map_frame, map_topic=args.map_topic, base_frame=args.base_frame,
        compressed_camera=args.image_topic.endswith('/compressed'),
        camera_info_topic=args.camera_info_topic,
        rust_backend=rust_backend,
    )
    if args.execute:
        v1 += ['--interior-explorer', str(installed_node(checkout, 'explorer')),
               '--interior-params', str(share / 'config/team7.yaml'),
               '--interior-xy-tree', 'xy_only' if rust_backend else str(share / 'config/navigate_forward_xy.xml')]
        v1 = sourced_command(install, v1)
    # Source the original install before prepending the generated package share.
    # Check precedence after a second source, as run_demo.sh sources it again.
    bootstrap = """
source "$1"
export AMENT_PREFIX_PATH="$2${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
source "$1"
if [[ $(ros2 pkg prefix --share team7_bringup) != "$3" ]]; then
    echo 'Could not load the generated team7_bringup configuration.' >&2
    exit 2
fi
shift 3
exec "$@"
"""
    command = ['bash', '-ec', bootstrap, 'team7-bringup', str(install), str(overlay), str(share), *command]
    stack = mission = viewer_process = None
    log_threads = []
    try:
        print(f'Run outputs: {folder}', flush=True)
        print(f'V1 backend: {", ".join(launch_backend)}', flush=True)
        print(f'V1 ROS environment: ROS_DOMAIN_ID={env["ROS_DOMAIN_ID"]} '
              f'RMW_IMPLEMENTATION={env["RMW_IMPLEMENTATION"]}', flush=True)
        if show_map and viewer is None:
            print('Opening RViz with the V1 map configuration.', flush=True)
        stack, stack_log = start_logged(processes, command, checkout, folder / 'stack.log', env)
        log_threads.append(stack_log)
        # run_demo.sh opens console.log in the launch pipeline after preparation.
        # Live preparation can spend up to 60 seconds waiting for the robot to undock.
        deadline = time.monotonic() + (180 if prepare else 120)
        while not (stack_output / 'console.log').is_file():
            processes.check()
            if stack.poll() is not None:
                print(f'rust_base demo failed before launch (status {stack.returncode})', file=sys.stderr)
                return 1
            if time.monotonic() >= deadline:
                print('Timed out waiting for rust_base to start its ROS launch', file=sys.stderr)
                return 1
            time.sleep(.2)
        if stack.poll() is not None:
            print(f'rust_base demo stopped with status {stack.returncode}', file=sys.stderr)
            return 1
        if viewer is not None:
            print(f'Opening team7_viz from {viewer}', flush=True)
            viewer_env = dict(env, XDG_CONFIG_HOME=str(folder / 'viewer_config'))
            viewer_command = sourced_command(install, [str(viewer), '--profile', VIEWER_PROFILE,
                                                       '--output-dir', str(folder / 'mission')])
            try:
                viewer_process, viewer_log = start_logged(processes, viewer_command, checkout,
                                                          folder / 'team7_viz.log', viewer_env)
                log_threads.append(viewer_log)
            except OSError as exc:
                print(f'Could not start team7_viz: {exc}', file=sys.stderr, flush=True)
                fallback_log = start_rviz_fallback(processes, install, share, folder, env)
                if fallback_log is not None:
                    log_threads.append(fallback_log)
        mission, mission_log = start_logged(processes, v1, ROOT, mission_log_path, env)
        log_threads.append(mission_log)
        while mission.poll() is None:
            processes.check()
            if stack.poll() is not None:
                print(f'rust_base demo stopped with status {stack.returncode}', file=sys.stderr)
                return 1
            if viewer_process is not None and viewer_process.poll() is not None:
                if viewer_process.returncode != 0:
                    fallback_log = start_rviz_fallback(processes, install, share, folder, env)
                    if fallback_log is not None:
                        log_threads.append(fallback_log)
                viewer_process = None
            time.sleep(.2)
        return mission.returncode
    finally:
        processes.close(mission_pid=mission.pid if mission is not None else None)
        for thread in log_threads:
            thread.join(timeout=2)
        save_desktop_logs(mission_log_path, recorder_log_path)
        if record and not processes.remaining:
            summarize_recording(demo, stack_output, env)
            archive_recording(folder, stack_output)
        if mission is not None:
            print(f'V1 exited with status {mission.returncode}. Mission log: {mission_log_path}', flush=True)
        print(f'Stack log: {folder / "stack.log"}', flush=True)


if __name__ == '__main__':
    raise SystemExit(main())
