"""Per-run rust_base config for V1's RViz markers and detection speed limit."""
import math
import shutil
import xml.etree.ElementTree as ET

import yaml

from contact_map import CONTACT_MAP_TOPIC
from visualization import MARKER_TOPIC
from nav2_motion import RustBaseMotion


def prepare_bringup(source, prefix, *, map_frame, map_topic, base_frame='base_link',
                    compressed_camera=True, camera_info_topic='/oakd/rgb/preview/camera_info',
                    rust_backend=False, contact_map=False, farthest=False):
    package = 'team7_bringup'
    share = prefix / 'share' / package
    shutil.copytree(source, share)
    config = share / 'config/team7.yaml'
    params = yaml.safe_load(config.read_text())
    params['marker_mapper']['ros__parameters']['slow_on_tentative'] = False
    params['explorer']['ros__parameters']['approach_markers'] = False
    detector = params['aruco_detector']['ros__parameters']
    detector.update(image_transport='compressed' if compressed_camera else 'raw',
                    camera_info_topic=camera_info_topic)
    guard = params['velocity_guard']['ros__parameters']
    max_forward = guard['max_forward']
    max_turn = min(guard['max_turn'], .42 if farthest else .35)
    guard['max_turn'] = max_turn
    if rust_backend:
        navigator = params['navigator']['ros__parameters']
        # A heading-only goal uses the current XY. Reject a blocked endpoint so
        # the planner cannot snap that goal to a different position.
        navigator.update(vx_min=0., vx_max=max_forward, wz_max=max_turn, goal_tolerance=0.,
                         goal_tolerance_yaw=RustBaseMotion.yaw_tolerance)
        if contact_map:
            navigator['map_topic'] = CONTACT_MAP_TOPIC
        if farthest:
            navigator['allow_unknown'] = False
    config.write_text(yaml.safe_dump(params, sort_keys=False))

    slam_path = share / 'config/slam.yaml'
    slam = yaml.safe_load(slam_path.read_text())
    # A bootstrap scan may change heading before it can change position.
    slam['slam_toolbox']['ros__parameters']['check_min_dist_and_heading_precisely'] = True
    slam_path.write_text(yaml.safe_dump(slam, sort_keys=False))

    # The Rust navigator accepts the sentinel "xy_only". Give Nav2 equivalent
    # behavior using a dedicated goal checker and the same forward-only tree.
    nav_path = share / 'config/nav2.yaml'
    nav = yaml.safe_load(nav_path.read_text())
    if contact_map and not rust_backend:
        for name in ('local_costmap', 'global_costmap'):
            nav[name][name]['ros__parameters']['static_layer']['map_topic'] = CONTACT_MAP_TOPIC
    controller = nav['controller_server']['ros__parameters']
    controller['FollowPath'].update(desired_linear_vel=max_forward,
                                    rotate_to_heading_angular_vel=min(max_turn, .35))
    controller['goal_checker_plugins'].append('position_only_checker')
    controller['position_only_checker'] = dict(controller['general_goal_checker'], yaw_goal_tolerance=math.pi)
    behavior = nav['behavior_server']['ros__parameters']
    behavior['max_rotational_vel'] = max_turn
    behavior['min_rotational_vel'] = min(behavior['min_rotational_vel'], max_turn)
    smoother = nav['velocity_smoother']['ros__parameters']
    smoother.update(max_velocity=[max_forward, 0., max_turn], min_velocity=[0., 0., -max_turn])
    if not rust_backend:
        # A short carrot at low speed amplifies lateral map corrections. Track
        # ordinary heading errors on an arc and slow down before tighter turns.
        controller['FollowPath'].update(min_lookahead_dist=.50, lookahead_time=2.,
                                        rotate_to_heading_min_angle=.85, max_angular_accel=.5,
                                        regulated_linear_scaling_min_radius=1.)
        smoother['max_accel'] = [.24, 0., .5]
        smoother['max_decel'][2] = -.5
        if farthest:
            for name in ('local_costmap', 'global_costmap'):
                nav[name][name]['ros__parameters']['inflation_layer']['inflation_radius'] = .30
            controller['FollowPath']['cost_scaling_dist'] = .27
    nav_path.write_text(yaml.safe_dump(nav, sort_keys=False))
    forward = share / 'config/navigate_forward.xml'
    tree = ET.parse(forward)
    nodes = tree.findall('.//FollowPath')
    for node in nodes:
        node.set('goal_checker_id', 'general_goal_checker')
    tree.write(forward, encoding='unicode')
    for node in nodes:
        node.set('goal_checker_id', 'position_only_checker')
    tree.write(share / 'config/navigate_forward_xy.xml', encoding='unicode')

    for path in (share / 'rviz').glob('*.rviz'):
        view = yaml.safe_load(path.read_text())
        manager = view['Visualization Manager']
        manager['Global Options']['Fixed Frame'] = map_frame
        current_view = manager.get('Views', {}).get('Current', {})
        if current_view.get('Class') == 'rviz_default_plugins/TopDownOrtho':
            current_view.update({'Target Frame': base_frame, 'X': 0, 'Y': 0})
        for display in manager['Displays']:
            topic = display.get('Topic', {})
            if topic.get('Value') == '/map':
                topic['Value'] = map_topic
            if topic.get('Value') == '/team7/targets':
                display['Name'] = 'V1 ArUco Targets'
                topic['Value'] = MARKER_TOPIC
                topic['Durability Policy'] = 'Transient Local'
            if topic.get('Value') in ('/aruco_tracker/debug', '/team7/aruco/debug'):
                display['Enabled'] = False
                display['Value'] = False
        path.write_text(yaml.safe_dump(view, sort_keys=False))

    index = prefix / 'share/ament_index/resource_index/packages' / package
    index.parent.mkdir(parents=True)
    index.touch()
    return share
