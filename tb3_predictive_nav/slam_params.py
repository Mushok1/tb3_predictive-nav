"""Derive a 'no preloaded map' (live Cartographer SLAM) variant of a Nav2 params file.

Changes applied to a copy of the source YAML (the original is never modified):
  * global costmap: add a live LiDAR `obstacle_layer` (copied from the local costmap) after the
    static layer, so newly placed / moved obstacles are planned around immediately instead of
    waiting for Cartographer to rewrite /map;
  * global costmap: keep track_unknown_space and let the planner go through unknown space
    (the map grows while the robot drives);
  * map_server / amcl sections are left in place but are not launched in SLAM mode.
"""

import copy
import os
import tempfile

import yaml

DEFAULT_OBSTACLE_LAYER = {
    'plugin': 'nav2_costmap_2d::ObstacleLayer',
    'enabled': True,
    'observation_sources': 'scan',
    'scan': {
        'topic': '/scan',
        'max_obstacle_height': 2.0,
        'clearing': True,
        'marking': True,
        'data_type': 'LaserScan',
        'raytrace_max_range': 3.5,
        'raytrace_min_range': 0.12,
        'obstacle_max_range': 3.0,
        'obstacle_min_range': 0.12,
    },
}


def make_slam_params(src_path: str) -> str:
    with open(src_path, 'r') as f:
        data = yaml.safe_load(f)

    gc = data['global_costmap']['global_costmap']['ros__parameters']
    try:
        local_obs = data['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']
        obstacle_layer = copy.deepcopy(local_obs)
    except KeyError:
        obstacle_layer = copy.deepcopy(DEFAULT_OBSTACLE_LAYER)

    plugins = list(gc.get('plugins', ['static_layer', 'inflation_layer']))
    if 'obstacle_layer' not in plugins:
        idx = plugins.index('static_layer') + 1 if 'static_layer' in plugins else 0
        plugins.insert(idx, 'obstacle_layer')
    gc['plugins'] = plugins
    gc['obstacle_layer'] = obstacle_layer
    gc['track_unknown_space'] = True

    planner = data.get('planner_server', {}).get('ros__parameters', {})
    for name in planner.get('planner_plugins', []):
        if isinstance(planner.get(name), dict):
            planner[name]['allow_unknown'] = True

    # Cartographer stamps map->odom with the (5 Hz) scan time and can lag 0.1-0.5 s under load.
    # With the default 0.3 s, MPPI aborted goals with "Unable to transform robot pose into global
    # plan's frame" (17 Dec 2026 real runs: up to 58/70 goals). Wait up to 1 s for the transform.
    tf_tol = 1.0
    try:
        data['controller_server']['ros__parameters']['FollowPath']['transform_tolerance'] = tf_tol
    except KeyError:
        pass
    for name in ('local_costmap', 'global_costmap'):
        try:
            data[name][name]['ros__parameters']['transform_tolerance'] = tf_tol
        except KeyError:
            pass

    out_dir = os.path.join(tempfile.gettempdir(), 'tb3_predictive_nav')
    os.makedirs(out_dir, exist_ok=True)
    base = os.path.splitext(os.path.basename(src_path))[0]
    out_path = os.path.join(out_dir, f'{base}_slam.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return out_path
