import sys
from pathlib import Path

import yaml


def main():
    defaults, output = map(Path, sys.argv[1:])
    params = yaml.safe_load(defaults.read_text())
    joystick_file = Path(__file__).resolve().parents[2] / 'config/week8_joystick.yaml'
    joystick = yaml.safe_load(joystick_file.read_text())['/joystick_teleop']['ros__parameters']
    forward = min(abs(joystick['linear_scale']), 0.25)
    turn = min(abs(joystick['angular_scale']), 0.8)

    # Use the lab robot radius for planning and collision checks
    for name in ('global_costmap', 'local_costmap'):
        costmap = params[name][name]['ros__parameters']
        costmap.pop('footprint', None)
        costmap.update(robot_radius=0.35, transform_tolerance=0.6)

    # The Velodyne supplies a single scan plane at the sensor height
    local = params['local_costmap']['local_costmap']['ros__parameters']
    voxel = local.pop('voxel_layer')
    local['plugins'][local['plugins'].index('voxel_layer')] = 'obstacle_layer'
    local['obstacle_layer'] = {
        'plugin': 'nav2_costmap_2d::ObstacleLayer',
        'observation_sources': 'scan',
        'scan': voxel['scan'],
    }

    # The motor interface consumes Twist on the collision monitor output
    for name in ('controller_server', 'behavior_server', 'bt_navigator',
                 'velocity_smoother', 'collision_monitor', 'docking_server'):
        params[name]['ros__parameters']['enable_stamped_cmd_vel'] = False
    params['collision_monitor']['ros__parameters'].update(
        base_frame_id='base_link', transform_tolerance=0.8
    )
    smoother = params['velocity_smoother']['ros__parameters']
    smoother.update(max_velocity=[forward, 0.0, turn], min_velocity=[-forward, 0.0, -turn])

    # Keep the controller within the robot speed and processing limits
    controller = params['controller_server']['ros__parameters']
    controller['controller_frequency'] = 10.0
    controller['general_goal_checker'].update(xy_goal_tolerance=0.2, yaw_goal_tolerance=0.5)
    controller['FollowPath'].update(vx_max=forward, vx_min=-forward, wz_max=turn,
                                    batch_size=500, visualize=False, model_dt=0.1, time_steps=28)
    controller['progress_checker']['required_movement_radius'] = 0.01
    output.write_text(yaml.safe_dump(params, sort_keys=False))


if __name__ == '__main__':
    main()
