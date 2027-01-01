# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

import atexit
import os
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('sentry_localization')
    slam_params_file = os.path.join(pkg_share, 'config', 'slam.yaml')
    ekf_params_file = os.path.join(pkg_share, 'config', 'ekf.yaml')
    ekf_late_scan_params_file = os.path.join(pkg_share, 'config', 'ekf_late_scan.yaml')
    rf2o_params_file = os.path.join(pkg_share, 'config', 'rf2o.yaml')
    amcl_params_file = os.path.join(pkg_share, 'config', 'amcl.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description="Forwarded from thornbots_pkg/auto.launch.py's "
        'real_hardware-derived value.'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_names = ['red_start_x', 'red_start_y', 'blue_start_x', 'blue_start_y']
    start_parameters = {name: ParameterValue(LaunchConfiguration(name), value_type=float)
                        for name in start_names}
    start_arguments = [item for name in start_names
                       for item in ['--' + name.replace('_', '-'), LaunchConfiguration(name)]]

    odom_frame_arg = DeclareLaunchArgument(
        'odom_frame', default_value='nav_odom',
        description='Frame slam_toolbox/amcl/ekf_node treat as their '
        'navigation reference, with axes aligned to raw odom.'
    )

    load_map_arg = DeclareLaunchArgument(
        'load_map', default_value='true',
        description="Deserialize map_file's saved pose graph at startup and "
        'continue from it instead of starting blank. Only '
        'affects localization_mode:=slam/mapping (and only '
        'actually works for those modes against a map_file '
        'that has a .posegraph/.data, see map_file '
        'below -- none ships); amcl always loads '
        "map_file's .yaml regardless, and localization_mode:=none "
        'runs no map node at all.'
    )
    map_file_arg = DeclareLaunchArgument(
        'map_file', default_value=os.path.join(pkg_share, 'map', 'clean_map'),
        description='Path (no extension) to the map to use: slam_toolbox '
        'reads <map_file>.posegraph/.data (see '
        'slam_toolbox/srv/SerializePoseGraph), amcl reads '
        '<map_file>.yaml (see nav2_map_server). Same basename, '
        'both refer to the same saved map. Default is '
        'clean_map, in the field frame -- it only has a .yaml/.pgm '
        '(map_server-ready, so localization_mode:=amcl works '
        'against it out of the box). No map here has a '
        '.posegraph/.data, so localization_mode:=slam/mapping with '
        'load_map:=true fails to deserialize until you pass the '
        'map_file of one a mapping run saved (autosave_map).'
    )

    autosave_map_arg = DeclareLaunchArgument(
        'autosave_map', default_value='false',
        description='mapping only: map_autosaver saves the map every '
        'map_save_period_s into map_save_dir/<boot time>/.'
    )
    map_save_dir_arg = DeclareLaunchArgument(
        'map_save_dir', default_value='/workspaces/isaac_ros-dev/maps',
        description='Where map_autosaver writes; the bind-mounted workspace '
        'outlives the container.'
    )
    map_save_period_s_arg = DeclareLaunchArgument(
        'map_save_period_s', default_value='30.0',
        description='Seconds between map_autosaver saves.'
    )

    localization_mode_arg = DeclareLaunchArgument(
        'localization_mode', default_value='amcl',
        choices=['slam', 'mapping', 'amcl', 'none'],
        description='Selects who owns map->nav_odom -- the README section '
        '"Run and test" lists what each of slam/mapping/amcl/none '
        'launches. Independent of use_rf2o, which '
        'estimates the nav_odom->root navigation pose.'
    )
    use_rf2o_arg = DeclareLaunchArgument(
        'use_rf2o', default_value='true',
        description='Whether rf2o informs the nav_odom->root navigation pose '
        '(rf2o_laser_odometry_node, fused by ekf_node) instead of '
        'adding the team offset to raw /odom. Independent of localization_mode -- '
        'layers on top of slam/mapping/amcl/none.'
    )
    localization_mode = LaunchConfiguration('localization_mode')
    ekf_selected = PythonExpression(
        ["'", LaunchConfiguration('use_rf2o'), "' == 'true'"]
    )
    amcl_selected = PythonExpression(
        ["'", localization_mode, "' == 'amcl'"]
    )
    mapping_selected = PythonExpression(
        ["'", localization_mode, "' == 'mapping'"]
    )
    passthrough_selected = PythonExpression(
        ["'", LaunchConfiguration('use_rf2o'), "' != 'true'"]
    )
    slam_toolbox_no_map_selected = PythonExpression(
        ["'", localization_mode, "' == 'mapping' and '",
         LaunchConfiguration('load_map'), "' == 'false'"]
    )
    map_selected = PythonExpression(
        ["'", localization_mode, "' != 'none'"]
    )
    backend_pose_topic = PythonExpression(
        ["'/amcl_pose' if '", localization_mode, "' == 'amcl' else '/pose'"]
    )
    slam_toolbox_mode_param = PythonExpression(
        ["'mapping' if '", localization_mode, "' == 'mapping' "
         "else 'localization'"]
    )
    map_yaml_file = PythonExpression(
        ["'", LaunchConfiguration('map_file'), "' + '.yaml'"]
    )

    # LOCALHOST would add the shared-memory transport back.
    no_shm_env = {
        'FASTRTPS_DEFAULT_PROFILES_FILE': PythonExpression([
            "'", os.path.join(pkg_share, 'config', 'fastdds_no_shm'), "' + ('' if '",
            LaunchConfiguration('remote_dds', default=EnvironmentVariable(
                'THORNBOTS_REMOTE_DDS', default_value='false')),
            "'.lower() in ('1', 'true') else '_local') + '.xml'"]),
        'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SYSTEM_DEFAULT',
    }

    hardware = PythonExpression(["'", use_sim_time, "'.lower() != 'true'"])
    respawn = {'respawn': hardware, 'respawn_delay': 2.0, 'respawn_max_retries': 100}

    run_directory = tempfile.mkdtemp(prefix='sentry_localization_')
    atexit.register(shutil.rmtree, run_directory, ignore_errors=True)
    run_argument = ['--run-directory=', PythonExpression(
        ["'' if '", use_sim_time, f"'.lower() == 'true' else '{run_directory}'"])]

    passthrough_odom_node = Node(
        package='sentry_localization',
        executable='passthrough_odom_publisher',
        name='passthrough_odom_publisher',
        output='screen',
        condition=IfCondition(passthrough_selected),
        parameters=[{**start_parameters, 'use_sim_time': use_sim_time,
                     'navigation_frame': LaunchConfiguration('odom_frame'),
                     'require_team': ParameterValue(
                         LaunchConfiguration('seed_require_team'), value_type=bool),
                     'explicit_team': ParameterValue(
                         LaunchConfiguration('seed_explicit_team'), value_type=str)}],
        additional_env=no_shm_env,
        **respawn,
    )

    def scan_navigation(selected, **late_scan):
        return Node(
            package='sentry_localization', executable='passthrough_odom_publisher',
            name='scan_navigation_publisher', output='screen',
            condition=IfCondition(PythonExpression([ekf_selected, ' and ', selected])),
            parameters=[{**start_parameters, 'use_sim_time': use_sim_time,
                         'navigation_frame': LaunchConfiguration('odom_frame'),
                         'require_team': ParameterValue(
                             LaunchConfiguration('seed_require_team'), value_type=bool),
                         'explicit_team': ParameterValue(
                             LaunchConfiguration('seed_explicit_team'), value_type=str),
                         'continue_navigation': ParameterValue(hardware, value_type=bool),
                         **late_scan}],
            remappings=[('/odom', LaunchConfiguration('scan_navigation_odom_topic')),
                        ('/localization/odom', '/localization/scan_odom'),
                        ('/localization/anchor_odom', '/localization/odom')],
            additional_env=no_shm_env,
            **respawn,
        )

    late_scan_offset = LaunchConfiguration('scan_pose_time_offset_s')
    scan_navigation_node = scan_navigation(
        PythonExpression(["not '", late_scan_offset, "'.strip()"]))
    late_scan_navigation_node = scan_navigation(
        PythonExpression(["bool('", late_scan_offset, "'.strip())"]),
        stamp_offset_s=ParameterValue(late_scan_offset, value_type=float))

    ekf_input_node = Node(
        package='sentry_localization',
        executable='ekf_input_publisher',
        name='ekf_input_publisher',
        output='screen',
        condition=IfCondition(ekf_selected),
        parameters=[{'use_sim_time': use_sim_time,
                     'navigation_frame': LaunchConfiguration('odom_frame')}],
        additional_env=no_shm_env,
        **respawn,
    )

    def make_ekf(context):
        arguments = [*start_arguments, '--seed-use-sim-time', use_sim_time, run_argument,
                     '--known-team', context.launch_configurations.get('seed_known_team', 'none')]
        if context.launch_configurations['seed_require_team'].lower() == 'true':
            arguments.append('--require-team')
        elif context.launch_configurations.get('seed_explicit_team', ''):
            arguments.extend(['--team', context.launch_configurations['seed_explicit_team']])
        # A node-specific file: ekf.yaml's own entry outranks a wildcard (`/**`) override.
        override_files = []
        late_scan = context.launch_configurations.get('scan_pose_time_offset_s', '').strip()
        if late_scan:
            if not abs(float(late_scan)) <= 0.2:  # NaN too
                raise RuntimeError(
                    f'scan_pose_time_offset_s:={late_scan} is not within 0.2 s of zero')
            override_files.append(ekf_late_scan_params_file)
        overrides = {}
        if context.launch_configurations.get('ekf_frequency_hz', ''):
            overrides['frequency'] = float(context.launch_configurations['ekf_frequency_hz'])
        if context.launch_configurations.get('ekf_deterministic_order', '').lower() == 'true':
            overrides['deterministic_measurement_order'] = True
            overrides['publish_queued_stamps'] = True
        if overrides:
            with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as handle:
                handle.write('ekf_filter_node:\n  ros__parameters:\n')
                for key, value in overrides.items():
                    text = str(value).lower() if isinstance(value, bool) else repr(value)
                    handle.write(f'    {key}: {text}\n')
            atexit.register(os.unlink, handle.name)
            override_files.append(handle.name)
        node = Node(
            package='sentry_localization', executable='seeded_ekf',
            arguments=arguments,
            name='ekf_filter_node',
            output='screen',
            condition=IfCondition(ekf_selected),
            remappings=[('odometry/filtered', '/localization/odom')],
            parameters=[
                ekf_params_file,
                {
                    'use_sim_time': use_sim_time,
                    'odom_frame': LaunchConfiguration('odom_frame'),
                    'base_link_frame': 'root',
                    'world_frame': LaunchConfiguration('odom_frame'),
                    'publish_tf': False,
                },
                *override_files,
            ],
            additional_env=no_shm_env,
            **respawn,
        )
        if context.launch_configurations.get('use_sim_time', '').lower() != 'true':
            return [node]
        shutdown = RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(reason='EKF process exited'))]))
        return [shutdown, node]

    ekf_node = OpaqueFunction(function=make_ekf)

    scan_odom_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        condition=IfCondition(ekf_selected),
        parameters=[rf2o_params_file, {
            'laser_scan_topic': '/scan',
            'odom_topic': '/scan_odom',
            'publish_tf': False,
            'base_frame_id': 'root',
            'odom_frame_id': LaunchConfiguration('odom_frame'),
            'init_pose_from_topic': '/odom',
            'fixed_heading': True,
            'odom_prior_topic': '/odom',
            'use_sim_time': use_sim_time,
            'extrinsic_lookahead_s': ParameterValue(PythonExpression(
                ["float('", LaunchConfiguration('rf2o_extrinsic_lookahead_s'), "' or 0.0)"]),
                value_type=float),
        }],
        additional_env=no_shm_env,
        **respawn,
    )

    map_pose_node = Node(
        package='sentry_localization',
        executable='map_pose_publisher',
        name='map_pose_publisher',
        output='screen',
        condition=IfCondition(map_selected),
        parameters=[{
            'use_sim_time': use_sim_time,
            'backend_pose_topic': backend_pose_topic,
            'backend_frame': PythonExpression([
                "'lidar' if '", localization_mode, "' in ('slam', 'mapping') else ''"]),
            'nomotion_update_service': PythonExpression([
                "'/request_nomotion_update' if '", localization_mode, "' == 'amcl' else ''"]),
            'correction_topic': PythonExpression([
                "'/localization/map_correction' if '", localization_mode, "' == 'amcl' and '",
                use_sim_time, "'.lower() != 'true' else ''"]),
        }],
        additional_env=no_shm_env,
        **respawn,
    )

    map_autosaver_node = Node(
        package='sentry_localization',
        executable='map_autosaver',
        name='map_autosaver',
        output='screen',
        condition=IfCondition(PythonExpression(
            ["'", localization_mode, "' == 'mapping'"])),
        parameters=[{
            'use_sim_time': use_sim_time,
            'periodic_enabled': ParameterValue(
                LaunchConfiguration('autosave_map'), value_type=bool),
            'save_dir': LaunchConfiguration('map_save_dir'),
            'period_s': ParameterValue(
                LaunchConfiguration('map_save_period_s'), value_type=float),
        }],
    )

    amcl_container = Node(
        package='sentry_localization', executable='seeded_ekf',
        name='localization_container',
        arguments=[*start_arguments, '--seed-use-sim-time', use_sim_time, run_argument,
                   '--backend', 'amcl'],
        output='screen',
        condition=IfCondition(amcl_selected),
        additional_env=no_shm_env,
        **{**respawn, 'respawn': PythonExpression([
            "'", use_sim_time, "'.lower() != 'true' and ", ekf_selected])},
        parameters=[amcl_params_file, {
            'use_sim_time': use_sim_time,
            'yaml_filename': map_yaml_file,
            'odom_frame_id': LaunchConfiguration('odom_frame'),
            'base_frame_id': 'root',
            'global_frame_id': 'map',
            'scan_topic': '/scan',
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }])

    def slam_container(condition, load_map, mapping=False):
        params = {
            'use_sim_time': use_sim_time,
            'odom_frame': LaunchConfiguration('odom_frame'),
            'mode': slam_toolbox_mode_param,
            'use_map_saver': ParameterValue(mapping_selected, value_type=bool),
            'zero_origin_mapping': mapping and not load_map,
            'use_lifecycle_manager': True,
            'autostart': True,
            'node_names': ['slam_toolbox'],
        }
        if load_map:
            params.update({
                'map_file_name': LaunchConfiguration('map_file'),
                'map_start_pose': [0.0, 0.0, 0.0],
            })
            if not mapping:
                params['start_pose_frame'] = 'root'
        return Node(
            package='sentry_localization',
            executable='localization_backend' if mapping else 'seeded_ekf',
            name='slam_container',
            arguments=['slam'] if mapping else [
                *start_arguments, '--seed-use-sim-time', use_sim_time, '--backend', 'slam'],
            output='screen',
            condition=IfCondition(condition), parameters=[slam_params_file, params])

    slam_with_map_container = slam_container(PythonExpression([
        "'", localization_mode, "' == 'slam' and '",
        LaunchConfiguration('load_map'), "' == 'true'"]), True)
    mapping_with_map_container = slam_container(PythonExpression([
        "'", localization_mode, "' == 'mapping' and '",
        LaunchConfiguration('load_map'), "' == 'true'"]), True, mapping=True)
    slam_no_map_container = slam_container(slam_toolbox_no_map_selected, False, mapping=True)

    return LaunchDescription([
        *[DeclareLaunchArgument(name, description='Field start metres; from auto.launch.py')
          for name in start_names],
        DeclareLaunchArgument('seed_from_raw_odom', default_value='true',
                              description='Compatibility argument; navigation always seeds '
                              'from fresh raw /odom.'),
        DeclareLaunchArgument('seed_require_team', default_value='true', choices=['true', 'false'],
                              description='Wait for actual referee team and raw /odom near '
                              'zero, then add team start. False allows room navigation. '
                              'AMCL and saved-map SLAM still require actual referee.'),
        DeclareLaunchArgument('seed_explicit_team', default_value='', choices=['', 'red', 'blue'],
                              description='Practice navigation team only when seed_require_team '
                              'is false; never bypasses map localization referee gate.'),
        DeclareLaunchArgument('scan_navigation_odom_topic', default_value='/scan_odom',
                              description='rf2o odometry the navigation adapter reads; a '
                                          'lockstep simulation inserts a gate'),
        DeclareLaunchArgument('scan_pose_time_offset_s', default_value='',
                              description='Empty (default): the late-scan fix is off. A number '
                                          'turns on both halves: the EKF replays late rf2o '
                                          'positions, stamped this many seconds after their '
                                          "scan stamp. Use scan_timing_test's result for the "
                                          'lidar stamp mode in use'),
        DeclareLaunchArgument('rf2o_extrinsic_lookahead_s', default_value='',
                              description='Simulation only: rf2o waits for TF this far past '
                                          'each scan stamp (empty keeps 0), so a lockstep '
                                          'lookup never depends on message timing'),
        DeclareLaunchArgument('ekf_frequency_hz', default_value='',
                              description='Simulation only: replaces config/ekf.yaml '
                                          'frequency (empty keeps it); a lockstep '
                                          'simulation uses a whole-millisecond period'),
        DeclareLaunchArgument('ekf_deterministic_order', default_value='',
                              description='Simulation only: "true" sets the Thornbots '
                                          'robot_localization fork options '
                                          'deterministic_measurement_order and '
                                          'publish_queued_stamps, so equal-stamp measurements '
                                          'do not depend on callback order and a lockstep '
                                          'simulation can wait for the EKF to hold a stamp'),
        DeclareLaunchArgument('seed_known_team', default_value='none',
                              choices=['none', 'red', 'blue'],
                              description='Simulation only: start the EKF at once from this '
                              "team's start instead of waiting for referee and /odom data, so "
                              'its timer phase is not set by data latency. The map backend '
                              'keeps its referee gate.'),
        *[DeclareLaunchArgument(name, default_value='0.0',
                                description='Deprecated; initialization uses raw /odom and team.')
          for name in ['initial_x', 'initial_y', 'amcl_initial_x', 'amcl_initial_y',
                       'amcl_initial_yaw']],
        use_sim_time_arg,
        odom_frame_arg, load_map_arg, map_file_arg, localization_mode_arg,
        use_rf2o_arg, autosave_map_arg, map_save_dir_arg, map_save_period_s_arg,
        passthrough_odom_node, ekf_input_node, ekf_node,
        scan_odom_node, scan_navigation_node, late_scan_navigation_node,
        map_pose_node, map_autosaver_node,
        slam_with_map_container, mapping_with_map_container, slam_no_map_container, amcl_container,
    ])
