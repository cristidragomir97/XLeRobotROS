"""Bring up XLeRobot simulation, odometry and optional SLAM and navigation."""
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
import yaml
from xlerobot_sim.world import default_assets
from xlerobot_sim.control_setup import controller_file, control_description
from xlerobot_sim.joints import description_path
from xlerobot_sim.mapping_scan import SCAN_FRAME, SCAN_HEIGHT, SCAN_TOPIC


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    share = Path(get_package_share_directory('xlerobot_sim'))
    description = description_path()
    mode, odometry, slam = value('mode'), value('odometry'), value('slam')
    drive_model = value('drive_model')
    mapping_scan = mode != 'none' and slam == 'rtabmap'
    toolbox = mode != 'none' and slam == 'toolbox'
    publish_mapping_grid = mapping_scan or toolbox
    # Distinguish maps generated with different drivetrain and odometry models.
    # Existing databases can still be selected explicitly.
    world = value('world')
    # The closed entrance changes observed occupancy for the apartment.
    scene = 'apartment_closed' if world == 'apartment' else world
    database = value('database') or str(Path(value('map_dir')) / f"{scene}_{drive_model}_{odometry}_scan.db")
    if drive_model not in ('planar', 'contact'):
        raise ValueError('drive_model must be planar or contact')
    if mode not in ('mapping', 'localization', 'none'):
        raise ValueError('mode must be mapping, localization, or none')
    if odometry not in ('wheel', 'rgbd', 'ground_truth'):
        raise ValueError('odometry must be wheel, rgbd or ground_truth')
    if drive_model == 'planar' and odometry != 'ground_truth':
        raise ValueError('planar drive requires ground_truth odometry; select contact for wheel or rgbd')
    if slam not in ('toolbox', 'rtabmap', 'none'):
        raise ValueError('slam must be toolbox, rtabmap, or none')
    if mode != 'none' and slam == 'toolbox' and odometry != 'ground_truth':
        raise ValueError('slam_toolbox requires ground_truth odometry in this stack')
    if mode == 'localization' and slam == 'rtabmap' and not Path(database).is_file():
        raise ValueError('Localization requires an existing RTAB-Map database from a mapping run')
    if mode == 'localization' and slam == 'toolbox' and not value('map_file'):
        raise ValueError('slam_toolbox localization requires map_file')
    if value('nav') == 'true' and mode == 'none':
        raise ValueError('Navigation needs mapping or localization')
    # Discard only transient I/O from the previous session; preserve maps and assets.
    runtime = Path(value('runtime'))
    io_runtime = Path(value('io_runtime'))
    runtime.mkdir(parents=True, exist_ok=True)
    io_runtime.mkdir(parents=True, exist_ok=True)
    for filename in ('viewer.npz', 'scene.mjb', 'model.json'):
        (runtime / filename).unlink(missing_ok=True)
    for filename in ('control.bin', 'physics.npz', 'state.npz'):
        (io_runtime / filename).unlink(missing_ok=True)
        if io_runtime != runtime:
            (runtime / filename).unlink(missing_ok=True)  # remove pre-tmpfs artifacts
    camera_remaps = [('rgb/image', '/camera/mapping/image_raw'),
                     ('rgb/camera_info', '/camera/mapping/camera_info'),
                     ('depth/image', '/camera/depth_filtered/image_raw'),
                     ('imu', '/imu/data')]
    rgbd_params = {'use_sim_time': True, 'frame_id': 'base_footprint',
                   'odom_frame_id': 'visual_odom', 'approx_sync': False,
                   'qos': 1, 'qos_camera_info': 1, 'qos_imu': 2,
                   'wait_imu_to_init': True, 'publish_tf': False,
                   'Reg/Force3DoF': 'true', 'Vis/MinInliers': '15',
                   'publish_null_when_lost': False,
                   'Odom/Strategy': '0', 'Odom/ResetCountdown': '10'}
    simulator = Node(package='xlerobot_sim', executable='sim', output='screen', parameters=[{
        'upstream': value('upstream'), 'runtime': value('runtime'),
        'io_runtime': value('io_runtime'), 'world': value('world'),
        'world_assets': value('world_assets'), 'headless': value('headless') == 'true',
        'camera_rate': float(value('camera_rate')), 'use_sim_time': True,
        'drive_model': drive_model, 'ground_truth_tf': odometry == 'ground_truth'}])
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': control_description(description.read_text(), value('io_runtime')), 'use_sim_time': True}], output='screen'),
        simulator,
        RegisterEventHandler(OnProcessExit(target_action=simulator,
            on_exit=[EmitEvent(event=Shutdown(reason='MuJoCo simulator closed'))])),
    ]
    camera = Node(package='xlerobot_sim', executable='camera', output='screen',
                  parameters=[{'runtime': value('runtime'), 'io_runtime': value('io_runtime'), 'use_sim_time': True,
                               'width': 640, 'height': 480,
                               'depth_width': 320, 'depth_height': 240,
                               'mapping_scan': mapping_scan,
                               'rate': float(value('camera_rate'))}])
    actions += [TimerAction(period=2., actions=[camera]),
        RegisterEventHandler(OnProcessExit(target_action=camera,
            on_exit=[EmitEvent(event=Shutdown(reason='RGB-D camera exited'))]))]
    manager_env = {}
    if sys.platform == 'darwin':
        # robostack's rosidl *_generator_py dylibs are linked into the C++
        # controller manager's link interface but need Python symbols that a
        # non-Python process does not provide. Preload libpython for this node.
        libpython = Path(sys.prefix) / 'lib' / f'libpython{sys.version_info.major}.{sys.version_info.minor}.dylib'
        if libpython.is_file():
            manager_env['additional_env'] = {'DYLD_INSERT_LIBRARIES': str(libpython)}
    manager = Node(package='controller_manager', executable='ros2_control_node',
                   name='controller_manager', output='screen', parameters=[controller_file(wheel_tf=odometry == 'wheel',
                       odom_frame='odom' if odometry == 'wheel' else 'wheel_odom'),
                       {'use_sim_time': True}], **manager_env,
                   remappings=[('~/robot_description', '/robot_description')])
    spawner = Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=['joint_state_broadcaster', 'base_controller', 'left_arm_controller',
                              'right_arm_controller', 'head_controller', '--activate-as-group',
                              '--controller-manager-timeout', '60',
                              *(['--controller-ros-args=--remap /base_controller/odom:=/odom']
                                if odometry == 'wheel' else [])])
    actions += [manager, spawner,
        RegisterEventHandler(OnProcessExit(target_action=spawner,
            on_exit=lambda event, context: [EmitEvent(event=Shutdown(reason='Controller activation failed'))] if event.returncode else [])),
        RegisterEventHandler(OnProcessExit(target_action=manager,
            on_exit=[EmitEvent(event=Shutdown(reason='Controller manager exited'))])),
        Node(package='lekiwi_control', executable='twist_switch_node', output='screen',
             parameters=[{'use_sim_time': True, 'input_topic_default': '/cmd_vel',
                          'input_topic_default.stamped': False,
                          'input_topic_switched': '/cmd_vel_external',
                          'input_topic_switched.stamped': False,
                          'output_topic': '/base_controller/cmd_vel',
                          'output_topic.stamped': True, 'frame_id': 'base_footprint'}]),
    ]
    if odometry == 'rgbd':
        actions.append(Node(package='rtabmap_odom', executable='rgbd_odometry',
                            name='rgbd_odometry', parameters=[rgbd_params],
                            remappings=camera_remaps + [('odom', '/visual_odometry')], output='screen'))
        actions.append(Node(package='robot_localization', executable='ekf_node', name='odom_filter',
                            parameters=[str(share / 'config/odom_filter.yaml'), {'use_sim_time': True}],
                            remappings=[('odometry/filtered', '/odom')], output='screen'))
    if mapping_scan:
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
                            arguments=['--z', str(SCAN_HEIGHT), '--frame-id', 'base_footprint',
                                       '--child-frame-id', SCAN_FRAME]))
        params = {'use_sim_time': True, 'frame_id': 'base_footprint',
                  'map_frame_id': 'map', 'subscribe_depth': True, 'subscribe_scan': True,
                  'approx_sync': False,
                  # RGB, depth and scan share a timestamp. Interpolate odometry
                  # at that timestamp without coupling SLAM to visual diagnostics.
                  'odom_frame_id': 'odom',
                  'qos': 2, 'qos_odom': 2, 'qos_imu': 2,
                  'database_path': database,
                  'Reg/Force3DoF': 'true', 'Grid/Sensor': '2',
                  'Grid/RayTracing': 'true', 'Grid/Scan2dUnknownSpaceFilled': 'true',
                  'Grid/3D': 'false', 'Grid/RangeMax': '8.0',
                  'Grid/CellSize': '0.05', 'Grid/MaxGroundHeight': '0.1',
                  'Grid/MaxObstacleHeight': '2.0',
                  'GridGlobal/FootprintRadius': '0.0',
                  'Rtabmap/DetectionRate': '3.0',
                  'Mem/DepthCompressionFormat': '.png',
                  'Mem/IncrementalMemory': 'false' if mode == 'localization' else 'true',
                  'Mem/InitWMWithAllNodes': 'true' if mode == 'localization' else 'false'}
        grid_remaps = [('scan', SCAN_TOPIC), ('map', '/mapping/raw_grid'), ('grid_map', '/mapping/raw_grid')]
        actions.append(Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap',
                            parameters=[params], remappings=camera_remaps + grid_remaps,
                            output='screen'))
    if toolbox or (slam == 'rtabmap' and value('depth_cloud') == 'true'):
        actions.append(Node(package='rtabmap_util', executable='point_cloud_xyzrgb',
                            name='depth_cloud', parameters=[{'use_sim_time': True, 'approx_sync': False,
                                         'qos': 2, 'decimation': 1 if toolbox else 4,
                                         'max_depth': 8.0, 'voxel_size': 0.03}],
                            remappings=camera_remaps[:3]+[('cloud', '/camera/points')], output='screen'))
    if toolbox:
        actions.append(Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
                            name='pointcloud_to_laserscan', output='screen',
                            parameters=[{'use_sim_time': True, 'target_frame': 'base_footprint',
                                         'transform_tolerance': 0.2, 'min_height': 0.1,
                                         'max_height': 1.5, 'angle_min': -1.5708,
                                         'angle_max': 1.5708, 'angle_increment': 0.0087,
                                         'scan_time': 0.1, 'range_min': 0.15,
                                         'range_max': 8.0, 'use_inf': True,
                                         'inf_epsilon': 1.0, 'concurrency_level': 0}],
                            remappings=[('cloud_in', '/camera/points'), ('scan', '/scan')]))
        toolbox_params = {'use_sim_time': True, 'mode': mode, 'use_lifecycle_manager': True}
        executable = 'async_slam_toolbox_node'
        if mode == 'localization':
            executable = 'localization_slam_toolbox_node'
            toolbox_params.update(map_file_name=value('map_file'), map_start_pose=[0., 0., 0.])
        actions.append(Node(package='slam_toolbox', executable=executable, name='slam_toolbox',
                            output='screen', parameters=[str(share / 'config/slam_toolbox.yaml'), toolbox_params],
                            remappings=[('/map', '/mapping/raw_grid')]))
        actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                            name='lifecycle_manager_slam', output='screen', parameters=[{
                                'use_sim_time': True, 'autostart': True, 'node_names': ['slam_toolbox']}]))
    nav_config = share / 'config/nav2.yaml'
    if publish_mapping_grid:
        costmap = yaml.safe_load(nav_config.read_text())['global_costmap']['global_costmap']
        footprint = costmap['ros__parameters']['footprint']
        actions.append(Node(package='xlerobot_sim', executable='footprint_map', output='screen',
                            parameters=[{'use_sim_time': True, 'footprint': footprint}]))
    if value('nav') == 'true':
        servers = [('nav2_controller', 'controller_server'),
                   ('nav2_planner', 'planner_server'), ('nav2_bt_navigator', 'bt_navigator'),
                   ('nav2_velocity_smoother', 'velocity_smoother')]
        for package, executable in servers:
            params = {'use_sim_time': True, 'enable_stamped_cmd_vel': False}
            remaps = []
            if executable in ('controller_server', 'velocity_smoother'):
                remaps.append(('cmd_vel', '/cmd_vel_nav'))
            if publish_mapping_grid and executable in ('planner_server', 'controller_server'):
                remaps.append(('/map', '/mapping/raw_grid'))
            if executable == 'velocity_smoother':
                remaps.append(('cmd_vel_smoothed', '/cmd_vel'))
            if executable == 'bt_navigator':
                params['default_nav_to_pose_bt_xml'] = str(share / 'config/navigate_to_pose.xml')
            actions.append(Node(package=package, executable=executable, name=executable,
                                parameters=[str(nav_config), params],
                                remappings=remaps, output='screen'))
        actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                            name='lifecycle_manager_navigation', parameters=[{
                                'use_sim_time': True, 'autostart': True,
                                'node_names': [name for _, name in servers]}], output='screen'))
    if value('rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', str(share / 'config/xlerobot.rviz')],
                            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    defaults = {'upstream': '/workspace/xlerobot/dependencies/xlerobot/simulation/mujoco',
                'runtime': '/workspace/xlerobot/.runtime',
                'io_runtime': '/workspace/xlerobot/.runtime', 'world': 'apartment',
                'world_assets': default_assets(), 'headless': 'false',
                'mode': 'mapping', 'drive_model': 'planar', 'odometry': 'ground_truth',
                'slam': 'rtabmap', 'map_file': EnvironmentVariable('XLEROBOT_MAP_FILE', default_value=''),
                'camera_rate': '15.0', 'nav': 'true', 'rviz': 'false',
                'depth_cloud': 'true',
                'database': EnvironmentVariable('XLEROBOT_DATABASE', default_value=''),
                'map_dir': '/workspace/xlerobot/.runtime'}
    return LaunchDescription([*[DeclareLaunchArgument(k, default_value=v)
                               for k, v in defaults.items()],
                               OpaqueFunction(function=setup)])
