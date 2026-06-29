# GroundGrid replay / live launch — phase A of task #95.
#
# Pairs with our local patch to upstream GroundGridNode that parameterizes
# the three hardcoded TF frame names (base_link, odom, velodyne). Passes
# grunt's namespaced frames directly — no static-transform aliasing.
#
# Live mode:
#   ros2 launch grunt_bringup groundgrid_replay.launch.py use_sim_time:=false
#
# Bag mode (stop grunt.service first, then in two terminals):
#   ros2 launch grunt_bringup groundgrid_replay.launch.py
#   ros2 bag play --clock /home/karim/bag_files/grunt/2026-05-28_11-31-45_run_gps_mission

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # L2-tuned config — phase B starting point. See header comments
    # in the yaml for the rationale on each non-default pick.
    config_file = os.path.join(
        get_package_share_directory('grunt_bringup'),
        'config', 'groundgrid_l2.yaml',
    )

    pointcloud_topic = DeclareLaunchArgument(
        'pointcloud_topic',
        default_value='/grunt1/l2/points_filtered',
        description=(
            'Input PointCloud2 topic. MUST be self-filtered but NOT '
            'ground-removed — GroundGrid needs to see ground returns '
            'to estimate the ground surface. Bag-replay launches '
            'l2_self_filter as a sidecar to produce this topic from '
            'the bag\'s raw /points.'
        ),
    )
    odometry_topic = DeclareLaunchArgument(
        'odometry_topic',
        default_value='/grunt1/odometry/local',
        description='Input Odometry topic (EKF local)',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='True for bag replay (set --clock on the bag); false for live grunt',
    )

    # Sidecar: l2_self_filter against the bag's raw /grunt1/l2/points.
    # Self-filter calibration values come straight from grunt_l2.launch.py
    # (calibrated 2026-05-21 from l2_parked_ground). The May 2026 bags
    # only contain raw points + already-ground-removed points_obstacles,
    # NOT the self-filtered intermediate that GroundGrid actually wants
    # as input. Running self-filter live re-creates the intermediate.
    self_filter_node = Node(
        package='grunt_bringup',
        executable='l2_self_filter',
        name='l2_self_filter',
        namespace='grunt1/l2',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'input_topic': 'points',
            'output_topic': 'points_filtered',
            'base_frame': 'grunt1/base_link',
            'cuboid_x_min': -0.13, 'cuboid_x_max': 0.80,
            'cuboid_y_min': -0.48, 'cuboid_y_max': 0.37,
            'cuboid_z_min':  0.17, 'cuboid_z_max': 1.08,
        }],
    )

    groundgrid_node = Node(
        package='groundgrid',
        executable='groundgrid_node',
        name='groundgrid_node',
        output='screen',
        parameters=[
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
            {'groundgrid/dataset_name': 'live'},
            {'groundgrid/visualize': True},
            # Local frame-name patch — see GroundGridNode.cpp constructor.
            {'groundgrid/base_frame_id': 'grunt1/base_link'},
            {'groundgrid/odom_frame_id': 'grunt1/odom'},
            {'groundgrid/lidar_frame_id': 'grunt1/mast/l2'},
            config_file,
        ],
        remappings=[
            ('/pointcloud', LaunchConfiguration('pointcloud_topic')),
            ('/groundgrid/odometry_in', LaunchConfiguration('odometry_topic')),
        ],
    )

    # Republishes GroundGrid's grid_map layers as PointCloud2 etc. for
    # Foxglove 3D-panel compositing. See config/groundgrid_viz.yaml.
    viz_config = os.path.join(
        get_package_share_directory('grunt_bringup'),
        'config', 'groundgrid_viz.yaml',
    )
    grid_map_viz_node = Node(
        package='grid_map_visualization',
        executable='grid_map_visualization',
        name='grid_map_visualization',
        output='screen',
        parameters=[
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
            viz_config,
        ],
    )

    return LaunchDescription([
        pointcloud_topic,
        odometry_topic,
        use_sim_time_arg,
        self_filter_node,
        groundgrid_node,
        grid_map_viz_node,
    ])
