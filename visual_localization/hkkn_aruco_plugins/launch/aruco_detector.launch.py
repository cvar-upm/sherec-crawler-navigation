# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

import os
import math
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction

# Parameters configurable from the command line, e.g.:
#   ros2 launch <pkg> static_tf.launch.py x:=0.5 yaw:=-1.57
template_params = {
    # 'NAME': { 'default_value': "", 'description': "" }, # Template
    # 'NAME': { 'default_value': "", 'description': "", 'choices': [] }, # Full template
    # BPE parameters
    'ns': { 'default_value': "", 'description': "Namespace for node" },
    'name': { 'default_value': "block_plugin_engine", 'description': "Name of the node" },
    'config_file': {
        'default_value': os.path.join( get_package_share_directory('hkkn_aruco_plugins'), 'config', 'aruco_detector_test.yaml'),
        'description': "YAML configuration for Block Plugin Engine"
    },
    'autostart': { 'default_value': "true", 'description': "Start BPE or wait for state change" },
    # Static transform parameters
    'tf.ns': { 'default_value': "", 'description': "Namespace for node" },
    'tf.name': { 'default_value': "map_to_camera_tf", 'description': "Name of the node" },
    'tf.x': { 'default_value': "0.0", 'description': "X coordinate of the camera, in meters" },
    'tf.y': { 'default_value': "0.0", 'description': "Y coordinate of the camera, in meters" },
    'tf.z': { 'default_value': "1.0", 'description': "Z coordinate of the camera, in meters" },
    'tf.yaw': { 'default_value': str(-math.pi/2), 'description': "Yaw rotation, in radians" },
    'tf.pitch': { 'default_value': "0.0", 'description': "Pitch rotation, in radians" },
    'tf.roll': { 'default_value': "-1.84", 'description': "Roll rotation, in radians" },
    'tf.frame_id': { 'default_value': "map", 'description': "Name of the parent frame" },
    'tf.child_frame_id': { 'default_value': "camera_optical_frame", 'description': "Name of the child frame" },
}

def declare_parameters( template: dict ):
    return [DeclareLaunchArgument(key, **args) for key, args in template.items()]

def get_parameters( template: dict ):
    return dict([(key, LaunchConfiguration(key)) for key in template.keys()])

def launch_setup(context):
    params = get_parameters(template_params)

    arguments = [
        '--x', params['tf.x'],
        '--y', params['tf.y'],
        '--z', params['tf.z'],
        '--yaw', params['tf.yaw'],
        '--pitch', params['tf.pitch'],
        '--roll', params['tf.roll'],
        '--frame-id', params['tf.frame_id'],
        '--child-frame-id', params['tf.child_frame_id'],
    ]

    print('############################ Configuration #####################################\n')
    for key in params.keys():
        print(f" - {key}: {params[key].perform(context)}")
    print('\n################################################################################')

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        namespace=params['tf.ns'],
        name=params['tf.name'],
        output='screen',
        arguments=arguments,
    )

    bpe_node = Node(
        package='block_plugin_engine',
        executable='block_plugin_engine',
        namespace=params['ns'],
        name=params['name'],
        output='screen',
        emulate_tty=True,
        parameters=[params],
    )
    return [static_tf, bpe_node]

def generate_launch_description():
    declare_params = declare_parameters(template_params)

    return LaunchDescription([
        *declare_params,
        OpaqueFunction(function=launch_setup),
    ])