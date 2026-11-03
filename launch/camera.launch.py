import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, launch_description_sources
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import launch_ros.actions
import launch_ros.descriptions
import yaml

# Every parameter lives in config/camera_params.yaml (the only place with default values). A launch
# argument with the same name overrides the value for a single run; empty means "use the file".
# NODE_PARAMS are read by camera_node; LAUNCH_PARAMS only by this launch file.
NODE_PARAMS = {
    'use_color': ('bool', 'Publish the color image (color/image).'),
    'use_depth': ('bool', 'Publish the depth image (stereo/depth). Aligned to the color camera if use_color, else to the right camera.'),
    'use_raw': ('bool', 'Publish the left and right raw (unrectified) images (left/image, right/image).'),
    'use_rect': ('bool', 'Publish the left and right rectified images (left_rect/image, right_rect/image).'),
    'use_disparity': ('bool', 'Publish the disparity image (stereo/disparity).'),
    'fix_disparity': ('bool', 'false: stereo/disparity as depthai_bridge publishes it (wrong focal length, baseline and scale). true: calibrated values (correct).'),
    'use_imu': ('bool', 'Publish the IMU (imu).'),
    'color_resolution': ('str', 'Color image (and aligned depth) size: 1080p, 720p, 540p or 360p. Smaller is faster.'),
    'fps': ('int', 'Frames per second of all the cameras (1-60).'),
    'lr_check': ('bool', 'Left-right consistency check of the stereo depth.'),
    'extended_disparity': ('bool', 'Extended disparity (shorter minimum distance). Cannot be used with subpixel.'),
    'subpixel': ('bool', 'Subpixel disparity (better accuracy at long range). Cannot be used with extended_disparity.'),
    'confidence_threshold': ('int', 'Confidence threshold of the stereo depth (0-255).'),
    'lr_check_threshold': ('int', 'Left-right consistency check threshold (0-255).'),
    'tf_prefix': ('str', 'Prefix of the camera TF frames.'),
}
LAUNCH_PARAMS = {
    'use_imu_orientation': ('bool', 'Publish imu/data: the IMU with the orientation estimated on the computer (Madgwick filter). Needs use_imu.'),
    'use_pointcloud': ('bool', 'Publish the point cloud (stereo/points). Needs use_color and use_depth.'),
    'use_stand': ('bool', 'Mount the camera on the printable stand (OAK-D Lite only).'),
    'stand_tilt': ('int', 'Version of the printable stand: 15 (camera tilted 15 degrees down) or 0 (vertical). Only with use_stand.'),
    'namespace': ('str', 'Namespace of the topics, e.g. oak gives /oak/color/image. Empty: no namespace.'),
    'use_rviz': ('bool', 'Open RViz.'),
    'respawn': ('bool', 'Restart the camera node automatically if it exits (e.g. the USB cable was unplugged).'),
    'camera_model': ('str', 'Camera model: OAK-D or OAK-D-LITE.'),
    'parent_frame': ('str', 'Frame the camera (or the stand) is placed in, e.g. the robot base or the table.'),
    'base_frame': ('str', 'Base frame of the camera.'),
    'cam_pos_x': ('float', 'X of the camera (or of the stand with use_stand) in parent_frame, in meters.'),
    'cam_pos_y': ('float', 'Y of the camera (or of the stand with use_stand) in parent_frame, in meters.'),
    'cam_pos_z': ('float', 'Z of the camera (or of the stand with use_stand) in parent_frame, in meters.'),
    'cam_roll': ('float', 'Roll of the camera (or of the stand with use_stand) in parent_frame, in radians.'),
    'cam_pitch': ('float', 'Pitch of the camera (or of the stand with use_stand) in parent_frame, in radians.'),
    'cam_yaw': ('float', 'Yaw of the camera (or of the stand with use_stand) in parent_frame, in radians.'),
}
ALL_PARAMS = {**NODE_PARAMS, **LAUNCH_PARAMS}
CAMERA_MODELS = ('OAK-D', 'OAK-D-LITE')
STAND_TILTS = (0, 15)


def _cast(name, value):
    """Converts a value read from the YAML file or the command line to the type of the parameter."""
    kind = ALL_PARAMS[name][0]
    if kind == 'str':
        return str(value)
    if kind == 'int':
        return int(value)
    if kind == 'float':
        return float(value)
    if isinstance(value, str):
        return value.strip().lower() in ('true', '1', 'yes', 'on')
    return bool(value)


def load_params(params_file, overrides=None):
    """Parameters of the node and of the launch: YAML file < overrides (command line)."""
    params = {}
    with open(params_file) as f:
        content = yaml.safe_load(f) or {}
    for node_params in content.values():
        params.update((node_params or {}).get('ros__parameters', {}))
    params.update(overrides or {})
    missing = [name for name in ALL_PARAMS if name not in params]
    if missing:
        raise RuntimeError(
            f'Missing parameters in {params_file}: {", ".join(missing)}. '
            'Start from the config/camera_params.yaml of the package.')
    return {name: _cast(name, params[name]) for name in ALL_PARAMS}


def _namespace(params):
    """Namespace of the camera nodes: None when empty (topics in the root)."""
    return params['namespace'].strip('/') or None


def check_params(params):
    """Raises an error for invalid combinations (the node checks its own parameters too)."""
    if not re.fullmatch(r'[A-Za-z0-9_/]*', params['namespace']):
        raise RuntimeError(
            f'Invalid namespace {params["namespace"]}: only letters, numbers, _ and / are allowed')
    if params['camera_model'] not in CAMERA_MODELS:
        raise RuntimeError(
            f'Invalid camera_model {params["camera_model"]}. Valid models: {", ".join(CAMERA_MODELS)}')
    if params['stand_tilt'] not in STAND_TILTS:
        raise RuntimeError(
            f'Invalid stand_tilt {params["stand_tilt"]}. Valid values: {", ".join(map(str, STAND_TILTS))}')
    if params['use_stand'] and params['camera_model'] != 'OAK-D-LITE':
        raise RuntimeError('use_stand is only available for the OAK-D-LITE')
    if params['use_imu_orientation'] and not params['use_imu']:
        raise RuntimeError('use_imu_orientation needs use_imu')
    if params['use_pointcloud'] and not (params['use_color'] and params['use_depth']):
        raise RuntimeError('use_pointcloud needs use_color and use_depth')


def cloud_components(params):
    """Names of the depth_image_proc components that generate the point cloud."""
    if params['use_pointcloud'] and params['use_color'] and params['use_depth']:
        return ['convert_metric_node', 'point_cloud_xyzrgb_node']
    return []


def _cloud_nodes(namespace):
    return {
        'convert_metric_node': launch_ros.descriptions.ComposableNode(
            package='depth_image_proc',
            plugin='depth_image_proc::ConvertMetricNode',
            name='convert_metric_node',
            namespace=namespace,
            remappings=[('image_raw', 'stereo/depth'),
                        ('camera_info', 'stereo/camera_info'),
                        ('image', 'stereo/converted_depth')]),
        'point_cloud_xyzrgb_node': launch_ros.descriptions.ComposableNode(
            package='depth_image_proc',
            plugin='depth_image_proc::PointCloudXyzrgbNode',
            name='point_cloud_xyzrgb_node',
            namespace=namespace,
            remappings=[('depth_registered/image_rect', 'stereo/converted_depth'),
                        ('rgb/image_rect_color', 'color/image'),
                        ('rgb/camera_info', 'color/camera_info'),
                        ('points', 'stereo/points')]),
    }


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory('oak_d_camera')
    params_file = LaunchConfiguration('params_file').perform(context)

    # Only the arguments given in the command line override the YAML file
    overrides = {}
    for name in ALL_PARAMS:
        value = LaunchConfiguration(name).perform(context)
        if value != '':
            overrides[name] = value
    params = load_params(params_file, overrides)
    check_params(params)
    node_overrides = {name: params[name] for name in overrides if name in NODE_PARAMS}

    camera_node = launch_ros.actions.Node(
        package='oak_d_camera', executable='camera_node',
        namespace=_namespace(params),
        output='screen',
        respawn=params['respawn'],
        respawn_delay=2.0,
        parameters=[params_file] + ([node_overrides] if node_overrides else []))

    urdf_launch = IncludeLaunchDescription(
        launch_description_sources.PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'urdf_launch.py')),
        launch_arguments={
            'tf_prefix': params['tf_prefix'],
            'camera_model': params['camera_model'],
            'base_frame': params['base_frame'],
            'parent_frame': params['parent_frame'],
            'cam_pos_x': str(params['cam_pos_x']),
            'cam_pos_y': str(params['cam_pos_y']),
            'cam_pos_z': str(params['cam_pos_z']),
            'cam_roll': str(params['cam_roll']),
            'cam_pitch': str(params['cam_pitch']),
            'cam_yaw': str(params['cam_yaw']),
            'use_stand': 'true' if params['use_stand'] else 'false',
            'stand_tilt': str(params['stand_tilt'])}.items())

    actions = [camera_node, urdf_launch]
    components = cloud_components(params)
    if components:
        nodes = _cloud_nodes(_namespace(params) or '')
        actions.append(launch_ros.actions.ComposableNodeContainer(
            name='container',
            namespace=_namespace(params) or '',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[nodes[n] for n in components],
            output='screen'))
    if params['use_imu_orientation']:
        # The IMU of the OAK-D / OAK-D Lite (BMI270) only gives raw data: the orientation is estimated here
        actions.append(launch_ros.actions.Node(
            package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
            namespace=_namespace(params),
            output='screen',
            parameters=[{'use_mag': False, 'publish_tf': False, 'world_frame': 'enu'}],
            remappings=[('imu/data_raw', 'imu')]))
    if params['use_rviz']:
        actions.append(launch_ros.actions.Node(
            package='rviz2', executable='rviz2', output='screen',
            namespace=_namespace(params),
            # The TF topics are global (the frames have their own prefix)
            remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
            # Fixed frame = parent_frame, so changing the pose of the camera (cam_pos_*) is visible
            arguments=['--display-config', os.path.join(share, 'rviz', 'camera.rviz'),
                       '--fixed-frame', params['parent_frame']]))
    return actions


def generate_launch_description():
    share = get_package_share_directory('oak_d_camera')
    arguments = [DeclareLaunchArgument(
        'params_file', default_value=os.path.join(share, 'config', 'camera_params.yaml'),
        description='YAML file with the parameters of the camera.')]
    arguments += [
        DeclareLaunchArgument(
            name, default_value='', description=description + ' (default: params_file)')
        for name, (_, description) in ALL_PARAMS.items()
    ]
    ld = LaunchDescription(arguments)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
