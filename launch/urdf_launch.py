import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.descriptions import ComposableNode


def launch_setup(context, *args, **kwargs):
    bringup_dir = get_package_share_directory("oak_d_camera")
    xacro_path = os.path.join(bringup_dir, "urdf", "base_descr.urdf.xacro")

    camera_model = LaunchConfiguration("camera_model", default="OAK-D-LITE")
    tf_prefix = LaunchConfiguration("tf_prefix", default="oak")
    base_frame = LaunchConfiguration("base_frame", default="oak_base_frame")
    parent_frame = LaunchConfiguration("parent_frame", default="oak_parent_frame")
    cam_pos_x = LaunchConfiguration("cam_pos_x", default="0.0")
    cam_pos_y = LaunchConfiguration("cam_pos_y", default="0.0")
    cam_pos_z = LaunchConfiguration("cam_pos_z", default="0.0")
    cam_roll = LaunchConfiguration("cam_roll", default="0.0")
    cam_pitch = LaunchConfiguration("cam_pitch", default="0.0")
    cam_yaw = LaunchConfiguration("cam_yaw", default="0.0")
    namespace = LaunchConfiguration("namespace", default="")
    rs_compat = LaunchConfiguration("rs_compat", default="false")
    use_composition = LaunchConfiguration("use_composition", default="false")
    use_stand = LaunchConfiguration("use_stand", default="false")
    stand_tilt = LaunchConfiguration("stand_tilt", default="15")

    name = LaunchConfiguration("tf_prefix").perform(context)
    robot_description = {
        "robot_description": ParameterValue(
            Command(
            [
                "xacro",
                " ",
                xacro_path,
                " ",
                "camera_name:=",
                tf_prefix,
                " ",
                "camera_model:=",
                camera_model,
                " ",
                "base_frame:=",
                base_frame,
                " ",
                "parent_frame:=",
                parent_frame,
                " ",
                "cam_pos_x:=",
                cam_pos_x,
                " ",
                "cam_pos_y:=",
                cam_pos_y,
                " ",
                "cam_pos_z:=",
                cam_pos_z,
                " ",
                "cam_roll:=",
                cam_roll,
                " ",
                "cam_pitch:=",
                cam_pitch,
                " ",
                "cam_yaw:=",
                cam_yaw,
                " ",
                "rs_compat:=",
                rs_compat,
                " ",
                "use_stand:=",
                use_stand,
                " ",
                "stand_tilt:=",
                stand_tilt,
            ]
            ),
            value_type=str,
        )
    }
    return [
        Node(
            package="robot_state_publisher",
            condition=UnlessCondition(use_composition),
            executable="robot_state_publisher",
            name=name + "_state_publisher",
            namespace=namespace,
            parameters=[robot_description],
        ),
        LoadComposableNodes(
            target_container=f"{namespace.perform(context)}/{name}_container",
            condition=IfCondition(use_composition),
            composable_node_descriptions=[
                ComposableNode(
                    package="robot_state_publisher",
                    plugin="robot_state_publisher::RobotStatePublisher",
                    name=name + "_state_publisher",
                    namespace=namespace,
                    parameters=[robot_description],
                )
            ],
        ),
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "namespace",
            default_value="",
            description='Specifies the namespace of the robot state publisher node. Default value will be ""',
        ),
        DeclareLaunchArgument(
            "camera_model",
            default_value="OAK-D-LITE",
            description="The model of the camera. Using a wrong camera model can disable camera features. Valid models: `OAK-D, OAK-D-LITE`.",
        ),
        DeclareLaunchArgument(
            "tf_prefix",
            default_value="oak",
            description="The name of the camera. It can be different from the camera model and it will be used as node `namespace`.",
        ),
        DeclareLaunchArgument(
            "base_frame",
            default_value="oak_base_frame",
            description="Name of the base link.",
        ),
        DeclareLaunchArgument(
            "parent_frame",
            default_value="oak_parent_frame",
            description="Name of the parent link from other a robot TF for example that can be connected to the base of the OAK.",
        ),
        DeclareLaunchArgument(
            "cam_pos_x",
            default_value="0.0",
            description="Position X of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "cam_pos_y",
            default_value="0.0",
            description="Position Y of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "cam_pos_z",
            default_value="0.0",
            description="Position Z of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "cam_roll",
            default_value="0.0",
            description="Roll orientation of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "cam_pitch",
            default_value="0.0",
            description="Pitch orientation of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "cam_yaw",
            default_value="0.0",
            description="Yaw orientation of the camera with respect to the base frame.",
        ),
        DeclareLaunchArgument(
            "use_composition",
            default_value="false",
            description="Use composition to start the robot_state_publisher node. Default value will be false",
        ),
        DeclareLaunchArgument(
            "rs_compat",
            default_value="false",
            description="Enable RealSense compatibility mode. Default value will be false",
        ),
        DeclareLaunchArgument(
            "use_stand",
            default_value="false",
            description="Use base frame for the camera. Default value will be false",
        ),
        DeclareLaunchArgument(
            "stand_tilt",
            default_value="15",
            description="Tilt of the printable stand in degrees (only with use_stand): 15 or 0 (vertical).",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )