"""The robot's sensor drivers, on its Orin: rslidar_sdk for the lidar, realsense2_camera for the
D455 on top and gscam for the B2's front and rear cameras, which Unitree streams as RTP H.264
multicast. The sensor profile (sighthound_description's config/sensors.yaml) says how the robot
reads each camera (its `robot` entry) and gives every topic, frame, size, rate and intrinsic; the
drivers' own settings are config/robot_sensors.yaml and config/rslidar.yaml.

    ros2 launch sighthound_bringup robot_sensors.launch.py
    ros2 launch sighthound_bringup robot_sensors.launch.py nic:=eno1
"""

import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

# Unitree's stream (B2 Multimedia Service Interface: RTP, payload 96, H.264) decoded to raw video;
# gscam appends its own RGB sink.
PIPELINE = (
    'udpsrc address={address} port={port} multicast-iface={nic} '
    '! application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96 '
    '! rtph264depay ! h264parse ! avdec_h264 ! videoconvert'
)


def optical_frame(camera: dict) -> str:
    """Return the frame a camera's images are stamped in, as the simulator stamps them."""
    return camera.get('optical', {}).get('frame', f'{camera["name"]}_color_optical_frame')


def write_camera_info(camera: dict, folder: Path) -> str:
    """Write a camera's calibration from the profile for camera_info_manager: its `intrinsics`
    (tests/robot/calibration/calibrate.py's values) when it has them, else a pinhole of fx_px
    centred on the image.

    Args:
        camera: One entry of the profile's cameras.
        folder: Where the file goes.

    Returns:
        The file's URL, for gscam's camera_info_url.
    """
    width, height = int(camera['width_px']), int(camera['height_px'])
    cal = camera.get('intrinsics') or {}
    fx = float(cal.get('fx', camera['fx_px']))
    fy = float(cal.get('fy', fx))
    cx = float(cal.get('cx', width / 2.0))
    cy = float(cal.get('cy', height / 2.0))
    model = cal.get('model', 'plumb_bob')
    d = [float(v) for v in cal.get('d', [0.0] * 5)]
    calibration = {
        'image_width': width,
        'image_height': height,
        'camera_name': camera['name'],
        'camera_matrix': {'rows': 3, 'cols': 3, 'data': [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]},
        'distortion_model': model,
        'distortion_coefficients': {'rows': 1, 'cols': len(d), 'data': d},
        'rectification_matrix': {
            'rows': 3,
            'cols': 3,
            'data': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        },
        'projection_matrix': {
            'rows': 3,
            'cols': 4,
            'data': [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
        },
    }
    path = folder / f'{camera["name"]}.yaml'
    path.write_text(yaml.safe_dump(calibration))
    return f'file://{path}'


def drivers(context: LaunchContext) -> list[Node]:
    """Build one driver per sensor the robot has, from the profile and the drivers' configs."""
    profile = Path(get_package_share_directory('sighthound_description')) / 'config'
    config = Path(get_package_share_directory('sighthound_bringup')) / 'config'
    sensors = yaml.safe_load((profile / 'sensors.yaml').read_text())['sensors']
    nic = LaunchConfiguration('nic').perform(context)
    folder = Path(tempfile.mkdtemp(prefix='sighthound_sensors_'))
    cameras = str(config / 'robot_sensors.yaml')
    nodes = []
    for camera in sensors['cameras']:
        robot = camera['robot']
        namespace = camera['namespace'].strip('/')
        if robot == 'realsense':
            parent, _, name = namespace.rpartition('/')
            nodes.append(
                Node(
                    package='realsense2_camera',
                    executable='realsense2_camera_node',
                    namespace=parent,
                    name=name,
                    output='screen',
                    parameters=[
                        cameras,
                        {
                            'camera_name': name,
                            'rgb_camera.color_profile': (
                                f'{camera["width_px"]},{camera["height_px"]},'
                                f'{int(camera["rate_hz"])}'
                            ),
                        },
                    ],
                )
            )
        elif isinstance(robot, dict):
            stream = robot['b2_stream']
            nodes.append(
                Node(
                    package='gscam',
                    executable='gscam_node',
                    namespace=namespace,
                    name='stream',
                    output='screen',
                    parameters=[
                        cameras,
                        {
                            'gscam_config': PIPELINE.format(
                                address=stream['address'], port=stream['port'], nic=nic
                            ),
                            'camera_name': camera['name'],
                            'camera_info_url': write_camera_info(camera, folder),
                            'frame_id': optical_frame(camera),
                        },
                    ],
                    remappings=[
                        ('camera/image_raw', 'color/image_raw'),
                        ('camera/camera_info', 'color/camera_info'),
                    ],
                )
            )
    # The real lidar stamps its URDF frame: the mount offset is the simulator's alone.
    lidar = yaml.safe_load((config / 'rslidar.yaml').read_text())
    for entry in lidar['lidar']:
        entry['ros']['ros_frame_id'] = sensors['lidar']['frame']
        entry['ros']['ros_send_point_cloud_topic'] = sensors['lidar']['topic']
    rslidar = folder / 'rslidar.yaml'
    rslidar.write_text(yaml.safe_dump(lidar))
    nodes.append(
        Node(
            package='rslidar_sdk',
            executable='rslidar_sdk_node',
            name='rslidar',
            output='screen',
            parameters=[{'config_path': str(rslidar)}],
        )
    )
    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'nic',
                default_value=EnvironmentVariable('ROBOT_NIC', default_value='eno1'),
                description="The interface on the robot's network, which Unitree's "
                'camera multicast arrives on (the Orin: eno1)',
            ),
            OpaqueFunction(function=drivers),
        ]
    )
