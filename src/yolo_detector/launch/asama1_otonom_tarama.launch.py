from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cruise_speed_arg = DeclareLaunchArgument(
        'cruise_speed_mps',
        default_value='3.5',
        description='Boustrophedon yatay tarama hizi (m/s)'
    )
    altitude_arg = DeclareLaunchArgument(
        'altitude_m',
        default_value='5.0',
        description='Tarama ucus irtifasi (m)'
    )

    # 1. Gazebo -> ROS 2 Kamera Goruntu Koprusu
    image_bridge_node = Node(
        package='ros_gz_image',
        executable='image_bridge',
        name='gz_camera_bridge',
        arguments=['/drone/camera/image_raw'],
        output='screen'
    )

    # 2. Ucta YOLOv8n + HSV Gorevli/Kazazede Ayrimi + Pinhole Konumlandirma Dugumu
    detector_node = Node(
        package='yolo_detector',
        executable='detector',
        name='yolo_detector_node',
        output='screen'
    )

    # 3. Geodezik WGS84 Kuresel GPS Donusturucu ve Haversine Hata Hesaplayici
    geodetic_node = Node(
        package='yolo_detector',
        executable='geodetic_converter',
        name='geodetic_converter_node',
        output='screen'
    )

    # 4. Otonom Boustrophedon Zikzak Tarama + 2 sn Hover Dogrulama + 3m Hafiza Dugumu
    sweeper_node = Node(
        package='yolo_detector',
        executable='sweeper',
        name='autonomous_sweeper_node',
        parameters=[{
            'cruise_speed_mps': LaunchConfiguration('cruise_speed_mps'),
            'altitude_m': LaunchConfiguration('altitude_m'),
        }],
        output='screen'
    )

    return LaunchDescription([
        cruise_speed_arg,
        altitude_arg,
        image_bridge_node,
        detector_node,
        geodetic_node,
        sweeper_node,
    ])
