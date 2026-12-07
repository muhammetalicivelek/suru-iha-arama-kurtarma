from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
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
        default_value='7.5',
        description='Tarama ucus irtifasi (m) - Enkaz (5.8m) ve Agaclarin (5.1m) uzerinde guvenli irtifa'
    )
    verbose_arg = DeclareLaunchArgument(
        'verbose_raw_logs',
        default_value='false',
        description='Ara kare loglarini (detector/geodetic) ekrana yazdirma ayari'
    )

    # Terminalde karmasik Unix saniye damgalari yerine sade, okunakli mesaj formati
    clean_log_format = SetEnvironmentVariable(
        name='RCUTILS_CONSOLE_OUTPUT_FORMAT',
        value='{message}'
    )
    color_log = SetEnvironmentVariable(
        name='RCUTILS_COLORIZED_OUTPUT',
        value='1'
    )

    # 0. Gazebo 3B Ekran Kamerasini Otomatik Olarak IHA'ya (x500_0) Kilitle (Follow Mode)
    gazebo_follow_cam = ExecuteProcess(
        cmd=[
            'gz', 'topic', '-t', '/gui/track', '-m', 'gz.msgs.CameraTrack',
            '-p',
            "track_mode: FOLLOW, follow_target: {name: 'x500_0'}, "
            "follow_offset: {x: -5.5, y: -5.5, z: 3.8}, follow_pgain: 1.0, track_pgain: 1.0"
        ],
        output='log'
    )

    # 1. Gazebo -> ROS 2 Kamera Goruntu Koprusu
    image_bridge_node = Node(
        package='ros_gz_image',
        executable='image_bridge',
        name='gz_camera_bridge',
        arguments=['/drone/camera/image_raw'],
        output='log'
    )

    # 2. Gozcu: Ucta YOLOv8n + HSV Gorevli/Kazazede Ayrimi + Pinhole Konumlandirma
    detector_node = Node(
        package='yolo_detector',
        executable='detector',
        name='yolo_detector_node',
        parameters=[{
            'verbose_detections': LaunchConfiguration('verbose_raw_logs'),
        }],
        output='screen'
    )

    # 3. Haritaci: Geodezik WGS84 Kuresel GPS Donusturucu ve Haversine Hata Hesaplayici
    geodetic_node = Node(
        package='yolo_detector',
        executable='geodetic_converter',
        name='geodetic_converter_node',
        parameters=[{
            'verbose_detections': LaunchConfiguration('verbose_raw_logs'),
        }],
        output='screen'
    )

    # 4. Pilot: Otonom Boustrophedon Zikzak Tarama + 2 sn Hover Dogrulama + Hafiza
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
        clean_log_format,
        color_log,
        cruise_speed_arg,
        altitude_arg,
        verbose_arg,
        gazebo_follow_cam,
        image_bridge_node,
        detector_node,
        geodetic_node,
        sweeper_node,
    ])
