from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    enlaces = {
        "scan": "/scan",
        "depth": "/oak/stereo/image_raw",
        "imu": "/oak/imu/data",
        "teensy": "false",
        "serial_device": "",
        "lidar": "false",
        "lidar_ip": "192.168.0.10",
        "can": "false",
        "can_interfaz": "can0",
        "can_configuracion": PathJoinSubstitution([
            FindPackageShare("aether_e02"), "config", "can_r07_e02.json"
        ]),
        "mirion": "false",
        "mirion_host": "127.0.0.1",
        "mirion_puerto": "8765",
        "mirion_origen": "registro",
        "mirion_estado": PathJoinSubstitution([
            EnvironmentVariable("HOME"), ".local", "state", "aether", "mirion_banco.json"
        ]),
        "mirion_sonda": "STHF-R-EM84483",
    }
    acciones = [
        DeclareLaunchArgument(nombre, default_value=valor)
        for nombre, valor in enlaces.items()
    ]
    acciones.extend([
        Node(package="aether_e02", executable="supervisor_banco", output="screen",
             parameters=[{"use_sim_time": False,
                          "can_diagnostico": ParameterValue(LaunchConfiguration("can"), value_type=bool),
                          "mirion_diagnostico": ParameterValue(LaunchConfiguration("mirion"), value_type=bool)}],
             remappings=[("scan", LaunchConfiguration("scan")),
                         ("camera/stereo/depth", LaunchConfiguration("depth")),
                         ("camera/imu", LaunchConfiguration("imu"))]),
        Node(package="aether_e02", executable="puente_io", output="screen",
             condition=IfCondition(LaunchConfiguration("teensy")),
             parameters=[{"serial_device": LaunchConfiguration("serial_device"),
                          "solo_seguro": True, "use_sim_time": False}]),
        Node(package="urg_node", executable="urg_node_driver", name="urg_node",
             condition=IfCondition(LaunchConfiguration("lidar")), output="screen",
             parameters=[{"ip_address": LaunchConfiguration("lidar_ip"), "ip_port": 10940,
                          "laser_frame_id": "lidar_link", "use_sim_time": False}],
             remappings=[("scan", LaunchConfiguration("scan"))]),
        Node(package="aether_e02", executable="can_diagnostico", output="screen",
             condition=IfCondition(LaunchConfiguration("can")),
             parameters=[{
                 "interfaz": LaunchConfiguration("can_interfaz"),
                 "configuracion": LaunchConfiguration("can_configuracion"),
                 "use_sim_time": False,
             }]),
        Node(package="aether_e02", executable="aether_mirion", output="screen",
             condition=IfCondition(LaunchConfiguration("mirion")),
             parameters=[{
                 "host": LaunchConfiguration("mirion_host"),
                 "puerto": ParameterValue(LaunchConfiguration("mirion_puerto"), value_type=int),
                 "origen": LaunchConfiguration("mirion_origen"),
                 "estado_path": LaunchConfiguration("mirion_estado"),
                 "id_sonda": LaunchConfiguration("mirion_sonda"),
                 "use_sim_time": False,
             }]),
    ])
    return LaunchDescription(acciones)
