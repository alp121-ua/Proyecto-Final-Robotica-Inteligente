"""Nodo de detección de peatones (YOLOv8) y, opcionalmente, registro de métricas.

Uso:
  ros2 launch robotica_inteligente dynamic_perception.launch.py
  ros2 launch robotica_inteligente dynamic_perception.launch.py device:=cuda:0 metrics:=true etiqueta:=esc1
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('yolo_model', default_value='yolov8n.pt',
                              description='Pesos de YOLOv8 (se descargan la primera vez)'),
        DeclareLaunchArgument('device', default_value='auto',
                              description="auto, cpu o cuda:0"),
        DeclareLaunchArgument('confidence', default_value='0.45'),
        DeclareLaunchArgument('person_radius', default_value='0.40'),
        DeclareLaunchArgument('max_rate', default_value='10.0'),
        DeclareLaunchArgument('metrics', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('etiqueta', default_value='prueba',
                              description='Etiqueta para el CSV de métricas'),

        Node(package='robotica_inteligente', executable='dynamic_obstacle_node',
             name='dynamic_obstacle_node', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'model': lc('yolo_model'),
                 'device': lc('device'),
                 'confidence': lc('confidence'),
                 'person_radius': lc('person_radius'),
                 'max_rate': lc('max_rate'),
             }]),

        Node(package='robotica_inteligente', executable='metrics_node',
             name='metrics_node', output='screen',
             parameters=[{'use_sim_time': True, 'etiqueta': lc('etiqueta')}],
             condition=IfCondition(lc('metrics'))),
    ])
