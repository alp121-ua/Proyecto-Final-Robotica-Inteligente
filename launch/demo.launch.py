"""Terminal 1: simulación, Nav2, RViz y YOLOv8 en un solo launch.

Terminal 1:
  ros2 launch robotica_inteligente demo.launch.py
Terminal 2 (lo que se le pide al robot):
  ros2 run robotica_inteligente nli_parser_node     # órdenes en lenguaje natural
  ros2 run robotica_inteligente experimentos        # experimento de evasión

Equivale a lanzar simulation_nav2.launch.py y dynamic_perception.launch.py por
separado. Acepta los mismos argumentos principales:
  escenario:=escenario1|escenario2|escenario3|warehouse
  gui:=false   sin ventana de Gazebo (todo se ve en RViz)
  rtf:=0.5     simulación más lenta si el PC no da abasto
  people_layer:=false  sin medidas para personas
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('robotica_inteligente')
    lc = LaunchConfiguration
    sim_args = ('escenario', 'gui', 'rtf', 'rviz', 'people_layer')
    return LaunchDescription([
        DeclareLaunchArgument('escenario', default_value='escenario3'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rtf', default_value='1.0'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('people_layer', default_value='true', choices=['true', 'false']),
        
        # Los dos launches comparten las mismas variables de launch, así que
        # sus argumentos no pueden llamarse igual: el de los pesos de YOLO es
        # 'yolo_model' porque 'model' ya es el modelo del TurtleBot.
        # No se meten en GroupAction(scoped=True): el launch del TurtleBot
        # lanza sus controladores en cadena al terminar cada uno y, fuera del
        # ámbito, ya no encuentra variables como 'namespace'.

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'simulation_nav2.launch.py')),
            launch_arguments={k: lc(k) for k in sim_args}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'dynamic_perception.launch.py'))),
    ])
