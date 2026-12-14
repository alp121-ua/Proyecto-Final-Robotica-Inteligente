"""Gazebo (escenario propio) + TurtleBot 4 + AMCL + Nav2 + RViz2 en un solo launch.

Uso:
  ros2 launch robotica_inteligente simulation_nav2.launch.py                         # escenario3 (9 peatones)
  ros2 launch robotica_inteligente simulation_nav2.launch.py escenario:=escenario1   # un peatón
  ros2 launch robotica_inteligente simulation_nav2.launch.py escenario:=escenario2   # calle cortada
  ros2 launch robotica_inteligente simulation_nav2.launch.py escenario:=warehouse    # mundo original TB4
  ros2 launch robotica_inteligente simulation_nav2.launch.py people_layer:=false     # Nav2 sin capa de personas

Por qué no se usa turtlebot4_gz.launch.py directamente: sim.launch.py
sobrescribe GZ_SIM_RESOURCE_PATH con sus propias carpetas, así que Gazebo no
encuentra nuestros .sdf. Aquí se replica ese launch añadiendo worlds/ al path
y se reutiliza turtlebot4_spawn.launch.py tal cual (robot, dock, puentes).
"""
import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Si el paquete Python no está en el PYTHONPATH de esta terminal (por ejemplo: no se
# ha hecho `source install/setup.bash` tras compilar), se busca junto al launch:
# con --symlink-install, este fichero es un enlace a src/.../launch/.
try:
    import robotica_inteligente  # noqa: F401
except ImportError:
    sys.path.insert(0, str(Path(os.path.realpath(__file__)).parent.parent))

from robotica_inteligente.utils.params import (sdf_world_name,
                                               write_localization_params,
                                               write_nav2_params,
                                               write_rviz_config)

PKG = 'robotica_inteligente'


def _resolve_world(escenario, pkg_share, pkg_tb4_gz):
    """escenario1 | escenario2 | warehouse | /ruta/absoluta/mundo.sdf"""
    if escenario.endswith('.sdf') and os.path.isabs(escenario):
        return escenario
    for folder in (os.path.join(pkg_share, 'worlds'), os.path.join(pkg_tb4_gz, 'worlds')):
        candidate = os.path.join(folder, escenario + '.sdf')
        if os.path.isfile(candidate):
            return candidate
    raise RuntimeError(f'No encuentro el mundo "{escenario}" en worlds/ ni en turtlebot4_gz_bringup')


def launch_setup(context):
    pkg_share = get_package_share_directory(PKG)
    pkg_tb4_gz = get_package_share_directory('turtlebot4_gz_bringup')
    pkg_tb4_nav = get_package_share_directory('turtlebot4_navigation')
    pkg_tb4_viz = get_package_share_directory('turtlebot4_viz')
    pkg_tb4_desc = get_package_share_directory('turtlebot4_description')
    pkg_create_desc = get_package_share_directory('irobot_create_description')
    pkg_create_gz = get_package_share_directory('irobot_create_gz_bringup')
    pkg_tb4_gui = get_package_share_directory('turtlebot4_gz_gui_plugins')
    pkg_create_gz_plugins = get_package_share_directory('irobot_create_gz_plugins')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    cfg = {k: LaunchConfiguration(k).perform(context) for k in (
        'escenario', 'map', 'rviz', 'people_layer', 'dock_layer', 'model', 'x', 'y', 'yaw',
        'nav_delay', 'render_engine', 'gui', 'rtf')}
    with_dock = cfg['dock_layer'].lower() == 'true'

    world_file = _resolve_world(cfg['escenario'], pkg_share, pkg_tb4_gz)
    world_name = sdf_world_name(world_file)
    nav_delay = float(cfg['nav_delay'])

    nav2_params = write_nav2_params(
        os.path.join(pkg_tb4_nav, 'config', 'nav2.yaml'),
        os.path.join(pkg_share, 'config', 'people_layer.yaml'),
        with_people=cfg['people_layer'].lower() == 'true',
        dock_layer_yaml=os.path.join(pkg_share, 'config', 'dock_layer.yaml') if with_dock else None,
        bt_xml=os.path.join(pkg_share, 'config', 'bt_esperar_personas.xml'))
    loc_params = write_localization_params(
        os.path.join(pkg_tb4_nav, 'config', 'localization.yaml'),
        cfg['x'], cfg['y'], cfg['yaw'])
    rviz_cfg = write_rviz_config(os.path.join(pkg_tb4_viz, 'rviz', 'navigation.rviz'))

    resource_path = ':'.join([
        os.path.join(pkg_share, 'worlds'),
        os.path.join(pkg_tb4_gz, 'worlds'),
        os.path.join(pkg_create_gz, 'worlds'),
        str(Path(pkg_tb4_desc).parent.resolve()),
        str(Path(pkg_create_desc).parent.resolve()),
    ])
    gui_config = os.path.join(pkg_tb4_gz, 'gui', cfg['model'], 'gui.config')

    actions = [
        LogInfo(msg=f'[robotica_inteligente] mundo: {world_file} (world name "{world_name}")'),
        LogInfo(msg=f'[robotica_inteligente] nav2 params: {nav2_params}'),
        LogInfo(msg=f'[robotica_inteligente] motor de render: {cfg["render_engine"]}'),
        SetEnvironmentVariable('GZ_SIM_RENDER_ENGINE', cfg['render_engine']),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        SetEnvironmentVariable('GZ_GUI_PLUGIN_PATH', ':'.join([
            os.path.join(pkg_tb4_gui, 'lib'), os.path.join(pkg_create_gz_plugins, 'lib')])),

        # Gazebo Harmonic con nuestro mundo. Servidor (simulación, sensores) y
        # ventana gráfica van en procesos SEPARADOS: si la ventana se cuelga
        # (segfault en gz-gui MinimalScene en sesiones largas), la simulación
        # y Nav2 siguen. 
        #--render-engine explícito: con "ogre" (Ogre 1) Gazebo
        # hace segfault con los peatones animados.

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments=[('gz_args', f'-s -r -v 3 --render-engine-server '
                                          f'{cfg["render_engine"]} {world_file}')]),

        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             output='screen', arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),

        # Robot + dock + puentes ros_gz + nodos del TB4/Create3.
        # `world` debe coincidir con <world name> del SDF: el puente de la
        # cámara usa /world/<world>/model/... para sus tópicos.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_tb4_gz, 'launch', 'turtlebot4_spawn.launch.py')),
            launch_arguments=[
                ('world', world_name), ('model', cfg['model']), ('namespace', ''),
                ('rviz', 'false'), ('use_sim_time', 'true'),
                ('x', cfg['x']), ('y', cfg['y']), ('z', '0.0'), ('yaw', cfg['yaw'])]),

        # AMCL + map_server con nuestro mapa y pose inicial conocida
        TimerAction(period=nav_delay / 2.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_tb4_nav, 'launch', 'localization.launch.py')),
            launch_arguments=[('map', cfg['map']), ('params', loc_params),
                              ('use_sim_time', 'true')])]),

        # Nav2 (planner, MPPI, BT navigator, costmaps con capa de personas)
        TimerAction(period=nav_delay, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_tb4_nav, 'launch', 'nav2.launch.py')),
            launch_arguments=[('params_file', nav2_params), ('use_sim_time', 'true')])]),
    ]

    rtf = float(cfg['rtf'])
    if abs(rtf - 1.0) > 1e-3:
        # Simulación más lenta que el tiempo real: menos trabajo por segundo
        # para el PC (LiDAR a 62 Hz, cámara, YOLO, Nav2...). Si el PC no da
        # abasto, los mensajes llegan tarde, AMCL pierde al robot y Nav2 falla.
        actions.append(TimerAction(period=3.0, actions=[ExecuteProcess(
            cmd=['gz', 'service', '-s', f'/world/{world_name}/set_physics',
                 '--reqtype', 'gz.msgs.Physics', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '5000',
                 '--req', f'max_step_size: 0.003, real_time_factor: {rtf}'],
            output='screen')]))
        actions.append(LogInfo(msg=f'[robotica_inteligente] simulación al {rtf * 100:.0f} % '
                                   'del tiempo real'))

    if cfg['gui'].lower() == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments=[('gz_args', f'-g -v 3 --render-engine-gui {cfg["render_engine"]} '
                                          f'--gui-config {gui_config}')]))

    if with_dock:
        # La base de carga como obstáculo fijo (el LiDAR pasa por encima de ella)
        actions.append(Node(
            package=PKG, executable='dock_obstacle_node', name='dock_obstacle_node',
            output='screen',
            parameters=[{'use_sim_time': True, 'robot_x': float(cfg['x']),
                         'robot_y': float(cfg['y']), 'robot_yaw': float(cfg['yaw'])}]))

    if cfg['rviz'].lower() == 'true':
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', rviz_cfg], parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('escenario', default_value='escenario3',
                              description='escenario3 (almacen con peatones) | escenario1 | '
                                          'escenario2 | warehouse | ruta .sdf'),
        DeclareLaunchArgument('map', default_value=os.path.join(
            pkg_share, 'maps', 'mapa_laboratorio.yaml'), description='Mapa para AMCL'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('people_layer', default_value='true', choices=['true', 'false'],
                              description='Añadir la capa de personas a los costmaps'),
        DeclareLaunchArgument('dock_layer', default_value='true', choices=['true', 'false'],
                              description='Marcar la base de carga en los costmaps'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Ventana de Gazebo. false = solo RViz: menos carga '
                                          'de GPU y simulación más rápida (útil en experimentos)'),
        DeclareLaunchArgument('rtf', default_value='1.0',
                              description='Velocidad de la simulación respecto al tiempo real. '
                                          'Bajarla (0.5) si el PC no da abasto: AMCL pierde al '
                                          'robot, Nav2 rechaza metas, "Extrapolation Error"'),
        DeclareLaunchArgument('render_engine', default_value='ogre2', choices=['ogre2', 'ogre'],
                              description='Motor de render de Gazebo. ogre (Ogre 1) se '
                                          'cuelga con el peatón animado'),
        DeclareLaunchArgument('model', default_value='standard', choices=['standard', 'lite']),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('nav_delay', default_value='8.0',
                              description='Segundos de espera antes de lanzar Nav2 '
                                          '(AMCL arranca a la mitad)'),
        OpaqueFunction(function=launch_setup),
    ])
