#!/usr/bin/env python3
"""Experimento: navegación con y sin las medidas para personas.

Recorre la ruta de config/experimentos.yaml varias veces en cada condición:
  * con_deteccion: capa people_layer de los costmaps + zonas PeopleStop y
    PeopleSlowdown del collision monitor (lo normal del proyecto).
  * solo_lidar: esas tres cosas apagadas; Nav2 solo usa el LiDAR.
  Los peatones están y se mueven igual en las dos condiciones.
Entre condiciones solo se cambian parámetros dinámicos, sin relanzar nada.

Los tiempos y el timeout van en tiempo de simulación (use_sim_time).
Por tramo guarda: velocidad media del robot con una persona a menos de 1.5 m
delante (la métrica que muestra si reacciona a las personas), resultado,
tiempo, longitud recorrida, distancia mínima a una persona detectada, veces
que se ha parado/frenado por personas, esperas (recuperaciones del árbol de
comportamiento) y choques (bumper).
Salida en ~/ros2_ws/metricas/: experimento_<fecha>.csv (un tramo por fila) y
experimento_<fecha>.md (tabla resumen para la memoria).

Para que un incidente no tire el experimento entero:
  * Si un tramo choca muchas veces (atascado), se cancela.
  * Si un tramo falla, se guarda la posición real del robot (Gazebo) junto a la
    de AMCL, se coloca el robot en el destino de ese tramo (Gazebo + AMCL) y se
    sigue con el siguiente. El tramo cuenta como fallo.
  * Al acabar cada tramo se compara AMCL con la posición real; si se ha ido más
    de 0.5 m, se corrige AMCL antes del siguiente tramo.
Todo queda en las columnas error_amcl_m, recolocado y pos_real del CSV.

Requisitos: simulation_nav2.launch.py y dynamic_perception.launch.py lanzados.
No usar a la vez que nli_parser_node (los dos mandarían metas a Nav2).

Uso:
  ros2 run robotica_inteligente experimentos
  ros2 run robotica_inteligente experimentos --ros-args -p repeticiones:=1
"""
import csv
import math
import os
import time
from datetime import datetime

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener

from robotica_inteligente.utils import gz

from robotica_inteligente.utils.metrics import summary_table
from robotica_inteligente.utils.semantic_map import (default_semantic_map_path,
                                                     load_semantic_map,
                                                     yaw_to_quaternion)

try:
    from irobot_create_msgs.action import Undock
    from irobot_create_msgs.msg import DockStatus, HazardDetection, HazardDetectionVector
except ImportError:
    Undock = DockStatus = HazardDetection = HazardDetectionVector = None
try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:
    CollisionMonitorState = None

FIELDS = ['condicion', 'repeticion', 'tramo', 'origen', 'destino', 'resultado', 'tiempo_s',
          'longitud_m', 'dist_min_persona_m', 'paradas_persona', 'frenadas_persona',
          'esperas', 'choques', 'vel_cerca_persona_m_s', 'muestras_cerca',
          'error_amcl_m', 'recolocado', 'pos_real']
# Persona "cerca y delante": a menos de CERCA_M del robot y dentro de ±CERCA_ANG
# de su dirección de avance. La velocidad del robot en esos momentos mide si
# reacciona a las personas (frena, se para) o sigue igual.
CERCA_M = 1.5
CERCA_ANG = math.radians(60)
MAX_CHOQUES = 6         # choques en un tramo a partir de los que se da por atascado
RELOC_M = 0.5           # error de AMCL (m) a partir del que se corrige
ROBOT_GZ = 'turtlebot4'  # nombre del robot en Gazebo (turtlebot4_spawn)
PARAMS = {
    '/local_costmap/local_costmap': ['people_layer.enabled'],
    '/global_costmap/global_costmap': ['people_layer.enabled'],
    '/collision_monitor': ['PeopleStop.enabled', 'PeopleSlowdown.enabled'],
}


class Nav2Caido(RuntimeError):
    """Nav2 rechaza o aborta las metas al instante: no tiene sentido seguir."""


class ExperimentRunner(Node):
    def __init__(self):
        # Tiempo de simulación: Gazebo suele ir más lento que el tiempo real
        # (RTF < 1) y los tiempos y el timeout deben medirse en tiempo simulado.
        super().__init__('experiment_runner', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL,
                                      True)])
        default_cfg = os.path.join(os.path.dirname(default_semantic_map_path()),
                                   'experimentos.yaml')
        self.declare_parameter('config', default_cfg)
        self.declare_parameter('repeticiones', -1)          # -1 = lo del YAML
        self.declare_parameter('output_dir', os.path.expanduser('~/ros2_ws/metricas'))
        # Segundos (reales) que se espera a que Nav2, AMCL y YOLO estén listos:
        # (así se puede lanzar justo después de la terminal 1)
        self.declare_parameter('espera_nav2', 180.0)
        with open(self.get_parameter('config').value) as f:
            self.cfg = yaml.safe_load(f)
        reps = self.get_parameter('repeticiones').value
        if reps > 0:
            self.cfg['repeticiones'] = reps
        self.frame, self.locations = load_semantic_map()
        for d in self.cfg['ruta']:
            if d not in self.locations:
                raise SystemExit(f'Lugar desconocido en experimentos.yaml: {d}')

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.param_clients = {n: self.create_client(SetParameters, f'{n}/set_parameters')
                              for n in PARAMS}
        self.create_subscription(PoseArray, '/people/poses', self._on_people, 10)
        self.is_docked = None
        if Undock is not None:
            self.undock = ActionClient(self, Undock, 'undock')
            self.create_subscription(DockStatus, 'dock_status',
                                     lambda m: setattr(self, 'is_docked', m.is_docked),
                                     qos_profile_sensor_data)
            self.create_subscription(HazardDetectionVector, '/hazard_detection',
                                     self._on_hazard, qos_profile_sensor_data)
        if CollisionMonitorState is not None:
            self.create_subscription(CollisionMonitorState, 'collision_monitor_state',
                                     self._on_cm, 10)
        self.m = None       # métricas del tramo en curso
        self.robot_xy = None
        self.robot_yaw = None
        self.robot_speed = 0.0
        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)
        self._bumping = False
        self._cm = ''
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped,
                                                     '/initialpose', 10)
        self.clear_clients = [self.create_client(ClearEntireCostmap, s) for s in (
            '/global_costmap/clear_entirely_global_costmap',
            '/local_costmap/clear_entirely_local_costmap')]
        self.world = None
        self.gt_ok = False   # se puede leer y mover el robot en Gazebo

        stamp = f'{datetime.now():%Y%m%d_%H%M%S}'
        out = self.get_parameter('output_dir').value
        os.makedirs(out, exist_ok=True)
        self.csv_path = os.path.join(out, f'experimento_{stamp}.csv')
        self.md_path = os.path.join(out, f'experimento_{stamp}.md')

    # ------------------------------------------------------------ 
    # medidas
    def _on_odom(self, msg):
        t = msg.twist.twist.linear
        self.robot_speed = math.hypot(t.x, t.y)

    def _on_people(self, msg):
        if self.m is None or self.robot_xy is None:
            return
        near_front = False
        for p in msg.poses:
            dx, dy = p.position.x - self.robot_xy[0], p.position.y - self.robot_xy[1]
            d = math.hypot(dx, dy)
            self.m['dist_min_persona_m'] = min(self.m['dist_min_persona_m'], d)
            if d < CERCA_M and self.robot_yaw is not None:
                bearing = math.atan2(dy, dx) - self.robot_yaw
                bearing = math.atan2(math.sin(bearing), math.cos(bearing))
                near_front = near_front or abs(bearing) <= CERCA_ANG
        if near_front:
            self.m['_suma_vel'] += self.robot_speed
            self.m['muestras_cerca'] += 1

    def _on_hazard(self, msg):
        bump = any(h.type == HazardDetection.BUMP for h in msg.detections)
        if bump and not self._bumping and self.m is not None:
            self.m['choques'] += 1
        self._bumping = bump

    def _on_cm(self, msg):
        name = msg.polygon_name if msg.action_type != 0 else ''
        if name != self._cm and self.m is not None:
            if name == 'PeopleStop':
                self.m['paradas_persona'] += 1
            elif name == 'PeopleSlowdown':
                self.m['frenadas_persona'] += 1
        self._cm = name

    def _on_feedback(self, fb_msg):
        fb = fb_msg.feedback
        p = fb.current_pose.pose.position
        xy = (p.x, p.y)
        q = fb.current_pose.pose.orientation
        self.robot_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.m is not None:
            if self.robot_xy is not None:
                self.m['longitud_m'] += math.dist(self.robot_xy, xy)
            self.m['esperas'] = max(self.m['esperas'], fb.number_of_recoveries)
        self.robot_xy = xy

    # -------------------------------------------------------- 
    # utilidades
    def wait(self, fut, timeout, sim_time=False, stop=None):
        """Espera un future. timeout en s reales, o simulados si sim_time.

        Devuelve False si se acaba el tiempo o si stop() se cumple antes."""
        t0 = time.monotonic()
        s0 = self.get_clock().now()
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if stop is not None and stop():
                return False
            if timeout is None:
                continue
            if sim_time:
                elapsed = (self.get_clock().now() - s0).nanoseconds * 1e-9
            else:
                elapsed = time.monotonic() - t0
            if elapsed > timeout:
                return False
        return fut.done()

    def set_condition(self, enabled):
        for node, names in PARAMS.items():
            cli = self.param_clients[node]
            if not cli.wait_for_service(timeout_sec=5.0):
                self.get_logger().warn(f'{node} no responde: no puedo cambiar sus parámetros')
                continue
            req = SetParameters.Request(parameters=[Parameter(
                name=n, value=ParameterValue(type=ParameterType.PARAMETER_BOOL,
                                             bool_value=enabled)) for n in names])
            self.wait(cli.call_async(req), 5.0)

    def ensure_undocked(self):
        t0 = time.monotonic()
        while self.is_docked is None and time.monotonic() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not self.is_docked or Undock is None:
            return
        self.get_logger().info('Desacoplando de la base...')
        if self.undock.wait_for_server(timeout_sec=5.0):
            h = self.undock.send_goal_async(Undock.Goal())
            if self.wait(h, 10.0) and h.result().accepted:
                self.wait(h.result().get_result_async(), 60.0)

    def go(self, name, timeout):
        loc = self.locations[name]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.frame
        goal.pose.pose.position.x, goal.pose.pose.position.y = loc.x, loc.y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = yaw_to_quaternion(loc.yaw)
        h_fut = self.nav.send_goal_async(goal, feedback_callback=self._on_feedback)
        if not self.wait(h_fut, 10.0) or not h_fut.result().accepted:
            return 'rechazada'
        handle = h_fut.result()
        r_fut = handle.get_result_async()
        stuck = lambda: self.m is not None and self.m['choques'] >= MAX_CHOQUES  # noqa: E731
        if not self.wait(r_fut, timeout, sim_time=True, stop=stuck):
            self.wait(handle.cancel_goal_async(), 5.0)
            self.wait(r_fut, 10.0)
            return 'atascado' if stuck() else 'timeout'
        return {GoalStatus.STATUS_SUCCEEDED: 'conseguida', GoalStatus.STATUS_ABORTED: 'abortada',
                GoalStatus.STATUS_CANCELED: 'cancelada'}.get(r_fut.result().status, 'otro')

    # ------------------------------------------- 
    # posición real y recolocación
    def spin_for(self, seconds):
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)

    def amcl_pose(self):
        """(x, y, yaw) del robot según AMCL (TF map -> base_link), o None."""
        try:
            t = self.tf.lookup_transform(self.frame, 'base_link', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def setup_ground_truth(self):
        """Comprueba que se puede leer el robot en Gazebo y que el mapa coincide."""
        self.world = gz.world_name()
        real = gz.model_pose(ROBOT_GZ) if self.world else None
        self.spin_for(2.0)
        est = self.amcl_pose()
        if real is None:
            self.get_logger().warn('No puedo leer la posición del robot en Gazebo: si un tramo '
                                   'falla, el experimento se detendrá.')
            return
        if est is not None and math.dist(real[:2], est[:2]) > 1.0:
            self.get_logger().warn(
                f'AMCL ({est[0]:.2f}, {est[1]:.2f}) y Gazebo ({real[0]:.2f}, {real[1]:.2f}) no '
                'coinciden al empezar: no recolocaré el robot si falla un tramo.')
            return
        self.gt_ok = True
        self.get_logger().info(f'Mundo "{self.world}": si un tramo falla, recolocaré el robot '
                               'y seguiré.')

    def relocalize(self, x, y, yaw):
        """Reinicia AMCL en (x, y, yaw) y limpia los costmaps."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.03
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initialpose_pub.publish(msg)
            self.spin_for(0.5)
        for cli in self.clear_clients:
            if cli.wait_for_service(timeout_sec=2.0):
                self.wait(cli.call_async(ClearEntireCostmap.Request()), 5.0)
        self.spin_for(2.0)

    def check_localization(self):
        """Error de AMCL respecto a Gazebo; si es grande, corrige AMCL."""
        real, est = gz.model_pose(ROBOT_GZ), self.amcl_pose()
        if real is None or est is None:
            return '', ''
        err = math.dist(real[:2], est[:2])
        if err > RELOC_M and self.gt_ok:
            self.get_logger().warn(f'   AMCL desviado {err:.2f} m: lo corrijo con la posición real')
            self.relocalize(real[0], real[1], real[3])
            return round(err, 2), 'amcl'
        return round(err, 2), ''

    def recover(self, target):
        """Tras un fallo: guarda dónde estaba y coloca el robot en target."""
        real, est = gz.model_pose(ROBOT_GZ), self.amcl_pose()
        info = {'pos_real': f'{real[0]:.2f};{real[1]:.2f}' if real else '',
                'error_amcl_m': (round(math.dist(real[:2], est[:2]), 2)
                                 if real and est else ''),
                'recolocado': ''}
        if real and est:
            self.get_logger().warn(f'   Posición real ({real[0]:.2f}, {real[1]:.2f}), AMCL '
                                   f'({est[0]:.2f}, {est[1]:.2f})')
        if not self.gt_ok:
            return info
        loc = self.locations[target]
        if gz.set_model_pose(self.world, ROBOT_GZ, loc.x, loc.y, loc.yaw):
            self.spin_for(1.0)
            self.relocalize(loc.x, loc.y, loc.yaw)
            info['recolocado'] = 'robot'
            self.get_logger().warn(f'   Robot recolocado en {target}; sigo con el experimento')
        else:
            self.get_logger().error('   Gazebo no ha recolocado el robot')
        return info

    # ------------------------------------------------------------ 
    # experimento
    def run(self):
        try:
            self._run()
        except Nav2Caido as e:
            self.get_logger().error(
                f'Experimento detenido: {e}. Nav2 o Gazebo han dejado de funcionar: '
                'mira los errores de la terminal 1 y vuelve a lanzar todo. '
                f'Los tramos anteriores están en {self.csv_path}.')
            self.set_condition(True)

    def wait_until_ready(self, timeout):
        """Espera a Nav2 activo, AMCL localizado y YOLO publicando."""
        t0 = time.monotonic()

        def left():
            return max(0.0, timeout - (time.monotonic() - t0))

        if not self.nav.wait_for_server(timeout_sec=left()):
            self.get_logger().error('Nav2 no está lanzado.')
            return False
        state_cli = self.create_client(GetState, '/bt_navigator/get_state')
        active = False
        while rclpy.ok() and left() > 0 and not active:
            if state_cli.wait_for_service(timeout_sec=1.0):
                fut = state_cli.call_async(GetState.Request())
                if self.wait(fut, 5.0):
                    active = fut.result().current_state.id == 3     # ACTIVE
            if not active:
                self.spin_for(1.0)
        if not active:
            self.get_logger().error('Nav2 no ha llegado a activarse.')
            return False
        while rclpy.ok() and left() > 0 and self.amcl_pose() is None:
            self.spin_for(0.5)
        while (rclpy.ok() and min(left(), 60.0 - (time.monotonic() - t0)) > 0
               and self.count_publishers('/people/poses') == 0):
            self.spin_for(1.0)
        if self.count_publishers('/people/poses') == 0:
            self.get_logger().warn('dynamic_obstacle_node no está lanzado: no habrá distancias '
                                   'a personas ni capa de personas.')
        self.get_logger().info('Nav2, AMCL y percepción listos.')
        return True

    def _run(self):
        if not self.wait_until_ready(float(self.get_parameter('espera_nav2').value)):
            return
        self.ensure_undocked()
        self.setup_ground_truth()
        rows = []
        with open(self.csv_path, 'w', newline='') as f:
            csv.writer(f).writerow(FIELDS)
        ruta = self.cfg['ruta']
        timeout = float(self.cfg.get('timeout_tramo', 300))
        for cond, enabled in self.cfg['condiciones'].items():
            self.get_logger().info(f'=== Condición "{cond}" (medidas para personas: {enabled})')
            self.set_condition(bool(enabled))
            for rep in range(1, int(self.cfg['repeticiones']) + 1):
                origen = 'inicio'
                for k, destino in enumerate(ruta, 1):
                    self.m = {'condicion': cond, 'repeticion': rep, 'tramo': k,
                              'origen': origen, 'destino': destino, 'longitud_m': 0.0,
                              'dist_min_persona_m': math.inf, 'paradas_persona': 0,
                              'frenadas_persona': 0, 'esperas': 0, 'choques': 0,
                              '_suma_vel': 0.0, 'muestras_cerca': 0}
                    self.get_logger().info(f'[{cond} {rep}/{self.cfg["repeticiones"]}] '
                                           f'{origen} -> {destino}')
                    t0 = self.get_clock().now()
                    res = self.go(destino, timeout)
                    dt = (self.get_clock().now() - t0).nanoseconds * 1e-9
                    if res == 'rechazada' or (res == 'abortada' and dt < 2.0):
                        if not self.gt_ok:
                            raise Nav2Caido(f'Nav2 {res} la meta a {destino} al instante')
                        # Suele ser AMCL dentro de un obstáculo: recolocar y reintentar
                        self.get_logger().warn(f'   Meta {res} al instante: recoloco y reintento')
                        self.m['_extra'] = self.recover(origen)
                        t0 = self.get_clock().now()
                        res = self.go(destino, timeout)
                        dt = (self.get_clock().now() - t0).nanoseconds * 1e-9
                        if res == 'rechazada' or (res == 'abortada' and dt < 2.0):
                            raise Nav2Caido(f'Nav2 {res} la meta a {destino} al instante')
                    m, self.m = self.m, None
                    extra = m.pop('_extra', None)
                    m['resultado'] = res
                    m['tiempo_s'] = round((self.get_clock().now() - t0).nanoseconds * 1e-9, 1)
                    m['longitud_m'] = round(m['longitud_m'], 2)
                    m['dist_min_persona_m'] = ('' if math.isinf(m['dist_min_persona_m'])
                                               else round(m['dist_min_persona_m'], 2))
                    suma = m.pop('_suma_vel')
                    m['vel_cerca_persona_m_s'] = (round(suma / m['muestras_cerca'], 3)
                                                  if m['muestras_cerca'] else '')
                    if res == 'conseguida':
                        m['error_amcl_m'], m['recolocado'] = self.check_localization()
                        m['pos_real'] = ''
                    else:
                        m.update(self.recover(destino))
                    if extra and extra['recolocado'] and not m['recolocado']:
                        m['recolocado'] = 'robot'
                    with open(self.csv_path, 'a', newline='') as f:
                        csv.DictWriter(f, FIELDS).writerow(m)
                    rows.append(m)
                    self.get_logger().info(
                        f'   {res}: {m["tiempo_s"]} s, {m["longitud_m"]} m, persona más '
                        f'cercana {m["dist_min_persona_m"] or "-"} m, paradas '
                        f'{m["paradas_persona"]}, velocidad con persona delante '
                        f'{m["vel_cerca_persona_m_s"] or "-"} m/s, choques {m["choques"]}')
                    origen = destino
                    if res != 'conseguida' and m['recolocado'] != 'robot':
                        break       # el siguiente tramo no empezaría donde toca
                if origen != 'inicio':
                    self.get_logger().info('Volviendo a inicio para la siguiente repetición')
                    back = self.go('inicio', timeout)
                    if back != 'conseguida':
                        if not self.recover('inicio')['recolocado']:
                            raise Nav2Caido(f'no he podido volver a inicio ({back})')
        self.set_condition(True)    # dejar el sistema como estaba
        self.write_summary(rows)

    def write_summary(self, rows):
        text = (f'# Experimento de evitación de peatones ({datetime.now():%Y-%m-%d %H:%M})\n\n'
                f'Ruta: inicio -> {" -> ".join(self.cfg["ruta"])}, '
                f'{self.cfg["repeticiones"]} repeticiones por condición.\n\n'
                + summary_table(rows, list(self.cfg['condiciones']))
                + f'\n\nDetalle por tramo: {os.path.basename(self.csv_path)}\n')
        with open(self.md_path, 'w') as f:
            f.write(text)
        print('\n' + text)
        print(f'Guardado en {self.md_path}')


def main(args=None):
    rclpy.init(args=args)
    node = ExperimentRunner()
    try:
        node.run()
    except KeyboardInterrupt:
        # Con Ctrl+C en un launch, ROS ya se está cerrando: si Nav2 sigue vivo
        # se restauran los parámetros, y si no, no hay nada que restaurar.
        try:
            node.get_logger().info('Experimento interrumpido; se restauran los parámetros.')
            node.set_condition(True)
        except Exception:
            pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
