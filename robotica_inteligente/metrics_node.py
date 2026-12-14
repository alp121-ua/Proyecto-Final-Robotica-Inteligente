#!/usr/bin/env python3
"""Registra métricas de cada navegación en un CSV (métricas 3 del README).

Por cada meta de /navigate_to_pose (venga del NLI, de go_to o de RViz):
  resultado, duración, longitud recorrida, distancia mínima a una persona
  detectada, distancia mínima a cualquier obstáculo según el LiDAR y número
  de choques (bumper del Create 3).

Uso:
  ros2 run robotica_inteligente metrics_node --ros-args -p etiqueta:=esc1_con_capa
El CSV se guarda en ~/ros2_ws/metricas/ (parámetro output_dir).
"""
import csv
import json
import math
import os
from datetime import datetime

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

try:
    from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
except ImportError:  # fuera del TurtleBot 4
    HazardDetection = HazardDetectionVector = None

_END = {GoalStatus.STATUS_SUCCEEDED: 'conseguida', GoalStatus.STATUS_ABORTED: 'abortada',
        GoalStatus.STATUS_CANCELED: 'cancelada'}
FIELDS = ['etiqueta', 'goal_id', 'destino', 'resultado', 'duracion_s', 'longitud_m',
          'dist_min_persona_m', 'dist_min_obstaculo_m', 'choques', 'inicio_x', 'inicio_y',
          'fin_x', 'fin_y']


class MetricsNode(Node):
    def __init__(self):
        super().__init__('metrics_node')
        self.declare_parameter('etiqueta', '')
        self.declare_parameter('output_dir', os.path.expanduser('~/ros2_ws/metricas'))
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('map_frame', 'map')
        self.label = self.get_parameter('etiqueta').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.map_frame = self.get_parameter('map_frame').value

        out_dir = self.get_parameter('output_dir').value
        os.makedirs(out_dir, exist_ok=True)
        self.csv_path = os.path.join(
            out_dir, f'metricas_{datetime.now():%Y%m%d_%H%M%S}'
                     f'{"_" + self.label if self.label else ""}.csv')
        with open(self.csv_path, 'w', newline='') as f:
            csv.writer(f).writerow(FIELDS)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self._on_status, 10)
        self.create_subscription(String, '/nli/feedback', self._on_nli, 10)
        self.create_subscription(PoseArray, '/people/poses', self._on_people, 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        if HazardDetectionVector is not None:
            self.create_subscription(HazardDetectionVector, '/hazard_detection',
                                     self._on_hazard, qos_profile_sensor_data)
        self.create_timer(0.1, self._sample_pose)

        self.active = {}          # goal_id -> dict de métricas
        self.finished = set()
        self.next_destino = ''
        self.pose = None
        self.rows = []
        self.get_logger().info(f'Guardando métricas en {self.csv_path}')

    # --------------------------------------------------------- 
    # entradas
    def _on_nli(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        if ev.get('evento') == 'meta_enviada':
            self.next_destino = ev.get('destino', '')

    def _on_status(self, msg):
        for st in msg.status_list:
            gid = bytes(st.goal_info.goal_id.uuid).hex()[:8]
            if gid in self.finished:
                continue
            if st.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING) \
                    and gid not in self.active:
                self.active[gid] = {
                    'goal_id': gid, 'destino': self.next_destino, 'resultado': '',
                    't0': self.get_clock().now(), 'longitud_m': 0.0,
                    'dist_min_persona_m': math.inf, 'dist_min_obstaculo_m': math.inf,
                    'choques': 0, 'start': self.pose, 'last': self.pose}
                self.next_destino = ''
                self.get_logger().info(f'Meta {gid} ({self.active[gid]["destino"] or "?"}) iniciada')
            elif st.status in _END and gid in self.active:
                self._close(gid, _END[st.status])

    def _sample_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.robot_frame, Time())
        except TransformException:
            return
        self.pose = (t.transform.translation.x, t.transform.translation.y)
        for m in self.active.values():
            if m['start'] is None:
                m['start'] = self.pose
            if m['last'] is not None:
                m['longitud_m'] += math.dist(m['last'], self.pose)
            m['last'] = self.pose

    def _on_people(self, msg):
        if self.pose is None or not self.active:
            return
        for p in msg.poses:
            d = math.dist(self.pose, (p.position.x, p.position.y))
            for m in self.active.values():
                m['dist_min_persona_m'] = min(m['dist_min_persona_m'], d)

    def _on_scan(self, msg):
        if not self.active:
            return
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if valid:
            d = min(valid)
            for m in self.active.values():
                m['dist_min_obstaculo_m'] = min(m['dist_min_obstaculo_m'], d)

    def _on_hazard(self, msg):
        if any(h.type == HazardDetection.BUMP for h in msg.detections):
            for m in self.active.values():
                # cuenta flancos: un choque = un periodo continuo de contacto
                if not m.get('_bumping'):
                    m['choques'] += 1
                m['_bumping'] = True
        else:
            for m in self.active.values():
                m['_bumping'] = False

    # ---------------------------------------------------------- 
    # salida
    def _close(self, gid, result):
        m = self.active.pop(gid)
        self.finished.add(gid)
        dur = (self.get_clock().now() - m['t0']).nanoseconds * 1e-9
        start, end = m['start'] or (math.nan, math.nan), self.pose or (math.nan, math.nan)
        row = {
            'etiqueta': self.label, 'goal_id': gid, 'destino': m['destino'],
            'resultado': result, 'duracion_s': round(dur, 2),
            'longitud_m': round(m['longitud_m'], 2),
            'dist_min_persona_m': _fmt(m['dist_min_persona_m']),
            'dist_min_obstaculo_m': _fmt(m['dist_min_obstaculo_m']),
            'choques': m['choques'],
            'inicio_x': _fmt(start[0]), 'inicio_y': _fmt(start[1]),
            'fin_x': _fmt(end[0]), 'fin_y': _fmt(end[1]),
        }
        with open(self.csv_path, 'a', newline='') as f:
            csv.DictWriter(f, FIELDS).writerow(row)
        self.rows.append(row)
        self.get_logger().info(
            f'Meta {gid} ({row["destino"] or "?"}) {result}: {row["duracion_s"]} s, '
            f'{row["longitud_m"]} m, persona más cercana {row["dist_min_persona_m"]} m, '
            f'obstáculo más cercano {row["dist_min_obstaculo_m"]} m, choques {row["choques"]}')

    def summary(self):
        if not self.rows:
            return
        ok = sum(r['resultado'] == 'conseguida' for r in self.rows)
        crashes = sum(r['choques'] for r in self.rows)
        print(f'\nResumen: {ok}/{len(self.rows)} metas conseguidas, {crashes} choques. '
              f'CSV: {self.csv_path}')


def _fmt(v):
    return '' if v is None or (isinstance(v, float) and not math.isfinite(v)) else round(v, 3)


def main(args=None):
    rclpy.init(args=args)
    node = MetricsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
