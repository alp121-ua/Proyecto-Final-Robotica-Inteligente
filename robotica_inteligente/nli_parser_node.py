#!/usr/bin/env python3
"""Nodo NLI: órdenes en lenguaje natural -> navegación con Nav2.

Interpretación: LLM local (Ollama, modelo qwen2.5:3b por defecto) con el
parser de reglas como respaldo (utils/llm.py: interpret). "Parar" se resuelve
siempre al instante con las reglas.

Entradas de texto (las dos a la vez):
  * Terminal interactivo (si se lanza con `ros2 run` en una terminal).
  * Tópico /nli/command (std_msgs/String), p. ej.:
      ros2 topic pub --once /nli/command std_msgs/msg/String "{data: 've a la zona de carga'}"

Salidas:
  * Acciones /navigate_to_pose (Nav2), /undock y /dock (Create 3).
  * /nli/feedback (std_msgs/String): eventos en JSON para metrics_node.
  * /nli/lugares y /nli/plan (MarkerArray): destinos y ruta de la orden en RViz.

Parámetros:
  semantic_map_file  YAML de lugares (por defecto el del paquete)
  llm                usar el LLM (true por defecto; si no está, reglas)
  llm_url            servidor Ollama (http://localhost:11434)
  llm_model          modelo (qwen2.5:3b)
  llm_timeout        segundos máximos de espera al LLM (8)
  llm_autostart      arrancar `ollama serve` si no está corriendo (true)
  interactive        leer de la terminal (true si hay TTY)
"""
import json
import queue
import sys
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray

try:  # base de carga del Create 3 (viene con el TurtleBot 4)
    from irobot_create_msgs.action import Dock, Undock
    from irobot_create_msgs.msg import DockStatus
except ImportError:
    Dock = Undock = DockStatus = None
try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:
    CollisionMonitorState = None

from robotica_inteligente.utils.llm import LlmParser, interpret
from robotica_inteligente.utils.nlu import (CANCEL, LIST, NAVIGATE, STATUS,
                                            CommandParser)
from robotica_inteligente.utils.semantic_map import (load_semantic_map,
                                                     yaw_to_quaternion)

_STATUS_TXT = {
    GoalStatus.STATUS_SUCCEEDED: 'conseguida',
    GoalStatus.STATUS_ABORTED: 'abortada',
    GoalStatus.STATUS_CANCELED: 'cancelada',
}
MAX_RECOVERIES = 30   # igual que number_of_retries en config/bt_esperar_personas.xml


class NliParserNode(Node):
    def __init__(self):
        super().__init__('nli_parser_node')
        self.declare_parameter('semantic_map_file', '')
        self.declare_parameter('llm', True)
        self.declare_parameter('llm_url', 'http://localhost:11434')
        self.declare_parameter('llm_model', 'qwen2.5:3b')
        self.declare_parameter('llm_timeout', 8.0)
        self.declare_parameter('llm_autostart', True)
        self.declare_parameter('interactive', sys.stdin.isatty())
        self.declare_parameter('people_layer_name', 'people_layer')
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        path = g('semantic_map_file') or None
        self.frame, self.locations = load_semantic_map(path)
        self.rules = CommandParser(self.locations)
        self.llm = None                      # se asigna cuando el modelo está cargado
        self.people_layer = g('people_layer_name')

        # --- acciones y tópicos
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.feedback_pub = self.create_publisher(String, '/nli/feedback', 10)
        self.places_pub = self.create_publisher(MarkerArray, '/nli/lugares', 1)
        self.plan_pub = self.create_publisher(MarkerArray, '/nli/plan', 1)
        self.create_subscription(String, '/nli/command', self._on_topic_command, 10)
        self.is_docked = None
        if Undock is not None:
            self.undock_client = ActionClient(self, Undock, 'undock')
            self.dock_client = ActionClient(self, Dock, 'dock')
            self.create_subscription(DockStatus, 'dock_status', self._on_dock_status,
                                     qos_profile_sensor_data)
        if CollisionMonitorState is not None:
            self.create_subscription(CollisionMonitorState, 'collision_monitor_state',
                                     self._on_collision_state, 10)

        # --- estado de la orden en curso
        self.pending = []           # destinos que faltan
        self.current = None         # destino en curso
        self.dock_after = False     # acoplarse al terminar
        self.goal_handle = None
        self.last_distance = None
        self.robot_xy = None
        self._busy = None           # 'desacoplando' | 'acoplando' | None
        self._advance_after_cancel = False
        self._recoveries = 0
        self._cm_state = ''
        self._last_fb_print = 0.0
        self._last_plan_pub = 0.0
        self._param_clients = {}

        # --- colas: entrada de texto -> intérprete (hilo) -> ejecución (timer)
        self.raw_q = queue.Queue()
        self.result_q = queue.Queue()
        threading.Thread(target=self._parse_worker, daemon=True).start()
        self.create_timer(0.1, self._drain_results)
        self.create_timer(2.0, self._publish_places)

        if g('llm'):
            threading.Thread(target=self._init_llm, daemon=True).start()
        else:
            self._say('LLM desactivado (llm:=false): uso el parser de reglas.')
        self._say(f'Lugares: {", ".join(self.locations)}')
        if g('interactive'):
            threading.Thread(target=self._stdin_loop, daemon=True).start()

    # ------------------------------------------------------------------ 
    # LLM
    def _init_llm(self):
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        llm = LlmParser(self.locations, g('llm_url'), g('llm_model'), float(g('llm_timeout')))
        ok, msg = llm.ensure_server(autostart=bool(g('llm_autostart')))
        self._say(f'LLM: {msg}')
        if not ok:
            self._say('LLM no disponible: uso el parser de reglas.')
            return
        if not llm.has_model():
            self._say(f'LLM: falta el modelo {llm.model}. Dentro del contenedor: '
                      f'ollama pull {llm.model}. Mientras tanto uso reglas.')
            return
        self._say(f'LLM: cargando {llm.model} en memoria (la primera vez tarda)...')
        t0 = time.monotonic()
        if llm.warmup():
            self.llm = llm
            self._say(f'LLM listo ({llm.model}, {time.monotonic() - t0:.1f} s). '
                      'Las reglas quedan de respaldo.')
        else:
            self._say('LLM: el modelo no responde; uso reglas.')

    # -------------------------------------------------------------- 
    # entradas
    def _stdin_loop(self):
        print('\nEscribe una orden (ej. "ve a la zona de carga y luego vuelve a cargar").'
              ' "lugares" lista destinos, "para" cancela, Ctrl+C sale.\n', flush=True)
        while rclpy.ok():
            try:
                line = input('robot> ')
            except (EOFError, KeyboardInterrupt):
                break
            if line.strip():
                self._submit(line.strip())

    def _on_topic_command(self, msg):
        self._submit(msg.data)

    def _submit(self, text):
        quick = self.rules.parse(text)
        if quick.intent == CANCEL:          # parar no espera al LLM
            self.result_q.put((text, quick))
        else:
            self.raw_q.put(text)

    def _parse_worker(self):
        while True:
            text = self.raw_q.get()
            self.result_q.put((text, interpret(text, self.rules, self.llm)))

    def _drain_results(self):
        while not self.result_q.empty():
            text, res = self.result_q.get()
            self.execute(text, res)

    # ---------------------------------------------------------------- 
    # lógica
    def execute(self, text, res):
        self._emit('orden', texto=text, **res.to_dict())
        if res.intent == CANCEL:
            self.pending.clear()
            self.dock_after = False
            self._cancel()
        elif res.intent == LIST:
            for name, loc in self.locations.items():
                extra = f' ({", ".join(loc.aliases[:3])})' if loc.aliases else ''
                self._say(f'  - {name}{extra}')
            self._say('  También: "vuelve a la base y cárgate", "para", "dónde estás".')
        elif res.intent == STATUS:
            self._report_status()
        elif res.intent == NAVIGATE:
            if self.is_docked and res.dock and res.destinations == [self.rules.default_return]:
                self._say('Ya estoy acoplado en la base cargando.')
                return
            self._ensure_people_safety()
            extra = ' y me acoplo para cargar' if res.dock else ''
            self._say(f'Entendido [{res.method}]: {" -> ".join(res.destinations)}{extra}')
            self.pending = list(res.destinations)
            self.dock_after = res.dock
            if self._busy:
                pass                        # al acabar el (des)acople se sigue
            elif self.goal_handle is not None:
                self._cancel(then_next=True)
            else:
                self._next_goal()
            self._publish_plan(force=True)
        elif res.ambiguous:
            self._say(f'No sé a cuál te refieres: {", ".join(res.ambiguous)}. Sé más concreto.')
        else:
            self._say(f'No he entendido la orden [{res.method}]. '
                      'Escribe "lugares" para ver los destinos.')

    def _report_status(self):
        if self._busy:
            self._say(f'Estoy {self._busy}.')
        elif self.current:
            dist = f', faltan {self.last_distance:.1f} m' if self.last_distance else ''
            self._say(f'Voy a "{self.current}"{dist}. Pendientes: {self.pending or "ninguno"}'
                      f'{" y después cargo" if self.dock_after else ""}')
        else:
            docked = ' (acoplado en la base)' if self.is_docked else ''
            self._say(f'Estoy parado esperando órdenes{docked}.')

    def _next_goal(self):
        if self._undock_if_needed():
            return                          # _on_undocked vuelve a llamar aquí
        if not self.pending:
            self.current = None
            self._publish_plan(force=True)
            if self.dock_after:
                self.dock_after = False
                self._start_dock()
            return
        name = self.pending.pop(0)
        loc = self.locations[name]
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self._say('Nav2 no responde (¿está lanzado y localizado?). Orden descartada.')
            self.pending.clear()
            self.dock_after = False
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.frame   # stamp 0 -> última TF
        goal.pose.pose.position.x = loc.x
        goal.pose.pose.position.y = loc.y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = yaw_to_quaternion(loc.yaw)
        self.current = name
        self.last_distance = None
        self._recoveries = 0
        self._emit('meta_enviada', destino=name, x=loc.x, y=loc.y, yaw=loc.yaw)
        self._say(f'Navegando a "{name}" ({loc.x:.2f}, {loc.y:.2f})')
        fut = self.nav_client.send_goal_async(goal, feedback_callback=self._on_feedback)
        fut.add_done_callback(self._on_goal_response)
        self._publish_plan(force=True)

    def _on_goal_response(self, fut):
        handle = fut.result()
        if not handle.accepted:
            self._say(f'Nav2 ha rechazado la meta "{self.current}".')
            self._emit('resultado', destino=self.current, estado='rechazada')
            self.current = None
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_feedback(self, fb_msg):
        fb = fb_msg.feedback
        self.last_distance = fb.distance_remaining
        p = fb.current_pose.pose.position
        self.robot_xy = (p.x, p.y)
        if fb.number_of_recoveries > self._recoveries:
            self._recoveries = fb.number_of_recoveries
            self._say(f'Camino bloqueado hacia "{self.current}": espero a que se libere '
                      f'(intento {self._recoveries}/{MAX_RECOVERIES}).')
            self._emit('esperando', destino=self.current, intento=self._recoveries)
        now = time.monotonic()
        if now - self._last_fb_print > 5.0:
            self._last_fb_print = now
            self.get_logger().info(f'"{self.current}": faltan {fb.distance_remaining:.1f} m')
        self._publish_plan()

    def _on_result(self, fut):
        status = fut.result().status
        txt = _STATUS_TXT.get(status, f'estado {status}')
        name = self.current
        self.goal_handle = None
        self._emit('resultado', destino=name, estado=txt)
        self._say(f'Meta "{name}": {txt}.')
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._next_goal()
        elif status == GoalStatus.STATUS_CANCELED and self._advance_after_cancel:
            self._advance_after_cancel = False
            self._next_goal()
        else:
            if status == GoalStatus.STATUS_ABORTED:
                self._say('No he podido llegar: el paso ha seguido bloqueado demasiado tiempo.')
            if self.pending:
                self._say(f'Descarto el resto de destinos: {self.pending}')
            self.pending.clear()
            self.dock_after = False
            self.current = None
            self._publish_plan(force=True)

    def _cancel(self, then_next=False):
        if self._busy and not then_next:
            self._say(f'Estoy {self._busy}; cuando termine me quedo parado.')
            return
        if self.goal_handle is None:
            if not then_next:
                self._say('No hay ninguna navegación en curso.')
            return
        self._advance_after_cancel = then_next
        self.goal_handle.cancel_goal_async()
        if not then_next:
            self._say('Parando.')

    # ------------------------------------------------- 
    # base de carga (Create 3)
    def _on_dock_status(self, msg):
        self.is_docked = msg.is_docked

    def _undock_if_needed(self):
        """El robot aparece acoplado mirando a la base: hay que salir antes de navegar."""
        if Undock is None or not self.is_docked or not self.pending:
            return False
        if self._busy:
            return True
        if not self.undock_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('Acoplado y sin servidor /undock; intento navegar igualmente.')
            return False
        self._busy = 'desacoplándome de la base'
        self._say('Estoy en la base de carga: me desacoplo antes de salir...')
        self._emit('desacoplando')
        self.undock_client.send_goal_async(Undock.Goal()).add_done_callback(
            lambda f: self._on_dock_accepted(f, self._on_undocked))
        return True

    def _on_undocked(self, status):
        self._busy = None
        self.is_docked = False
        self._say('Desacoplado.' if status == GoalStatus.STATUS_SUCCEEDED
                  else f'Desacople terminado con estado {status}; sigo igualmente.')
        self._next_goal()

    def _start_dock(self):
        if Dock is None or not self.dock_client.wait_for_server(timeout_sec=2.0):
            self._say('No hay servidor /dock: me quedo delante de la base.')
            return
        self._busy = 'acoplándome a la base'
        self._say('Delante de la base: me acoplo para cargar...')
        self._emit('acoplando')
        self.dock_client.send_goal_async(Dock.Goal()).add_done_callback(
            lambda f: self._on_dock_accepted(f, self._on_docked))

    def _on_docked(self, status):
        self._busy = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.is_docked = True
            self._say('Acoplado: cargando batería.')
            self._emit('resultado', destino='base_de_carga', estado='conseguida')
        else:
            self._say(f'No he podido acoplarme (estado {status}).')
            self._emit('resultado', destino='base_de_carga', estado='abortada')
        if self.pending:                    # llegó otra orden mientras se acoplaba
            self._next_goal()

    def _on_dock_accepted(self, fut, done_cb):
        handle = fut.result()
        if not handle.accepted:
            done_cb(GoalStatus.STATUS_ABORTED)
            return
        handle.get_result_async().add_done_callback(lambda r: done_cb(r.result().status))

    # ---------------------------------------------------- 
    # seguridad personas
    def _on_collision_state(self, msg):
        if self.current is None:
            return
        name = msg.polygon_name if msg.action_type != 0 else ''
        if name == self._cm_state:
            return
        self._cm_state = name
        if name == 'PeopleStop':
            self._say('Persona justo delante: me paro hasta que se aparte.')
        elif name == 'PeopleSlowdown':
            self._say('Persona cerca: reduzco la velocidad.')
        elif name == '':
            self._say('Paso libre: continúo.')
        self._emit('seguridad', zona=name or 'libre')

    def _ensure_people_safety(self):
        """La capa de personas y las zonas del collision monitor van siempre activas.

        Se reactivan por si un experimento las apagó.
        """
        params = {
            '/local_costmap/local_costmap': [f'{self.people_layer}.enabled'],
            '/global_costmap/global_costmap': [f'{self.people_layer}.enabled'],
            '/collision_monitor': ['PeopleStop.enabled', 'PeopleSlowdown.enabled'],
        }
        for node, names in params.items():
            if node not in self._param_clients:
                self._param_clients[node] = self.create_client(
                    SetParameters, f'{node}/set_parameters')
            cli = self._param_clients[node]
            if cli.service_is_ready():
                cli.call_async(SetParameters.Request(parameters=[
                    Parameter(name=n, value=ParameterValue(
                        type=ParameterType.PARAMETER_BOOL, bool_value=True)) for n in names]))
        if self.count_publishers('/people/cloud') == 0:
            self.get_logger().warn(
                'Nadie publica /people/cloud: el robot no ve a las personas. Lanza: '
                'ros2 launch robotica_inteligente dynamic_perception.launch.py',
                throttle_duration_sec=30.0)

    # --------------------------------------------------------------- 
    # RViz
    def _publish_places(self):
        arr = MarkerArray()
        header = Header(frame_id=self.frame)
        for i, (name, loc) in enumerate(self.locations.items()):
            m = Marker(header=header, ns='lugares', id=2 * i, type=Marker.CYLINDER,
                       action=Marker.ADD)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = loc.x, loc.y, 0.02
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.45
            m.scale.z = 0.04
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.7, 0.2, 0.8
            t = Marker(header=header, ns='lugares_nombre', id=2 * i + 1,
                       type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, text=name)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = loc.x, loc.y, 0.6
            t.pose.orientation.w = 1.0
            t.scale.z = 0.45
            t.color.r, t.color.g, t.color.b, t.color.a = 0.0, 0.45, 0.1, 1.0
            arr.markers += [m, t]
        self.places_pub.publish(arr)

    def _publish_plan(self, force=False):
        now = time.monotonic()
        if not force and now - self._last_plan_pub < 0.5:
            return
        self._last_plan_pub = now
        header = Header(frame_id=self.frame)
        arr = MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)])
        route = ([self.current] if self.current else []) + list(self.pending)
        if route:
            line = Marker(header=header, ns='plan', id=0, type=Marker.LINE_STRIP,
                          action=Marker.ADD)
            line.pose.orientation.w = 1.0
            line.scale.x = 0.08
            line.color.r, line.color.g, line.color.b, line.color.a = 1.0, 0.55, 0.0, 0.9
            if self.robot_xy is not None:
                line.points.append(Point(x=self.robot_xy[0], y=self.robot_xy[1], z=0.05))
            for k, name in enumerate(route):
                loc = self.locations[name]
                line.points.append(Point(x=loc.x, y=loc.y, z=0.05))
                n = Marker(header=header, ns='plan_orden', id=k + 1,
                           type=Marker.TEXT_VIEW_FACING, action=Marker.ADD,
                           text=str(k + 1) + (' (cargar)' if self.dock_after
                                              and k == len(route) - 1 else ''))
                n.pose.position.x, n.pose.position.y, n.pose.position.z = loc.x, loc.y, 1.1
                n.pose.orientation.w = 1.0
                n.scale.z = 0.6
                n.color.r, n.color.g, n.color.b, n.color.a = 1.0, 0.45, 0.0, 1.0
                arr.markers.append(n)
            if len(line.points) >= 2:
                arr.markers.append(line)
            cur = self.locations[route[0]]
            ring = Marker(header=header, ns='plan_actual', id=100, type=Marker.CYLINDER,
                          action=Marker.ADD)
            ring.pose.position.x, ring.pose.position.y, ring.pose.position.z = cur.x, cur.y, 0.03
            ring.pose.orientation.w = 1.0
            ring.scale.x = ring.scale.y = 0.8
            ring.scale.z = 0.02
            ring.color.r, ring.color.g, ring.color.b, ring.color.a = 1.0, 0.55, 0.0, 0.5
            ring.lifetime = Duration(seconds=0).to_msg()
            arr.markers.append(ring)
        self.plan_pub.publish(arr)

    # --------------------------------------------------------------- 
    # salida
    def _say(self, txt):
        self.get_logger().info(txt)

    def _emit(self, event, **data):
        data['evento'] = event
        data['t'] = self.get_clock().now().nanoseconds * 1e-9
        self.feedback_pub.publish(String(data=json.dumps(data, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = NliParserNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
