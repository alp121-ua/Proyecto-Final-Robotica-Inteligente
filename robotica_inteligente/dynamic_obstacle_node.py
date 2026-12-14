#!/usr/bin/env python3
"""Detección de peatones con YOLOv8 + profundidad + TF2 -> capa de costmap.

Pipeline:
  /oakd/rgb/preview/image_raw  ┐
  /oakd/rgb/preview/depth      ├─ sincronizados ─> YOLOv8 (clase person)
  /oakd/rgb/preview/camera_info┘                    │
                                   profundidad robusta del torso + K
                                                    │  punto 3D en frame óptico
                                   TF2 (óptico -> map)
                                                    │
     /people/poses (PoseArray, map)    /people/markers (MarkerArray, map)
     /people/cloud (PointCloud2, óptico) -> people_layer de los costmaps Nav2
     /people/debug_image (Image con las cajas)

Requisitos (dentro del contenedor):
  pip3 install --break-system-packages ultralytics "numpy<2"
"""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from robotica_inteligente.utils.tracking import PeopleTracker
from robotica_inteligente.utils.vision import (backproject, depth_to_meters,
                                               far_clear_points, half_fov,
                                               image_to_numpy,
                                               inverse_transform_point,
                                               people_cloud_points,
                                               person_depth, to_bgr,
                                               transform_point)

try:
    import cv2
except ImportError:  # el debug_image se publica sin dibujar las cajas
    cv2 = None


def make_cloud(points, header):
    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = int(points.shape[0])
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate('xyz')]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    msg.data = points.astype(np.float32).tobytes()
    return msg


class DynamicObstacleNode(Node):
    def __init__(self):
        super().__init__('dynamic_obstacle_node')
        p = self.declare_parameter
        p('image_topic', '/oakd/rgb/preview/image_raw')
        p('depth_topic', '/oakd/rgb/preview/depth')
        p('camera_info_topic', '/oakd/rgb/preview/camera_info')
        p('camera_frame', 'oakd_rgb_camera_optical_frame')
        p('target_frame', 'map')
        p('model', 'yolov8n.pt')
        p('device', 'auto')             # auto | cpu | cuda:0
        p('confidence', 0.45)
        p('person_radius', 0.40)        # "espacio personal" que se marca en el costmap
        p('body_offset', 0.15)          # del borde visible al centro del cuerpo (m)
        p('max_range', 5.0)             # más allá no se marca
        p('clear_range', 6.0)           # radio del abanico de limpieza
        p('far_clear_range', 15.0)      # radio del anillo de limpieza lejana (global)
        p('far_clear_period', 1.0)      # s entre anillos de limpieza lejana
        p('max_rate', 10.0)             # Hz máximos de inferencia
        p('predict_horizon', 1.5)       # s hacia delante que se marca el camino de cada persona
        p('predict_step', 0.5)          # s entre posiciones predichas
        p('predict_radius', 0.30)       # radio de los discos de posiciones futuras
        p('publish_debug_image', True)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.camera_frame = g('camera_frame')
        self.target_frame = g('target_frame')
        self.conf = float(g('confidence'))
        self.radius = float(g('person_radius'))
        self.body_offset = float(g('body_offset'))
        self.max_range = float(g('max_range'))
        self.clear_range = float(g('clear_range'))
        self.far_clear = far_clear_points(float(g('far_clear_range')))
        self.far_clear_period = float(g('far_clear_period'))
        self._last_far = 0.0
        self.min_period = 1.0 / max(0.1, float(g('max_rate')))
        self.debug = bool(g('publish_debug_image'))
        self.horizon = float(g('predict_horizon'))
        self.pred_step = float(g('predict_step'))
        self.pred_radius = float(g('predict_radius'))
        self.tracker = PeopleTracker()

        try:
            from ultralytics import YOLO
        except ImportError as e:
            raise SystemExit(
                'Falta ultralytics. Dentro del contenedor: '
                'pip3 install --break-system-packages ultralytics "numpy<2"') from e
        self.model = YOLO(g('model'))
        self.device = None if g('device') in ('', 'auto') else g('device')
        self.get_logger().info(f'Modelo {g("model")} cargado (device={self.device or "auto"})')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.K = None
        self.img_w = None
        self.create_subscription(CameraInfo, g('camera_info_topic'), self._on_info,
                                 qos_profile_sensor_data)
        img_sub = Subscriber(self, Image, g('image_topic'), qos_profile=qos_profile_sensor_data)
        dep_sub = Subscriber(self, Image, g('depth_topic'), qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([img_sub, dep_sub], queue_size=5, slop=0.1)
        self.sync.registerCallback(self._on_images)

        self.pub_poses = self.create_publisher(PoseArray, '/people/poses', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/people/markers', 10)
        self.pub_cloud = self.create_publisher(PointCloud2, '/people/cloud', 10)
        # Limpieza lejana de la capa de personas del costmap global (ver
        # far_clear_points y la fuente people_far de config/people_layer.yaml)
        self.pub_clear_far = self.create_publisher(PointCloud2, '/people/clear_far', 1)
        self.pub_debug = self.create_publisher(Image, '/people/debug_image', 5)

        self._last_proc = 0.0
        self._stats = {'n': 0, 'infer': 0.0, 'total': 0.0, 'people': 0, 't0': time.monotonic()}
        self.create_timer(5.0, self._log_stats)

    # ------------------------------------------------------------ 
    # callbacks
    def _on_info(self, msg):
        if self.K is None:
            self.get_logger().info(f'CameraInfo recibido ({msg.width}x{msg.height})')
        self.K = list(msg.k)
        self.img_w = msg.width

    def _on_images(self, img_msg, depth_msg):
        now = time.monotonic()
        if self.K is None or now - self._last_proc < self.min_period:
            return
        self._last_proc = now
        t_start = time.perf_counter()

        rgb = to_bgr(image_to_numpy(img_msg), img_msg.encoding)
        depth = depth_to_meters(image_to_numpy(depth_msg), depth_msg.encoding)
        if depth.shape[:2] != rgb.shape[:2] and cv2 is not None:
            depth = cv2.resize(depth, (rgb.shape[1], rgb.shape[0]),
                               interpolation=cv2.INTER_NEAREST)

        t_inf = time.perf_counter()
        result = self.model.predict(rgb, classes=[0], conf=self.conf, device=self.device,
                                    verbose=False)[0]
        infer_ms = (time.perf_counter() - t_inf) * 1000.0

        detections = []  # (centro óptico, confianza, box)
        boxes = result.boxes
        for xyxy, conf in zip(boxes.xyxy.cpu().numpy(), boxes.conf.cpu().numpy()):
            z, uv = person_depth(depth, xyxy, max_range=self.max_range + 1.0)
            if z is None:
                continue
            p = backproject(uv[0], uv[1], z, self.K)
            # del borde visible al centro del cuerpo, a lo largo del rayo
            p = p * (np.linalg.norm(p) + self.body_offset) / np.linalg.norm(p)
            if p[2] > self.max_range:
                continue
            detections.append((p, float(conf), xyxy))

        stamp = img_msg.header.stamp
        self._publish(detections, stamp)
        if self.debug:
            self._publish_debug(rgb, detections, img_msg.header)

        s = self._stats
        s['n'] += 1
        s['infer'] += infer_ms
        s['total'] += (time.perf_counter() - t_start) * 1000.0
        s['people'] += len(detections)

    # ------------------------------------------------------------- 
    # salidas
    def _publish(self, detections, stamp):
        """Nube para Nav2 (personas + por dónde van a pasar), poses y marcadores."""
        header_cam = Header(stamp=stamp, frame_id=self.camera_frame)
        hfov = half_fov(self.K, self.img_w)
        poses = PoseArray(header=Header(stamp=stamp, frame_id=self.target_frame))
        markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        tf = self._lookup(stamp)
        predicted_cam = []
        if tf is not None:
            tr = tf.transform.translation
            rot = tf.transform.rotation
            t_xyz, q = (tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w)
            in_map = [transform_point(d[0], t_xyz, q) for d in detections]
            t = stamp.sec + stamp.nanosec * 1e-9
            tracks = self.tracker.update([(float(p[0]), float(p[1])) for p in in_map], t)
            by_pos = {(round(tk.x, 4), round(tk.y, 4)): tk for tk in tracks}
            for i, (pm, (_, conf, _)) in enumerate(zip(in_map, detections)):
                pose = Pose()
                pose.position.x, pose.position.y = float(pm[0]), float(pm[1])
                pose.orientation.w = 1.0
                poses.poses.append(pose)
                markers.markers.append(self._marker(i, pm, conf, stamp))
                tk = by_pos.get((round(float(pm[0]), 4), round(float(pm[1]), 4)))
                if tk is None:
                    continue
                future = PeopleTracker.predict(tk, self.horizon, self.pred_step)
                for k, (fx, fy) in enumerate(future):
                    pc = inverse_transform_point((fx, fy, tr.z), t_xyz, q)
                    predicted_cam.append((pc[0], 0.0, pc[2]))
                    markers.markers.append(self._future_marker(i, k, fx, fy, stamp))
        cloud = people_cloud_points([d[0] for d in detections], self.radius,
                                    self.clear_range, hfov, predicted=predicted_cam,
                                    pred_radius=self.pred_radius)
        self.pub_cloud.publish(make_cloud(cloud, header_cam))
        # mismo frame y misma marca de tiempo que la nube de personas, así el
        # costmap encuentra la TF; una vez por segundo basta
        if time.monotonic() - self._last_far >= self.far_clear_period:
            self._last_far = time.monotonic()
            self.pub_clear_far.publish(make_cloud(self.far_clear, header_cam))
        self.pub_poses.publish(poses)
        self.pub_markers.publish(markers)

    def _future_marker(self, i, k, x, y, stamp):
        m = Marker()
        m.header = Header(stamp=stamp, frame_id=self.target_frame)
        m.ns, m.id = 'personas_futuro', 100 * i + k
        m.type, m.action = Marker.CYLINDER, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), 0.05
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 2 * self.pred_radius
        m.scale.z = 0.1
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.6, 0.0, 0.5
        m.lifetime = Duration(seconds=1.0).to_msg()
        return m

    def _lookup(self, stamp):
        try:
            return self.tf_buffer.lookup_transform(
                self.target_frame, self.camera_frame, Time.from_msg(stamp),
                timeout=Duration(seconds=0.05))
        except TransformException:
            try:  # sin TF exacta en ese instante -> la última disponible
                return self.tf_buffer.lookup_transform(
                    self.target_frame, self.camera_frame, Time())
            except TransformException as e:
                self.get_logger().warn(f'Sin TF {self.target_frame}<-{self.camera_frame}: {e}',
                                       throttle_duration_sec=5.0)
                return None

    def _marker(self, i, pm, conf, stamp):
        m = Marker()
        m.header = Header(stamp=stamp, frame_id=self.target_frame)
        m.ns, m.id = 'personas', i
        m.type, m.action = Marker.CYLINDER, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(pm[0]), float(pm[1]), 0.85
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 2 * self.radius
        m.scale.z = 1.7
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.2, 0.6
        m.lifetime = Duration(seconds=1.0).to_msg()
        return m

    def _publish_debug(self, bgr, detections, header):
        img = bgr.copy()
        if cv2 is not None:
            for p, conf, (x1, y1, x2, y2) in detections:
                cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), (0, 0, 255), 2)
                cv2.putText(img, f'persona {conf:.2f} {p[2]:.1f}m', (int(x1), max(10, int(y1) - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
        msg = Image(header=header, height=img.shape[0], width=img.shape[1],
                    encoding='bgr8', is_bigendian=0, step=img.shape[1] * 3)
        msg.data = np.ascontiguousarray(img).tobytes()
        self.pub_debug.publish(msg)

    def _log_stats(self):
        s = self._stats
        if s['n'] == 0:
            if self.K is None:
                self.get_logger().warn('Esperando CameraInfo/imágenes de la cámara...',
                                       throttle_duration_sec=10.0)
            return
        dt = time.monotonic() - s['t0']
        self.get_logger().info(
            f'{s["n"] / dt:.1f} FPS | inferencia {s["infer"] / s["n"]:.1f} ms | '
            f'total {s["total"] / s["n"]:.1f} ms | personas/frame {s["people"] / s["n"]:.2f}')
        self._stats = {'n': 0, 'infer': 0.0, 'total': 0.0, 'people': 0, 't0': time.monotonic()}


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstacleNode()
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
