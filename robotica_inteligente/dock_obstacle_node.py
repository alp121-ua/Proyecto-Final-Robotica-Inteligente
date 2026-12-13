#!/usr/bin/env python3
"""Marca la base de carga del Create 3 como obstáculo en los costmaps de Nav2.

La base mide 10 cm de alto y el LiDAR del TurtleBot 4 va más arriba, así que
el láser pasa por encima: ni está en el mapa ni la ve ningún sensor, y Nav2
choca con ella al volver al inicio. Su posición sí se conoce: el launch del
TB4 la coloca a 0.157 m delante del robot, girada 180º. Su caja de colisión
(standard_dock.urdf.xacro) es de 0.04 x 0.13 m, desplazada 0.045 m hacia
atrás en el frame de la base.

Este nodo publica en /dock/cloud (frame map) una nube que rellena esa zona,
con algo de margen. La capa `dock_layer` de los costmaps la marca y nunca la
limpia (clearing: false), y la inflación hace el resto.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

from robotica_inteligente.utils.dock import dock_box_points


class DockObstacleNode(Node):
    def __init__(self):
        super().__init__('dock_obstacle_node')
        self.declare_parameter('robot_x', 0.0)    # pose de spawn del robot (acoplado)
        self.declare_parameter('robot_y', 0.0)
        self.declare_parameter('robot_yaw', 0.0)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('depth', 0.12)     # m, a lo largo del eje del robot
        self.declare_parameter('width', 0.24)     # m, lateral
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        pts = dock_box_points(float(g('robot_x')), float(g('robot_y')),
                              float(g('robot_yaw')), float(g('depth')), float(g('width')))

        self.msg = PointCloud2()
        self.msg.header = Header(frame_id=g('frame_id'))
        self.msg.height, self.msg.width = 1, int(pts.shape[0])
        self.msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32,
                                      count=1) for i, n in enumerate('xyz')]
        self.msg.is_bigendian = False
        self.msg.point_step, self.msg.row_step = 12, 12 * pts.shape[0]
        self.msg.is_dense = True
        self.msg.data = pts.tobytes()

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(PointCloud2, '/dock/cloud', qos)
        self.create_timer(1.0, self._publish)
        c = pts.mean(axis=0)
        self.get_logger().info(f'Base de carga marcada en ({c[0]:.2f}, {c[1]:.2f}) de {g("frame_id")}')

    def _publish(self):
        # stamp a 0 -> el costmap usa la última TF disponible
        self.pub.publish(self.msg)


def main(args=None):
    rclpy.init(args=args)
    node = DockObstacleNode()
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
