"""Geometría de la base de carga del Create 3 (sin dependencias de ROS)."""
import math

import numpy as np

DOCK_OFFSET = 0.157      # base respecto al robot acoplado (turtlebot4_spawn.launch.py)
BOX_OFFSET = 0.045       # caja de colisión respecto al origen de la base


def dock_box_points(robot_x, robot_y, robot_yaw, depth=0.12, width=0.24, step=0.025):
    """Puntos (N,3) en map que cubren la base, para un robot acoplado en (x, y, yaw)."""
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    d = DOCK_OFFSET + BOX_OFFSET           # centro de la caja, delante del robot
    cx, cy = robot_x + d * c, robot_y + d * s
    pts = []
    na = int(math.ceil(depth / step)) + 1
    nb = int(math.ceil(width / step)) + 1
    for a in np.linspace(-depth / 2, depth / 2, na):
        for b in np.linspace(-width / 2, width / 2, nb):
            pts.append((cx + a * c - b * s, cy + a * s + b * c, 0.05))
    return np.asarray(pts, dtype=np.float32)
