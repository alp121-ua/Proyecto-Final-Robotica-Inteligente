#!/usr/bin/env python3
"""Navegación por nombre de lugar (sin lenguaje natural).

Uso: ros2 run robotica_inteligente go_to pasillo_central zona_carga inicio
Acepta también los alias del semantic_map ("zona de carga" entre comillas).
"""
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import TaskResult
from rclpy.utilities import remove_ros_args
from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Navigator

from robotica_inteligente.utils.nlu import CommandParser
from robotica_inteligente.utils.semantic_map import (load_semantic_map,
                                                     yaw_to_quaternion)


def load_locations():
    frame, locations = load_semantic_map()
    return frame, locations


def make_pose(frame, loc):
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.header.stamp = rclpy.time.Time().to_msg()
    pose.pose.position.x = loc.x
    pose.pose.position.y = loc.y
    pose.pose.orientation.z, pose.pose.orientation.w = yaw_to_quaternion(loc.yaw)
    return pose


def main(args=None):
    rclpy.init(args=args)
    frame, locations = load_locations()
    args_ = remove_ros_args(sys.argv)[1:]
    parser = CommandParser(locations)
    names = []
    for a in args_:
        if a in locations:
            names.append(a)
        else:  # alias ("zona de carga", "base"...)
            names.extend(parser.parse(a).destinations or [a])

    if not names:
        print('Uso: ros2 run robotica_inteligente go_to <lugar> [<lugar> ...]')
        print('Lugares disponibles:', ', '.join(locations))
        rclpy.shutdown()
        return

    nav = TurtleBot4Navigator()
    nav.waitUntilNav2Active()
    # El robot aparece acoplado mirando a la base: sin desacoplar, choca con ella
    if nav.getDockedStatus():
        nav.undock()

    for name in names:
        if name not in locations:
            print(f'Lugar desconocido: {name}. Disponibles: {", ".join(locations)}')
            continue
        print(f'Navegando a "{name}"...')
        nav.goToPose(make_pose(frame, locations[name]))
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb:
                print(f'  distancia restante: {fb.distance_remaining:.2f} m', end='\r')
        result = nav.getResult()
        if result == TaskResult.SUCCEEDED:
            print(f'\nLlegado a "{name}".')
        elif result == TaskResult.CANCELED:
            print(f'\nMeta a "{name}" cancelada.')
            break
        else:
            print(f'\nFallo al llegar a "{name}".')
            break

    rclpy.shutdown()


if __name__ == '__main__':
    main()
