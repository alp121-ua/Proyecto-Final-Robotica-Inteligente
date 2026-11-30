#!/usr/bin/env python3
import math
import os
import sys

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def load_locations():
    path = os.path.join(
        get_package_share_directory('robotica_inteligente'),
        'config', 'semantic_map.yaml')
    with open(path) as f:
        data = yaml.safe_load(f)
    return data.get('frame_id', 'map'), data['locations']


def make_pose(frame, loc):
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.header.stamp = rclpy.time.Time().to_msg()
    pose.pose.position.x = float(loc['x'])
    pose.pose.position.y = float(loc['y'])
    yaw = float(loc.get('yaw', 0.0))
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main(args=None):
    rclpy.init(args=args)
    frame, locations = load_locations()
    names = [a for a in sys.argv[1:] if not a.startswith('-') and ':=' not in a
             and a != 'use_sim_time:=true']

    if not names:
        print('Uso: ros2 run robotica_inteligente go_to <lugar> [<lugar> ...]')
        print('Lugares disponibles:', ', '.join(locations))
        rclpy.shutdown()
        return

    nav = BasicNavigator()
    nav.waitUntilNav2Active()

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
