from glob import glob
from setuptools import find_packages, setup

package_name = 'robotica_inteligente'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
        ('share/' + package_name + '/worlds/fragmentos', glob('worlds/fragmentos/*.xml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf') + glob('worlds/*.world')),
        ('share/' + package_name + '/maps', glob('maps/*.yaml') + glob('maps/*.pgm')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Marcos',
    maintainer_email='msl102@alu.ua.es',
    description='Navegacion guiada por lenguaje natural y evitacion de peatones',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'go_to = robotica_inteligente.go_to_node:main',
            'nli_parser_node = robotica_inteligente.nli_parser_node:main',
            'dynamic_obstacle_node = robotica_inteligente.dynamic_obstacle_node:main',
            'metrics_node = robotica_inteligente.metrics_node:main',
            'dock_obstacle_node = robotica_inteligente.dock_obstacle_node:main',
            'nli_eval = robotica_inteligente.nli_eval:main',
            'experimentos = robotica_inteligente.experiment_runner:main',
        ],
    },
)
