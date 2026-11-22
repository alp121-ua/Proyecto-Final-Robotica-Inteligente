from glob import glob
from setuptools import find_packages, setup

package_name = 'robotica_inteligente'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf') + glob('worlds/*.world')),
        ('share/' + package_name + '/maps', glob('maps/*.yaml') + glob('maps/*.pgm')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tu Nombre',
    maintainer_email='tu@correo.ua.es',
    description='Navegacion guiada por lenguaje natural y evitacion de peatones',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # se anadiran al crear cada nodo
        ],
    },
)
