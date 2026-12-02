from glob import glob
from setuptools import setup

name = 'rgbd_esdf_nav'
setup(
    name=name, version='0.1.0', packages=[name], install_requires=['setuptools', 'numpy'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
        ('share/' + name + '/config', glob('config/*.yaml') + glob('config/*.json')),
    ],
    entry_points={'console_scripts': [
        'synthetic_rgbd = rgbd_esdf_nav.sim_node:main',
        'map_monitor = rgbd_esdf_nav.map_monitor:main',
        'nav_benchmark = rgbd_esdf_nav.nav_benchmark:main',
    ]},
)
