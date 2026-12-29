from glob import glob
from setuptools import setup

package_name = 'mower_field_capture'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_data={package_name: ['icons/*.png', 'maps/*.png']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'Pillow'],
    zip_safe=True,
    maintainer='Mower Simulation Team',
    maintainer_email='maintainer@example.com',
    description='Standalone and ROS operator tools for ordered polygon field coverage.',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'field_boundary = mower_field_capture.field_boundary_node:main',
            'planner_gateway = mower_field_capture.planner_gateway:main',
            'capture_keyboard = mower_field_capture.capture_keyboard:main',
            'capture_panel = mower_field_capture.capture_panel:main',
            'operator_ui = mower_field_capture.operator_ui:main',
            'field_planner_ui = mower_field_capture.standalone_ui:main',
            'route_exporter = mower_field_capture.route_exporter:main',
        ],
    },
)
